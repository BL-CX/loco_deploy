#include "legged_controller/controller.hpp"

#include <algorithm>
#include <cmath>
#include <controller_interface/helpers.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "legged_controller/fsm/fsm.hpp"

namespace legged_controller {
namespace {
constexpr std::array<const char *, 5> command_types{"position", "velocity",
                                                    "effort", "kp", "kd"};
constexpr std::array<const char *, 3> state_types{"position", "velocity",
                                                  "effort"};
constexpr size_t effort_index = 2;
bool valid_state(const RobotState &state) {
    return state.motor_state.q.allFinite() &&
           state.motor_state.dq.allFinite() &&
           state.imu.quaternion.coeffs().allFinite() &&
           std::isfinite(state.imu.quaternion.norm()) &&
           state.imu.quaternion.norm() > 1e-6 &&
           state.imu.gyroscope.allFinite() &&
           state.imu.accelerometer.allFinite();
}
bool valid_command(const RobotCommand &command) {
    const auto &motor = command.motor_command;
    return motor.q.allFinite() && motor.dq.allFinite() &&
           motor.kp.allFinite() && motor.kd.allFinite() &&
           motor.tau.allFinite();
}

}  // namespace
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

LeggedController::LeggedController() = default;
LeggedController::~LeggedController() = default;

CallbackReturn LeggedController::on_init() {
    try {
        param_listener_ =
            std::make_shared<legged_parameters::ParamListener>(get_node());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

// on_configure(): read deployment parameters and construct the FSM.
// No interface binding or control execution happens here.
void LeggedController::configure_robot() {
    params_ = param_listener_->get_params();
    for (const auto *values : {&params_.torque_limits, &params_.fsm.fixed_kp,
                               &params_.fsm.fixed_kd}) {
        for (double value : *values) {
            if (!std::isfinite(value) || value < 0)
                throw std::invalid_argument("Invalid torque limit or gain");
        }
    }
    for (const auto *values :
         {&params_.fsm.stand_dof_pos, &params_.fsm.lie_dof_pos}) {
        for (double value : *values) {
            if (!std::isfinite(value))
                throw std::invalid_argument("Non-finite FSM position");
        }
    }
    if (!std::isfinite(params_.fsm.passive_kd))
        throw std::invalid_argument("Invalid passive damping");
    const auto &imu_name = params_.imu_name;
    imu_names_.clear();
    for (const auto *type :
         {"orientation.w", "orientation.x", "orientation.y", "orientation.z",
          "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
          "linear_acceleration.x", "linear_acceleration.y",
          "linear_acceleration.z"}) {
        imu_names_.push_back(imu_name + "/" + type);
    }

    effort_mode_ = params_.command_mode == "effort";

    // Assemble objects only after reading the deployment configuration.
    for (auto &interfaces : joint_states_) {
        interfaces.reserve(12);
    }
    for (auto &interfaces : commands_) {
        interfaces.reserve(12);
    }
    imu_states_.reserve(imu_names_.size());
    const Policies policies{
        policy_parameters::ParamListener(get_node(), "policies.policy0")
            .get_params(),
        policy_parameters::ParamListener(get_node(), "policies.policy1")
            .get_params(),
        policy_parameters::ParamListener(get_node(), "policies.policy2")
            .get_params(),
        policy_parameters::ParamListener(get_node(), "policies.policy3")
            .get_params(),
        policy_parameters::ParamListener(get_node(), "policies.policy4")
            .get_params(),
    };
    fsm_ = std::make_unique<FSM>(params_, policies, robot_state_, user_input_,
                                 robot_command_);
}

CallbackReturn LeggedController::on_configure(const rclcpp_lifecycle::State &) {
    try {
        configure_robot();
    } catch (const std::exception &error) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
        return CallbackReturn::ERROR;
    }
    input_ = get_node()->create_subscription<control_input_msgs::msg::Inputs>(
        "control_input", 10,
        std::bind(&LeggedController::receive_input, this,
                  std::placeholders::_1));
    state_publisher_ =
        get_node()->create_publisher<std_msgs::msg::String>("~/state", 10);
    state_timer_ = get_node()->create_wall_timer(
        std::chrono::milliseconds(100), [this, publisher = state_publisher_] {
            std_msgs::msg::String message;
            message.data = status_.load();
            publisher->publish(message);
        });
    return CallbackReturn::SUCCESS;
}

void LeggedController::receive_input(
    control_input_msgs::msg::Inputs::ConstSharedPtr message) {
    UserInput input;
    if (!std::isfinite(message->lx) || !std::isfinite(message->ly) ||
        !std::isfinite(message->rx) || !std::isfinite(message->ry)) {
        input.command = UserCommand::PASSIVE;
    } else {
        input = {std::clamp<double>(message->lx, -1, 1),
                 std::clamp<double>(message->ly, -1, 1),
                 std::clamp<double>(message->rx, -1, 1),
                 std::clamp<double>(message->ry, -1, 1),
                 static_cast<UserCommand>(message->command)};
    }
    input_buffer_.writeFromNonRT(input);
}

InterfaceConfiguration LeggedController::command_interface_configuration()
    const {
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto &joint : params_.joints) {
        if (effort_mode_) {
            config.names.push_back(joint + "/effort");
        } else {
            for (const auto *type : command_types) {
                config.names.push_back(joint + "/" + type);
            }
        }
    }
    return config;
}
InterfaceConfiguration LeggedController::state_interface_configuration() const {
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto &joint : params_.joints) {
        for (const auto *type : state_types) {
            config.names.push_back(joint + "/" + type);
        }
    }
    config.names.insert(config.names.end(), imu_names_.begin(),
                        imu_names_.end());
    return config;
}

CallbackReturn LeggedController::on_activate(const rclcpp_lifecycle::State &) {
    for (size_t i = 0; i < commands_.size(); ++i) {
        commands_[i].clear();
        if (effort_mode_ && i != effort_index) {
            continue;
        }
        if (!controller_interface::get_ordered_interfaces(
                command_interfaces_, params_.joints, command_types[i],
                commands_[i])) {
            return CallbackReturn::ERROR;
        }
    }
    zero_command();
    for (size_t i = 0; i < joint_states_.size(); ++i) {
        joint_states_[i].clear();
        if (!controller_interface::get_ordered_interfaces(
                state_interfaces_, params_.joints, state_types[i],
                joint_states_[i])) {
            return CallbackReturn::ERROR;
        }
    }
    imu_states_.clear();
    if (!controller_interface::get_ordered_interfaces(
            state_interfaces_, imu_names_, "", imu_states_)) {
        return CallbackReturn::ERROR;
    }
    const auto state = read_state();
    if (!valid_state(state)) {
        return CallbackReturn::ERROR;
    }
    // Construction and deactivation leave the FSM in Passive.
    user_input_ = {};
    input_buffer_.writeFromNonRT(UserInput{});
    robot_state_ = state;
    fsm_->Run();
    write_command(robot_command_, robot_state_);
    status_.store(StateToString(fsm_->GetState()));
    return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedController::on_deactivate(
    const rclcpp_lifecycle::State &) {
    fsm_->Reset();
    zero_command();
    status_.store("inactive");
    return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedController::on_cleanup(const rclcpp_lifecycle::State &) {
    // Cleanup is outside the control loop; an in-flight inference may finish
    // before join.
    fsm_.reset();
    imu_states_.clear();
    for (auto &interfaces : joint_states_) {
        interfaces.clear();
    }
    for (auto &interfaces : commands_) {
        interfaces.clear();
    }
    input_.reset();
    state_timer_.reset();
    state_publisher_.reset();
    return CallbackReturn::SUCCESS;
}

RobotState LeggedController::read_state() const {
    RobotState state;
    for (int i = 0; i < 12; ++i) {
        state.motor_state.q[i] = joint_states_[0][i].get().get_value();
        state.motor_state.dq[i] = joint_states_[1][i].get().get_value();
        state.motor_state.tau[i] = joint_states_[2][i].get().get_value();
    }
    state.imu.quaternion = Eigen::Quaterniond(
        imu_states_[0].get().get_value(), imu_states_[1].get().get_value(),
        imu_states_[2].get().get_value(), imu_states_[3].get().get_value());
    for (int i = 0; i < 3; ++i) {
        state.imu.gyroscope[i] = imu_states_[4 + i].get().get_value();
        state.imu.accelerometer[i] = imu_states_[7 + i].get().get_value();
    }
    return state;
}
void LeggedController::write_command(const RobotCommand &command,
                                     const RobotState &state) {
    const auto &motor_command = command.motor_command;
    if (effort_mode_) {
        // PD + feedforward; motor_command.tau remains the feedforward term.
        for (int i = 0; i < 12; ++i) {
            const double tau =
                motor_command.tau[i] +
                motor_command.kp[i] *
                    (motor_command.q[i] - state.motor_state.q[i]) +
                motor_command.kd[i] *
                    (motor_command.dq[i] - state.motor_state.dq[i]);
            commands_[effort_index][i].get().set_value(std::clamp(
                tau, -params_.torque_limits[i], params_.torque_limits[i]));
        }
        return;
    }
    const std::array<const Vec12 *, 5> values{
        &motor_command.q, &motor_command.dq, &motor_command.tau,
        &motor_command.kp, &motor_command.kd};
    for (size_t type = 0; type < values.size(); ++type) {
        for (int i = 0; i < 12; ++i) {
            commands_[type][i].get().set_value((*values[type])[i]);
        }
    }
}
void LeggedController::zero_command() {
    for (auto &interfaces : commands_) {
        for (auto &interface : interfaces) {
            interface.get().set_value(0);
        }
    }
}

return_type LeggedController::update(const rclcpp::Time &,
                                     const rclcpp::Duration &) {
    robot_state_ = read_state();
    if (!valid_state(robot_state_)) {
        fsm_->Reset();
        zero_command();
        status_.store("invalid_state");
        return return_type::ERROR;
    }
    user_input_ = *input_buffer_.readFromRT();
    try {
        fsm_->Run();
        if (!valid_command(robot_command_))
            throw std::runtime_error("Invalid motor command");
    } catch (const std::exception &) {
        fsm_->Reset();
        zero_command();
        status_.store("control_error");
        return return_type::ERROR;
    }
    write_command(robot_command_, robot_state_);
    status_.store(StateToString(fsm_->GetState()));
    return return_type::OK;
}
}  // namespace legged_controller
PLUGINLIB_EXPORT_CLASS(legged_controller::LeggedController,
                       controller_interface::ControllerInterface)
