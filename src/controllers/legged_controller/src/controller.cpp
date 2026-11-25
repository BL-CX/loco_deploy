/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/controller.hpp"
#include "legged_controller/diagnostics.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <pluginlib/class_list_macros.hpp>

namespace legged_controller {
namespace {
constexpr std::array<const char *, 5> command_types{"position", "velocity", "effort", "kp", "kd"};
constexpr std::array<const char *, 3> state_types{"position", "velocity", "effort"};
constexpr std::array<const char *, 10> imu_state_types{
    "orientation.x", "orientation.y", "orientation.z", "orientation.w",
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};
}  // namespace
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

LeggedController::LeggedController() = default;
LeggedController::~LeggedController() = default;

CallbackReturn LeggedController::on_init() {
    return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedController::on_configure(const rclcpp_lifecycle::State &) {
    try {
        params_ = legged_parameters::ParamListener(get_node()).get_params();
        const auto policies = policy_parameters::ParamListener(get_node(), "policies").get_params();
        context_.input = *input_buffer_.readFromRT();
        fsm_ = std::make_unique<FSM>(params_, policies, &context_);
        depth_timing_.reset();
        diagnostics_ = std::make_unique<ControllerDiagnostics>(get_node());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
        return CallbackReturn::ERROR;
    }
    user_input_sub_ = get_node()->create_subscription<control_input_msgs::msg::Inputs>(
        "control_input", 10,
        std::bind(&LeggedController::controlInputCallback, this, std::placeholders::_1));

    depth_sub_ = get_node()->create_subscription<sensor_msgs::msg::Image>(
        params_.depth_topic, rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&LeggedController::depthCallback, this, std::placeholders::_1));

    return CallbackReturn::SUCCESS;
}

void LeggedController::controlInputCallback(const control_input_msgs::msg::Inputs::ConstSharedPtr message) {
    input_buffer_.writeFromNonRT(*message);
}

void LeggedController::depthCallback(sensor_msgs::msg::Image::ConstSharedPtr image) {
    const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto timing = *depth_timing_.readFromNonRT();
    const double elapsed = now - timing[0];
    depth_timing_.writeFromNonRT({now, 1.0 / elapsed});
    auto frames = *depth_images_.readFromNonRT();
    if (!frames[0]) frames.fill(image);
    std::move_backward(frames.begin(), frames.end() - 1, frames.end());
    frames[0] = std::move(image);
    depth_images_.writeFromNonRT(frames);
}

InterfaceConfiguration LeggedController::command_interface_configuration() const {
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto &joint : params_.joints) {
        if (params_.command_mode == "effort") {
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
    for (const auto *type : imu_state_types) {
        config.names.push_back(params_.imu_name + "/" + type);
    }
    return config;
}

CallbackReturn LeggedController::on_activate(const rclcpp_lifecycle::State &) {
    return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedController::on_deactivate(const rclcpp_lifecycle::State &) {
    fsm_->initialize();
    diagnostics_->deactivate();
    return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedController::on_cleanup(const rclcpp_lifecycle::State &) {
    diagnostics_.reset();
    // Join inference workers during cleanup, outside the control loop.
    fsm_.reset();
    user_input_sub_.reset();
    depth_sub_.reset();
    depth_images_.reset();
    context_.input = UserInput();
    input_buffer_.reset();
    return CallbackReturn::SUCCESS;
}

void LeggedController::sendRecv(const LowlevelCmd *cmd, LowlevelState *state) {
    for (int i = 0; i < 12; ++i) {
        state->joint_pos[i] = state_interfaces_[i * state_types.size()].get_value();
        state->joint_vel[i] = state_interfaces_[i * state_types.size() + 1].get_value();
        state->joint_effort[i] = state_interfaces_[i * state_types.size() + 2].get_value();
    }
    const size_t imu_offset = params_.joints.size() * state_types.size();
    for (int i = 0; i < 4; ++i) {
        state->orientation.coeffs()[i] = state_interfaces_[imu_offset + i].get_value();
    }
    for (int i = 0; i < 3; ++i) {
        state->angular_velocity[i] = state_interfaces_[imu_offset + 4 + i].get_value();
        state->linear_acceleration[i] = state_interfaces_[imu_offset + 7 + i].get_value();
    }
    state->depth = *depth_images_.readFromRT();
    if (params_.command_mode == "effort") {
        // Combine PD feedback and feedforward torque before applying limits.
        for (int i = 0; i < 12; ++i) {
            const double tau =
                cmd->joint_effort[i] +
                cmd->kp[i] * (cmd->joint_pos[i] - state->joint_pos[i]) +
                cmd->kd[i] * (cmd->joint_vel[i] - state->joint_vel[i]);
            command_interfaces_[i].set_value(std::clamp(tau, -params_.torque_limits[i], params_.torque_limits[i]));
        }
        return;
    }
    for (int i = 0; i < 12; ++i) {
        command_interfaces_[i * command_types.size()].set_value(cmd->joint_pos[i]);
        command_interfaces_[i * command_types.size() + 1].set_value(cmd->joint_vel[i]);
        command_interfaces_[i * command_types.size() + 2].set_value(cmd->joint_effort[i]);
        command_interfaces_[i * command_types.size() + 3].set_value(cmd->kp[i]);
        command_interfaces_[i * command_types.size() + 4].set_value(cmd->kd[i]);
    }
}

return_type LeggedController::update(const rclcpp::Time &,
                                     const rclcpp::Duration &) {
    context_.input = *input_buffer_.readFromRT();
    sendRecv(&context_.command, &context_.state);
    fsm_->run();
    diagnostics_->sample(fsm_->getState(), context_, fsm_->inferenceTimeMs(), (*depth_timing_.readFromRT())[1]);
    return return_type::OK;
}
}  // namespace legged_controller
PLUGINLIB_EXPORT_CLASS(legged_controller::LeggedController, controller_interface::ControllerInterface)
