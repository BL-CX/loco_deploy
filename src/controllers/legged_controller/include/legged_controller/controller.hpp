/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include <array>
#include <atomic>
#include <control_input_msgs/msg/inputs.hpp>
#include <controller_interface/controller_interface.hpp>
#include <functional>
#include <legged_parameters/legged_parameters.hpp>
#include <memory>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

#include "legged_controller/fsm/fsm.hpp"

namespace legged_controller {
class FSM;

class LeggedController : public controller_interface::ControllerInterface {
public:
    LeggedController();
    ~LeggedController() override;

    // ros2_control callbacks: lifecycle, interface claims and periodic update.
    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &) override;
    controller_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State &) override;
    controller_interface::InterfaceConfiguration
    command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration()
        const override;
    controller_interface::return_type update(const rclcpp::Time &,
                                             const rclcpp::Duration &) override;

private:
    // Controller-specific configuration and state/command conversion.
    void configure_robot();
    void receive_input(control_input_msgs::msg::Inputs::ConstSharedPtr message);
    void zero_command();
    RobotState read_state() const;
    void write_command(const RobotCommand &command, const RobotState &state);

    // Controller-owned views of the interfaces loaned by ros2_control.
    using CommandHandles = std::vector<
        std::reference_wrapper<hardware_interface::LoanedCommandInterface>>;
    using StateHandles = std::vector<
        std::reference_wrapper<hardware_interface::LoanedStateInterface>>;
    std::array<CommandHandles, 5> commands_;
    std::array<StateHandles, 3> joint_states_;  // Position, velocity, and effort.
    StateHandles imu_states_;                   // Quaternion (w, x, y, z), angular velocity (x, y, z),
                                                // and linear acceleration (x, y, z).

    // Declare parameters once and read a snapshot during configuration.
    std::shared_ptr<legged_parameters::ParamListener> param_listener_;
    legged_parameters::Params params_;

    // Deployment configuration.
    std::vector<std::string> imu_names_;
    bool effort_mode_ = false;

    // These buffers must outlive the FSM states that reference them.
    RobotState robot_state_;
    UserInput user_input_;
    RobotCommand robot_command_;

    // The FSM owns its model, states, and parameter snapshots.
    std::unique_ptr<FSM> fsm_;

    // Non-RT input callback -> RT update.
    realtime_tools::RealtimeBuffer<UserInput> input_buffer_;

    // RT state label -> non-RT status publisher.
    std::atomic<const char *> status_{"inactive"};
    rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr input_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
    rclcpp::TimerBase::SharedPtr state_timer_;
};
}  // namespace legged_controller
