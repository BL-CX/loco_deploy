/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include <control_input_msgs/msg/inputs.hpp>
#include <controller_interface/controller_interface.hpp>
#include <functional>
#include <legged_parameters/legged_parameters.hpp>
#include <memory>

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
    void sendRecv(const LowlevelCmd *cmd, LowlevelState *state);
    void controlInputCallback(const control_input_msgs::msg::Inputs::ConstSharedPtr message);

    // Parameter snapshot read during configuration.
    legged_parameters::Params params_;

    // Shared packets and input must outlive the FSM that borrows them.
    std::unique_ptr<LowlevelState> lowState_ = std::make_unique<LowlevelState>();
    std::unique_ptr<LowlevelCmd> lowCmd_ = std::make_unique<LowlevelCmd>();
    UserInput user_input_;

    // The FSM owns its model, states, and parameter snapshots.
    std::unique_ptr<FSM> fsm_;
    rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr user_input_sub_;
};
}  // namespace legged_controller
