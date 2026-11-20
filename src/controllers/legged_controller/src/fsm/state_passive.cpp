/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_passive.hpp"

namespace legged_controller {
void StatePassive::run() {
    robot_command_.motor_command.q = robot_state_.motor_state.q;
    robot_command_.motor_command.dq.setZero();
    robot_command_.motor_command.kp.setZero();
    robot_command_.motor_command.kd.setConstant(params_.fsm.passive_kd);
    robot_command_.motor_command.tau.setZero();
}

State StatePassive::checkChange() const {
    return user_input_.command == UserCommand::GET_UP ? State::GetUp
                                                      : State::Passive;
}
}  // namespace legged_controller
