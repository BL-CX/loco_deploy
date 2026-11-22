/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_passive.hpp"

namespace legged_controller {
void StatePassive::enter() {
    _lowCmd->motor_command.q.setZero();
    _lowCmd->motor_command.dq.setZero();
    _lowCmd->motor_command.kp.setZero();
    _lowCmd->motor_command.kd.setConstant(params_.fsm.passive_kd);
    _lowCmd->motor_command.tau.setZero();
}

State StatePassive::checkChange() const {
    return user_input_.command == UserCommand::GET_UP ? State::GetUp
                                                      : State::Passive;
}
}  // namespace legged_controller
