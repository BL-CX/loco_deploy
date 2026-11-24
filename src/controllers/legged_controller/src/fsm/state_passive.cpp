/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_passive.hpp"

namespace legged_controller {
void StatePassive::enter() {
    context_->command.joint_pos.setZero();
    context_->command.joint_vel.setZero();
    context_->command.kp.setZero();
    context_->command.kd.setConstant(params_.fsm.passive_kd);
    context_->command.joint_effort.setZero();
}

State StatePassive::checkChange() const {
    return context_->input.command == UserCommand::GET_UP ? State::GetUp
                                                      : State::Passive;
}
}  // namespace legged_controller
