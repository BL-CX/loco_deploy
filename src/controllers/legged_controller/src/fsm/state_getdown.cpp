/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_getdown.hpp"

namespace legged_controller {
void StateGetDown::enter() {
    percent_getdown1_ = percent_getdown2_ = percent_getdown_ = 0;
    start_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(context_->state.joint_pos),
        robot_model::FrameType::BODY);
    process_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(JointVector(params_.fsm.stand_dof_pos)),
        robot_model::FrameType::BODY);
    lie_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(JointVector(params_.fsm.lie_dof_pos)),
        robot_model::FrameType::BODY);
    process_feet_pos_.row(2) = lie_feet_pos_.row(2);
}

void StateGetDown::run() {
    if (PosInterpolate(percent_getdown1_, start_feet_pos_, process_feet_pos_,
                       1.6, (1.0 / params_.update_rate), &context_->command)) {
        return;
    }
    if (PosInterpolate(percent_getdown2_, process_feet_pos_, process_feet_pos_,
                       .2, (1.0 / params_.update_rate), &context_->command)) {
        return;
    }
    PosInterpolate(percent_getdown_, process_feet_pos_, lie_feet_pos_, .6,
                   (1.0 / params_.update_rate), &context_->command);
}

State StateGetDown::checkChange() const {
    if (context_->input.command == UserCommand::PASSIVE) {
        return State::Passive;
    }
    if (context_->input.command == UserCommand::GET_UP) {
        return State::GetUp;
    }
    return percent_getdown_ >= 1 ? State::Passive : State::GetDown;
}
}  // namespace legged_controller
