/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_getup.hpp"

namespace legged_controller {
void StateGetUp::enter() {
    start_pos_ = context_->state.joint_pos;
    stand_from_passive_ = previous_state_ == State::Passive;
    percent_pre_getup_ = percent_getup1_ = percent_getup2_ = percent_getup_ = 0;
    stand_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(JointVector(params_.fsm.stand_dof_pos)),
        robot_model::FrameType::BODY);
    lie_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(JointVector(params_.fsm.lie_dof_pos)),
        robot_model::FrameType::BODY);
    process_feet_pos_ = stand_feet_pos_;
    process_feet_pos_.row(2) = lie_feet_pos_.row(2);
}

void StateGetUp::run() {
    target(JointVector(params_.fsm.stand_dof_pos), &context_->command);
    if (stand_from_passive_) {
        if (Interpolate(percent_pre_getup_, start_pos_,
                        JointVector(params_.fsm.lie_dof_pos), 1,
                        (1.0 / params_.update_rate), &context_->command)) {
            return;
        }
        if (PosInterpolate(percent_getup1_, lie_feet_pos_, process_feet_pos_,
                           .6, (1.0 / params_.update_rate), &context_->command)) {
            return;
        }
        if (PosInterpolate(percent_getup2_, process_feet_pos_,
                           process_feet_pos_, .2, (1.0 / params_.update_rate),
                           &context_->command)) {
            return;
        }
        if (PosInterpolate(percent_getup_, process_feet_pos_, stand_feet_pos_,
                           1.6, (1.0 / params_.update_rate), &context_->command)) {
            return;
        }
    } else {
        Interpolate(percent_getup_, start_pos_,
                    JointVector(params_.fsm.stand_dof_pos), 1,
                    (1.0 / params_.update_rate), &context_->command);
    }
}

State StateGetUp::checkChange() const {
    if (context_->input.command == UserCommand::PASSIVE) {
        return State::Passive;
    }
    if (percent_getup_ < 1) {
        return State::GetUp;
    }
    switch (context_->input.command) {
        case UserCommand::GET_DOWN:
            return State::GetDown;
        case UserCommand::FREE_STAND:
            return State::FreeStand;
        case UserCommand::RL0:
            return State::RL0;
        case UserCommand::RL1:
            return State::RL1;
        case UserCommand::RL2:
            return State::RL2;
        case UserCommand::RL3:
            return State::RL3;
        case UserCommand::RL4:
            return State::RL4;
        default:
            return State::GetUp;
    }
}
}  // namespace legged_controller
