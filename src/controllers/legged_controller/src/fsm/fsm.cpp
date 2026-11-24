/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/fsm.hpp"

namespace legged_controller {
FSM::FSM(const legged_parameters::Params &params,
         const policy_parameters::Params &policies,
         ControlContext *context)
    : params_(params),
      policies_(policies),
      robot_model_(params_),
      context_(context),
      state_passive_(robot_model_, params_, context, previous_state_),
      state_getup_(robot_model_, params_, context, previous_state_),
      state_getdown_(robot_model_, params_, context, previous_state_),
      state_freestand_(robot_model_, params_, context, previous_state_),
      state_rl0_(State::RL0, robot_model_, params_, policies_.names_map.at("policy0"),
                 context, previous_state_),
      state_rl1_(State::RL1, robot_model_, params_, policies_.names_map.at("policy1"),
                 context, previous_state_),
      state_rl2_(State::RL2, robot_model_, params_, policies_.names_map.at("policy2"),
                 context, previous_state_),
      state_rl3_(State::RL3, robot_model_, params_, policies_.names_map.at("policy3"),
                 context, previous_state_),
      state_rl4_(State::RL4, robot_model_, params_, policies_.names_map.at("policy4"),
                 context, previous_state_) {
    initialize();
}

FSM::~FSM() = default;

State FSM::getState() const { return current_state_->state_id; }

void FSM::initialize() {
    if (current_state_) {
        current_state_->exit();
    }
    current_state_ = &state_passive_;
    previous_state_ = State::Passive;
    current_state_->enter();
    next_state_ = current_state_;
    mode_ = Mode::NORMAL;
}

void FSM::run() {
    // Passive overrides a pending transition before the current state runs.
    if (context_->input.command == UserCommand::PASSIVE) {
        next_state_ = &state_passive_;
        mode_ = current_state_ == next_state_ ? Mode::NORMAL : Mode::CHANGE;
    }

    if (mode_ == Mode::NORMAL) {
        current_state_->run();
        const auto next_state_id = current_state_->checkChange();
        if (next_state_id != current_state_->state_id) {
            next_state_ = getNextState(next_state_id);
            mode_ = Mode::CHANGE;
            RCLCPP_INFO(rclcpp::get_logger("legged_controller.fsm"), "Switched from %s to %s",
                        StateToString(current_state_->state_id), StateToString(next_state_->state_id));
        }
    } else if (mode_ == Mode::CHANGE) {
        previous_state_ = current_state_->state_id;
        current_state_->exit();
        current_state_ = next_state_;
        current_state_->enter();
        mode_ = Mode::NORMAL;
        current_state_->run();

        // Only Passive transitions take effect on entry; other requests wait
        // for the next cycle.
        if (current_state_->checkChange() == State::Passive &&
            current_state_ != &state_passive_) {
            next_state_ = &state_passive_;
            mode_ = Mode::CHANGE;
        }
    }

    // RL faults and GetDown completion emit Passive damping in the same cycle.
    if (mode_ == Mode::CHANGE && next_state_ == &state_passive_) {
        previous_state_ = current_state_->state_id;
        current_state_->exit();
        current_state_ = next_state_;
        current_state_->enter();
        mode_ = Mode::NORMAL;
        current_state_->run();
    }
}

FSMState *FSM::getNextState(State state_id) {
    switch (state_id) {
        case State::Passive:
            return &state_passive_;
        case State::GetUp:
            return &state_getup_;
        case State::GetDown:
            return &state_getdown_;
        case State::FreeStand:
            return &state_freestand_;
        case State::RL0:
            return &state_rl0_;
        case State::RL1:
            return &state_rl1_;
        case State::RL2:
            return &state_rl2_;
        case State::RL3:
            return &state_rl3_;
        case State::RL4:
            return &state_rl4_;
        default:
            return current_state_;
    }
}
}  // namespace legged_controller
