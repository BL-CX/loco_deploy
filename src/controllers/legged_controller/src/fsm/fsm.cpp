/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/fsm.hpp"

namespace legged_controller {
FSMStateList::FSMStateList(const robot_model::QuadrupedRobot &model,
                           const legged_parameters::Params &params, const policy_parameters::Params &policies,
                           const RobotState &state, const UserInput &input,
                           RobotCommand &command, const State &previous_state)
    : passive(model, params, state, input, command, previous_state),
      getup(model, params, state, input, command, previous_state),
      getdown(model, params, state, input, command, previous_state),
      freestand(model, params, state, input, command, previous_state),
      rl0(State::RL0, model, params, policies.names_map.at("policy0"), state, input, command,
          previous_state),
      rl1(State::RL1, model, params, policies.names_map.at("policy1"), state, input, command,
          previous_state),
      rl2(State::RL2, model, params, policies.names_map.at("policy2"), state, input, command,
          previous_state),
      rl3(State::RL3, model, params, policies.names_map.at("policy3"), state, input, command,
          previous_state),
      rl4(State::RL4, model, params, policies.names_map.at("policy4"), state, input, command,
          previous_state) {}

FSM::FSM(const legged_parameters::Params &params, const policy_parameters::Params &policies,
         const RobotState &state, const UserInput &input, RobotCommand &command)
    : params_(params),
      policies_(policies),
      robot_model_(params_),
      user_input_(input),
      robot_command_(command),
      state_list_(robot_model_, params_, policies_, state, input, command,
                  previous_state_) {
    Reset();
}

FSM::~FSM() = default;

State FSM::GetState() const { return current_state_->state_id; }

void FSM::Reset() {
    if (current_state_) {
        current_state_->exit();
    }
    robot_command_ = {};
    current_state_ = &state_list_.passive;
    previous_state_ = State::Passive;
    current_state_->enter();
    next_state_ = current_state_;
    mode_ = Mode::NORMAL;
}

void FSM::Run() {
    // Passive overrides a pending transition before the current state runs.
    if (user_input_.command == UserCommand::PASSIVE) {
        next_state_ = &state_list_.passive;
        mode_ = current_state_ == next_state_ ? Mode::NORMAL : Mode::CHANGE;
    }

    if (mode_ == Mode::NORMAL) {
        current_state_->run();
        const auto next_state_id = current_state_->checkChange();
        if (next_state_id != current_state_->state_id) {
            next_state_ = getNextState(next_state_id);
            mode_ = Mode::CHANGE;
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
            current_state_ != &state_list_.passive) {
            next_state_ = &state_list_.passive;
            mode_ = Mode::CHANGE;
        }
    }

    // RL faults and GetDown completion emit Passive damping in the same cycle.
    if (mode_ == Mode::CHANGE && next_state_ == &state_list_.passive) {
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
            return &state_list_.passive;
        case State::GetUp:
            return &state_list_.getup;
        case State::GetDown:
            return &state_list_.getdown;
        case State::FreeStand:
            return &state_list_.freestand;
        case State::RL0:
            return &state_list_.rl0;
        case State::RL1:
            return &state_list_.rl1;
        case State::RL2:
            return &state_list_.rl2;
        case State::RL3:
            return &state_list_.rl3;
        case State::RL4:
            return &state_list_.rl4;
        default:
            return current_state_;
    }
}
}  // namespace legged_controller
