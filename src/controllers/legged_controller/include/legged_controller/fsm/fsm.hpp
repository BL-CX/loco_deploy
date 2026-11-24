/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include "legged_controller/fsm/state_freestand.hpp"
#include "legged_controller/fsm/state_getdown.hpp"
#include "legged_controller/fsm/state_getup.hpp"
#include "legged_controller/fsm/state_passive.hpp"
#include "legged_controller/fsm/state_rl.hpp"

namespace legged_controller {
class FSM {
public:
    FSM(const legged_parameters::Params &params,
        const policy_parameters::Params &policies,
        ControlContext *context);
    ~FSM();
    FSM(const FSM &) = delete;
    FSM &operator=(const FSM &) = delete;
    void initialize();
    void run();
    State getState() const;
    double inferenceTimeMs() const { return current_state_->inferenceTimeMs(); }

private:
    enum class Mode { NORMAL,
                      CHANGE };
    FSMState *getNextState(State state_id);

    // States are destroyed before the parameters and model they reference.
    const legged_parameters::Params params_;
    const policy_parameters::Params policies_;
    robot_model::QuadrupedRobot robot_model_;
    ControlContext *context_;
    State previous_state_ = State::Passive;
    StatePassive state_passive_;
    StateGetUp state_getup_;
    StateGetDown state_getdown_;
    StateFreeStand state_freestand_;
    StateRL state_rl0_;
    StateRL state_rl1_;
    StateRL state_rl2_;
    StateRL state_rl3_;
    StateRL state_rl4_;
    FSMState *current_state_ = nullptr;
    FSMState *next_state_ = nullptr;
    Mode mode_ = Mode::NORMAL;
};
}  // namespace legged_controller
