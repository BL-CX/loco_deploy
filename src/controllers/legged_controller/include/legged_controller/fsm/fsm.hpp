/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include <legged_parameters/policy_parameters.hpp>

#include "legged_controller/fsm/state_freestand.hpp"
#include "legged_controller/fsm/state_getdown.hpp"
#include "legged_controller/fsm/state_getup.hpp"
#include "legged_controller/fsm/state_passive.hpp"
#include "legged_controller/fsm/state_rl.hpp"

namespace legged_controller {
struct Policies {
    policy_parameters::Params policy0, policy1, policy2, policy3, policy4;
};

struct FSMStateList {
    FSMStateList(const robot_model::QuadrupedRobot &model,
                 const legged_parameters::Params &params, const Policies &policies,
                 const RobotState &state, const UserInput &input,
                 RobotCommand &command, const State &previous_state);

    StatePassive passive;
    StateGetUp getup;
    StateGetDown getdown;
    StateFreeStand freestand;
    StateRL rl0;
    StateRL rl1;
    StateRL rl2;
    StateRL rl3;
    StateRL rl4;
};

class FSM {
public:
    FSM(const legged_parameters::Params &params, const Policies &policies,
        const RobotState &state, const UserInput &input, RobotCommand &command);
    ~FSM();
    FSM(const FSM &) = delete;
    FSM &operator=(const FSM &) = delete;
    void Reset();
    void Run();
    State GetState() const;

private:
    enum class Mode { NORMAL,
                      CHANGE };
    FSMState *getNextState(State state_id);

    // States are destroyed before the parameters and model they reference.
    const legged_parameters::Params params_;
    const Policies policies_;
    robot_model::QuadrupedRobot robot_model_;
    const UserInput &user_input_;
    RobotCommand &robot_command_;
    State previous_state_ = State::Passive;
    FSMStateList state_list_;
    FSMState *current_state_ = nullptr;
    FSMState *next_state_ = nullptr;
    Mode mode_ = Mode::NORMAL;
};
}  // namespace legged_controller
