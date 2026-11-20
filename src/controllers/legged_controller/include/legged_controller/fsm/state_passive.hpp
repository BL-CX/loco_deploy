/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StatePassive final : public FSMState {
public:
    StatePassive(const robot_model::QuadrupedRobot& model,
                 const legged_parameters::Params& params, const RobotState& state,
                 const UserInput& input, RobotCommand& command,
                 const State& previous_state)
        : FSMState(State::Passive, model, params, state, input, command,
                   previous_state) {}
    void run() override;
    State checkChange() const override;
};
}  // namespace legged_controller
