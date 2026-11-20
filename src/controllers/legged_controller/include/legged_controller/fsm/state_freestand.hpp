/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StateFreeStand final : public FSMState {
public:
    StateFreeStand(const robot_model::QuadrupedRobot& model,
                   const legged_parameters::Params& params, const RobotState& state,
                   const UserInput& input, RobotCommand& command,
                   const State& previous_state)
        : FSMState(State::FreeStand, model, params, state, input, command,
                   previous_state) {}
    void enter() override;
    void run() override;
    State checkChange() const override;

private:
    Mat3x4 init_feet_pos_;
    double prev_row_ = 0, prev_pitch_ = 0, prev_yaw_ = 0, prev_height_ = 0;
};
}  // namespace legged_controller
