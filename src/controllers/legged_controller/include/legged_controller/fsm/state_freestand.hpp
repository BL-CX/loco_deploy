/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StateFreeStand final : public FSMState {
public:
    StateFreeStand(const robot_model::QuadrupedRobot& model,
                   const legged_parameters::Params& params, const LowlevelState* lowState, LowlevelCmd* lowCmd,
                   const UserInput& input,
                   const State& previous_state)
        : FSMState(State::FreeStand, model, params, lowState, lowCmd, input,
                   previous_state) {}
    void enter() override;
    void run() override;
    State checkChange() const override;

private:
    Mat3x4 init_feet_pos_;
    double prev_row_ = 0, prev_pitch_ = 0, prev_yaw_ = 0, prev_height_ = 0;
};
}  // namespace legged_controller
