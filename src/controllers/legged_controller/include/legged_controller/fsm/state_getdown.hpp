/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StateGetDown final : public FSMState {
public:
    StateGetDown(const robot_model::QuadrupedRobot& model,
                 const legged_parameters::Params& params, const LowlevelState* lowState, LowlevelCmd* lowCmd,
                 const UserInput& input,
                 const State& previous_state)
        : FSMState(State::GetDown, model, params, lowState, lowCmd, input,
                   previous_state) {}
    void enter() override;
    void run() override;
    State checkChange() const override;

private:
    Mat3x4 start_feet_pos_, lie_feet_pos_, process_feet_pos_;
    double percent_getdown1_ = 0, percent_getdown2_ = 0, percent_getdown_ = 0;
};
}  // namespace legged_controller
