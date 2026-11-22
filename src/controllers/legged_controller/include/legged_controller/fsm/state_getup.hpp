/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StateGetUp final : public FSMState {
public:
    StateGetUp(const robot_model::QuadrupedRobot& model,
               const legged_parameters::Params& params, const LowlevelState* lowState, LowlevelCmd* lowCmd,
               const UserInput& input,
               const State& previous_state)
        : FSMState(State::GetUp, model, params, lowState, lowCmd, input,
                   previous_state) {}
    void enter() override;
    void run() override;
    State checkChange() const override;

private:
    Vec12 start_pos_ = Vec12::Zero();
    Mat3x4 stand_feet_pos_, lie_feet_pos_, process_feet_pos_;
    double percent_pre_getup_ = 0, percent_getup1_ = 0, percent_getup2_ = 0,
           percent_getup_ = 0;
    bool stand_from_passive_ = true;
};
}  // namespace legged_controller
