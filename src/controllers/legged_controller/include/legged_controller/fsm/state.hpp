/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include <robot_model/model.hpp>

#include "legged_controller/fsm/types.hpp"

namespace legged_controller {
// Shared data is bound once at construction; state hooks take no arguments.
class FSMState {
public:
    FSMState(State id, const robot_model::QuadrupedRobot& model,
             const legged_parameters::Params& params, ControlContext* context,
             const State& previous_state);
    virtual ~FSMState() = default;
    virtual void enter() {}
    virtual void run() = 0;
    virtual void exit() {}
    virtual State checkChange() const = 0;
    virtual double inferenceTimeMs() const { return -1.0; }
    const State state_id;

protected:
    void target(const Vec12& q, LowlevelCmd* command) const;
    bool Interpolate(double& percent, const Vec12& start_pos,
                     const Vec12& target_pos, double duration_seconds,
                     double dt, LowlevelCmd* command) const;
    bool PosInterpolate(double& percent, const Mat3x4& start_feetpos,
                        const Mat3x4& target_feetpos, double duration_seconds,
                        double dt, LowlevelCmd* command) const;
    const robot_model::QuadrupedRobot& robot_model_;
    const legged_parameters::Params& params_;
    ControlContext* context_;
    const State& previous_state_;
};
}  // namespace legged_controller
