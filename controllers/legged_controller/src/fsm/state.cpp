// Action interpolation ported from rl_sar, Copyright (c) 2025-2026 zyp,
// Apache-2.0. Common interpolation used by the action states.
#include "legged_controller/fsm/state.hpp"

#include <algorithm>

namespace legged_controller {
using robot_model::FrameType;

FSMState::FSMState(State id, const robot_model::QuadrupedRobot& model,
                   const legged_parameters::Params& params, const RobotState& state,
                   const UserInput& input, RobotCommand& command,
                   const State& previous_state)
    : state_id(id),
      robot_model_(model),
      params_(params),
      robot_state_(state),
      user_input_(input),
      robot_command_(command),
      previous_state_(previous_state) {}

void FSMState::target(const Vec12& q, RobotCommand& command) const {
    command.motor_command.q = q;
    command.motor_command.dq.setZero();
    command.motor_command.kp = JointVector(params_.fsm.fixed_kp);
    command.motor_command.kd = JointVector(params_.fsm.fixed_kd);
    command.motor_command.tau.setZero();
}

bool FSMState::Interpolate(double& percent, const Vec12& start_pos,
                           const Vec12& target_pos, double duration_seconds,
                           double dt, RobotCommand& command) const {
    if (percent >= 1) {
        return false;
    }
    percent = std::min(1.0, percent + dt / duration_seconds);
    target((1 - percent) * start_pos + percent * target_pos, command);
    return true;  // Emit the endpoint once; advance stages on the following
                  // control cycle.
}

bool FSMState::PosInterpolate(double& percent, const Mat3x4& start_feetpos,
                              const Mat3x4& target_feetpos,
                              double duration_seconds, double dt,
                              RobotCommand& command) const {
    if (percent >= 1) {
        return false;
    }
    percent = std::min(1.0, percent + dt / duration_seconds);
    const Mat3x4 current_feetpos =
        (1 - percent) * start_feetpos + percent * target_feetpos;
    target(robot_model_.getQ(current_feetpos, FrameType::BODY), command);
    return true;
}

}  // namespace legged_controller
