// State behavior ported from rl_sar, Copyright (c) 2025-2026 zyp, Apache-2.0.
#include "legged_controller/fsm/state_freestand.hpp"

#include <Eigen/Geometry>
#include <algorithm>

namespace legged_controller {
void StateFreeStand::enter() {
    init_feet_pos_ = robot_model_.getFeet2BPositions(
        robot_model::vec12ToVec34(robot_state_.motor_state.q),
        robot_model::FrameType::BODY);
    prev_row_ = prev_pitch_ = prev_yaw_ = prev_height_ = 0;
}

void StateFreeStand::run() {
    constexpr double pi = 3.14159265358979323846;
    const auto limit_rate = [this](double desired, double previous,
                                   double rate) {
        return previous + std::clamp(desired - previous,
                                     -rate * (1.0 / params_.update_rate),
                                     rate * (1.0 / params_.update_rate));
    };
    // Match rl_sar's limits and rates at its 200 Hz baseline, expressed per
    // second.
    prev_row_ =
        limit_rate(-user_input_.lx * 20 * pi / 180, prev_row_, 100 * pi / 180);
    prev_pitch_ =
        limit_rate(user_input_.ly * 15 * pi / 180, prev_pitch_, 100 * pi / 180);
    prev_yaw_ =
        limit_rate(user_input_.rx * 20 * pi / 180, prev_yaw_, 100 * pi / 180);
    prev_height_ = limit_rate(user_input_.ry * .04, prev_height_, .2);
    const Eigen::Matrix3d rot_m =
        (Eigen::AngleAxisd(prev_yaw_, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(prev_pitch_, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(prev_row_, Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    Mat3x4 feet_pos;
    for (int i = 0; i < 4; ++i) {
        feet_pos.col(i) =
            rot_m.transpose() *
            (init_feet_pos_.col(i) - Eigen::Vector3d(0, 0, prev_height_));
    }
    target(robot_model_.getQ(feet_pos, robot_model::FrameType::BODY),
           robot_command_);
}

State StateFreeStand::checkChange() const {
    switch (user_input_.command) {
        case UserCommand::PASSIVE:
            return State::Passive;
        case UserCommand::GET_UP:
            return State::GetUp;
        case UserCommand::GET_DOWN:
            return State::GetDown;
        default:
            return State::FreeStand;
    }
}
}  // namespace legged_controller
