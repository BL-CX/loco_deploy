/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once
#include <Eigen/Geometry>
#include <array>
#include <control_input_msgs/msg/inputs.hpp>
#include <robot_model/types.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vector>

namespace legged_controller {
using robot_model::Mat3x4;
using robot_model::Vec12;

// View parameter arrays as Eigen vectors without copying.
inline Eigen::Map<const Vec12> JointVector(const std::vector<double>& values) {
    return Eigen::Map<const Vec12>(values.data());
}

enum UserCommand : int {
    NONE = 0,
    PASSIVE = 1,
    GET_UP = 2,
    GET_DOWN = 3,
    FREE_STAND = 4,
    RL0 = 5,
    RL1,
    RL2,
    RL3,
    RL4
};
enum class State {
    Passive = 1,
    GetUp,
    GetDown,
    FreeStand,
    RL0,
    RL1,
    RL2,
    RL3,
    RL4
};

struct LowlevelState {
    Vec12 joint_pos = Vec12::Zero();
    Vec12 joint_vel = Vec12::Zero();
    Vec12 joint_effort = Vec12::Zero();  // Measured joint effort.
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    robot_model::Vec3 angular_velocity = robot_model::Vec3::Zero();
    robot_model::Vec3 linear_acceleration = robot_model::Vec3::Zero();
    std::array<sensor_msgs::msg::Image::ConstSharedPtr, 5> depth{};  // Newest first.
};
struct LowlevelCmd {
    Vec12 joint_pos = Vec12::Zero();
    Vec12 joint_vel = Vec12::Zero();
    Vec12 joint_effort = Vec12::Zero();  // Feedforward torque; PD terms are applied separately.
    Vec12 kp = Vec12::Zero();
    Vec12 kd = Vec12::Zero();
};
using UserInput = control_input_msgs::msg::Inputs;

struct ControlContext {
    LowlevelState state;
    LowlevelCmd command;
    UserInput input;  // Snapshot copied from input_buffer_ once per control cycle.
};

inline const char* StateToString(State state) {
    switch (state) {
        case State::Passive:
            return "passive";
        case State::GetUp:
            return "get_up";
        case State::GetDown:
            return "get_down";
        case State::FreeStand:
            return "free_stand";
        case State::RL0:
            return "policy0";
        case State::RL1:
            return "policy1";
        case State::RL2:
            return "policy2";
        case State::RL3:
            return "policy3";
        case State::RL4:
            return "policy4";
    }
    return "unknown";
}
}  // namespace legged_controller
