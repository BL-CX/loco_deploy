#pragma once
#include <Eigen/Geometry>
#include <legged_parameters/legged_parameters.hpp>
#include <policy_runtime/policy_runtime.hpp>
#include <robot_model/types.hpp>
#include <string>
#include <vector>

namespace legged_controller {
using robot_model::Mat3x4;
using robot_model::Vec12;

// View generated joint arrays as Eigen values at the point of use; no parameter
// copies.
inline Eigen::Map<const Vec12> JointVector(const std::vector<double>& values) {
    return Eigen::Map<const Vec12>(values.data());
}

enum class UserCommand : int {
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

struct RobotState {
    struct MotorState {
        Vec12 q = Vec12::Zero();
        Vec12 dq = Vec12::Zero();
        Vec12 tau = Vec12::Zero();  // Effort feedback from the hardware state
                                    // interface.
    } motor_state;
    struct Imu {
        Eigen::Quaterniond quaternion = Eigen::Quaterniond::Identity();
        robot_model::Vec3 gyroscope = robot_model::Vec3::Zero();
        robot_model::Vec3 accelerometer = robot_model::Vec3::Zero();
    } imu;
};
struct RobotCommand {
    struct MotorCommand {
        Vec12 q = Vec12::Zero();
        Vec12 dq = Vec12::Zero();
        Vec12 kp = Vec12::Zero();
        Vec12 kd = Vec12::Zero();
        Vec12 tau =
            Vec12::Zero();  // Feedforward, never the complete PD torque.
    } motor_command;
};
struct UserInput {
    double lx = 0, ly = 0, rx = 0, ry = 0;
    UserCommand command = UserCommand::NONE;
};

using Parameters = legged_parameters::Params;

struct Policies {
    policy_runtime::Parameters policy0, policy1, policy2, policy3, policy4;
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
