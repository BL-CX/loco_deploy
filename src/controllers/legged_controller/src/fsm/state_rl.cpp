/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_rl.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <exception>

namespace legged_controller {
StateRL::StateRL(State id, const robot_model::QuadrupedRobot &model,
                 const legged_parameters::Params &params,
                 const policy_runtime::Parameters &policy,
                 const RobotState &state, const UserInput &input,
                 RobotCommand &command, const State &previous_state)
    : FSMState(id, model, params, state, input, command, previous_state),
      policy_(policy) {
    input_queue_.set_capacity(1);
    output_queue_.set_capacity(1);
    num_of_dofs_ = params_.joints.size();
    policy_input_.q.resize(num_of_dofs_);
    policy_input_.dq.resize(num_of_dofs_);
    if (policy.model_path.empty()) return;
    runtime_ = std::make_unique<policy_runtime::PolicyRuntime>(policy, num_of_dofs_);
    worker_ = std::thread(&StateRL::runPolicy, this);
}

StateRL::~StateRL() {
    worker_state_ = WorkerState::Stopping;
    if (worker_.joinable()) worker_.join();
}

void StateRL::enter() {
    if (!runtime_) return;
    output_queue_.try_pop(last_actions_);
    last_actions_.assign(num_of_dofs_, 0.0f);
    policy_input_.commands.fill(0.0f);
    sendInput();
    step_count_ = 0;
    worker_state_ = WorkerState::Running;
}

void StateRL::exit() {
    worker_state_ = WorkerState::Idle;
}

void StateRL::run() {
    if (output_queue_.try_pop(last_actions_) && step_count_ > 10) {
        robot_command_.motor_command.dq.setZero();
        robot_command_.motor_command.tau.setZero();
        for (size_t i = 0; i < num_of_dofs_; ++i) {
            const size_t joint = policy_.rl_joint_mapping[i];
            robot_command_.motor_command.q[joint] = policy_.default_dof_pos[i] +
                                                    last_actions_[i] * policy_.action_scale[i];
            robot_command_.motor_command.kp[joint] = policy_.rl_kp[i];
            robot_command_.motor_command.kd[joint] = policy_.rl_kd[i];
        }
    }
    sendInput();
}

void StateRL::sendInput() {
    policy_input_.actions = last_actions_;
    std::copy_n(robot_state_.motor_state.q.data(), num_of_dofs_, policy_input_.q.begin());
    std::copy_n(robot_state_.motor_state.dq.data(), num_of_dofs_, policy_input_.dq.begin());
    policy_input_.base_quat[0] = robot_state_.imu.quaternion.w();
    policy_input_.base_quat[1] = robot_state_.imu.quaternion.x();
    policy_input_.base_quat[2] = robot_state_.imu.quaternion.y();
    policy_input_.base_quat[3] = robot_state_.imu.quaternion.z();
    std::copy_n(robot_state_.imu.gyroscope.data(), 3, policy_input_.ang_vel.begin());
    const std::array<double, 3> commands = {user_input_.ly, user_input_.lx, user_input_.rx};
    for (size_t i = 0; i < commands.size(); ++i) {
        policy_input_.commands[i] += std::clamp(
            commands[i] - policy_input_.commands[i], -policy_.commands_rate_max, policy_.commands_rate_max);
    }
    policy_runtime::PolicyInput old;
    input_queue_.try_pop(old);
    input_queue_.try_push(policy_input_);
}

void StateRL::runPolicy() {
    const std::chrono::duration<double> period(policy_.policy_period);
    policy_runtime::PolicyInput input;
    while (worker_state_ != WorkerState::Stopping) {
        const auto next_step = std::chrono::steady_clock::now() + period;
        if (worker_state_ == WorkerState::Running) {
            try {
                input_queue_.try_pop(input);  // Keep the last snapshot if empty.
                input.step_count = ++step_count_;
                auto output = runtime_->Compute(input);
                for (size_t i = 0; i < num_of_dofs_; ++i) {
                    output[i] = std::clamp<double>(output[i], policy_.clip_actions_lower[i], policy_.clip_actions_upper[i]);
                }
                std::vector<float> old;
                output_queue_.try_pop(old);
                output_queue_.try_push(output);
            } catch (const std::exception &) {
                worker_state_ = WorkerState::Failed;
            }
        }
        std::this_thread::sleep_until(next_step);
    }
}

State StateRL::checkChange() const {
    if (!runtime_ || worker_state_ == WorkerState::Failed) {
        return State::Passive;
    }
    switch (user_input_.command) {
        case UserCommand::PASSIVE:
            return State::Passive;
        case UserCommand::GET_UP:
            return State::GetUp;
        case UserCommand::GET_DOWN:
            return State::GetDown;
        default:
            return state_id;
    }
}
}  // namespace legged_controller
