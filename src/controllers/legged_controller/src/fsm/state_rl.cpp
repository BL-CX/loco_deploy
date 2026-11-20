/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_rl.hpp"

#include <chrono>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

namespace legged_controller {
StateRL::StateRL(State id, const robot_model::QuadrupedRobot &model,
                 const legged_parameters::Params &params,
                 const policy_runtime::Parameters &policy,
                 const RobotState &state, const UserInput &input,
                 RobotCommand &command, const State &previous_state)
    : FSMState(id, model, params, state, input, command, previous_state),
      policy_period_(policy.policy_period) {
    input_queue_.set_capacity(1);
    output_queue_.set_capacity(1);
    policy_input_.q.resize(12);
    policy_input_.dq.resize(12);
    if (policy.model_path.empty()) return;
    runtime_ = std::make_unique<policy_runtime::PolicyRuntime>(
        policy, params_.joints.size());
    worker_ = std::thread(&StateRL::runPolicy, this);
}

StateRL::~StateRL() {
    stopping_ = true;
    if (worker_.joinable()) worker_.join();
}

void StateRL::enter() {
    ++episode_;
    inference_failed_ = false;
    sendInput(episode_);
}

void StateRL::exit() {
    sendInput(0);  // Pause inference without waiting for it.
}

void StateRL::run() {
    if (!runtime_) return;
    sendInput(episode_);
    if (output_queue_.try_pop(policy_output_) &&
        policy_output_.episode == episode_) {
        inference_failed_ = policy_output_.q.empty();
        if (!inference_failed_) {
            for (int i = 0; i < 12; ++i) {
                robot_command_.motor_command.q[i] = policy_output_.q[i];
                robot_command_.motor_command.dq[i] = policy_output_.dq[i];
                robot_command_.motor_command.kp[i] = policy_output_.kp[i];
                robot_command_.motor_command.kd[i] = policy_output_.kd[i];
                robot_command_.motor_command.tau[i] = policy_output_.tau[i];
            }
        }
    }
}

void StateRL::sendInput(size_t episode) {
    policy_input_.episode = episode;
    for (int i = 0; i < 12; ++i) {
        policy_input_.q[i] = static_cast<float>(robot_state_.motor_state.q[i]);
        policy_input_.dq[i] =
            static_cast<float>(robot_state_.motor_state.dq[i]);
    }
    policy_input_.base_quat = {
        static_cast<float>(robot_state_.imu.quaternion.w()),
        static_cast<float>(robot_state_.imu.quaternion.x()),
        static_cast<float>(robot_state_.imu.quaternion.y()),
        static_cast<float>(robot_state_.imu.quaternion.z())};
    for (int i = 0; i < 3; ++i) {
        policy_input_.ang_vel[i] =
            static_cast<float>(robot_state_.imu.gyroscope[i]);
    }
    policy_input_.commands = {static_cast<float>(user_input_.ly),
                              static_cast<float>(user_input_.lx),
                              static_cast<float>(user_input_.rx)};
    policy_runtime::PolicyInput old;
    input_queue_.try_pop(old);
    input_queue_.try_push(policy_input_);
}

void StateRL::runPolicy() {
    const std::chrono::duration<double> period(policy_period_);
    policy_runtime::PolicyInput input;
    size_t episode = 0;
    while (!stopping_) {
        const auto next_step = std::chrono::steady_clock::now() + period;
        input_queue_.try_pop(
            input);  // Keep the previous snapshot if no newer one arrived.
        if (input.episode != 0) {
            if (input.episode != episode) {
                runtime_->Reset();
                episode = input.episode;
            }
            policy_runtime::PolicyOutput output;
            try {
                if (const auto *result = runtime_->Compute(input)) {
                    output = *result;
                }
            } catch (const std::exception &) {
                // An empty output tells the control thread to enter Passive.
            }
            output.episode = episode;
            policy_runtime::PolicyOutput old;
            output_queue_.try_pop(old);
            output_queue_.try_push(output);
        }
        std::this_thread::sleep_until(next_step);
    }
}

State StateRL::checkChange() const {
    if (!runtime_ || inference_failed_) {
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
