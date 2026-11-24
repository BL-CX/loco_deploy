/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "legged_controller/fsm/state_rl.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <exception>
#include <rclcpp/rclcpp.hpp>

namespace legged_controller {
StateRL::StateRL(State id, const robot_model::QuadrupedRobot &model,
                 const legged_parameters::Params &params,
                 const policy_runtime::Parameters &policy,
                 ControlContext* context, const State &previous_state)
    : FSMState(id, model, params, context, previous_state),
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
    inference_ms_.store(-1.0, std::memory_order_relaxed);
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
    if (!runtime_) return;
    if (output_queue_.try_pop(last_actions_) && step_count_ > 10) {
        context_->command.joint_vel.setZero();
        context_->command.joint_effort.setZero();
        for (size_t i = 0; i < num_of_dofs_; ++i) {
            const size_t joint = policy_.rl_joint_mapping[i];
            context_->command.joint_pos[joint] = policy_.default_dof_pos[i] +
                                              last_actions_[i] * policy_.action_scale[i];
            context_->command.kp[joint] = policy_.rl_kp[i];
            context_->command.kd[joint] = policy_.rl_kd[i];
        }
    }
    sendInput();
}

void StateRL::sendInput() {
    policy_input_.actions = last_actions_;
    std::copy_n(context_->state.joint_pos.data(), num_of_dofs_, policy_input_.q.begin());
    std::copy_n(context_->state.joint_vel.data(), num_of_dofs_, policy_input_.dq.begin());
    std::copy_n(context_->state.orientation.coeffs().data(), 4, policy_input_.base_quat.begin());
    std::copy_n(context_->state.angular_velocity.data(), 3, policy_input_.ang_vel.begin());
    const std::array<double, 3> commands = {context_->input.ly, context_->input.lx, context_->input.rx};
    for (size_t i = 0; i < commands.size(); ++i) {
        policy_input_.commands[i] += std::clamp(
            commands[i] - policy_input_.commands[i], -policy_.commands_rate_max, policy_.commands_rate_max);
    }
    policy_input_.depth = context_->state.depth;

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
                const auto inference_start = std::chrono::steady_clock::now();
                auto output = runtime_->Compute(input);
                inference_ms_.store(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - inference_start).count(),
                                    std::memory_order_relaxed);
                for (size_t i = 0; i < num_of_dofs_; ++i) {
                    output[i] = std::clamp<double>(output[i],
                                                   policy_.clip_actions_lower[policy_.clip_actions_lower.size() == 1 ? 0 : i],
                                                   policy_.clip_actions_upper[policy_.clip_actions_upper.size() == 1 ? 0 : i]);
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
    switch (context_->input.command) {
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
