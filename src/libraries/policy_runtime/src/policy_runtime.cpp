// Copyright (c) 2024-2025 Ziqi Fan
// SPDX-License-Identifier: Apache-2.0
#include "policy_runtime/policy_runtime.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace policy_runtime {
PolicyRuntime::PolicyRuntime(const policy_parameters::Params& params, size_t num_of_dofs)
    : params_(params), num_of_dofs_(num_of_dofs) {
    if (num_of_dofs_ == 0 || params_.observations.empty() ||
        params_.rl_joint_mapping.size() != num_of_dofs_ ||
        params_.default_dof_pos.size() != num_of_dofs_ ||
        params_.rl_kp.size() != num_of_dofs_ ||
        params_.rl_kd.size() != num_of_dofs_ ||
        params_.action_scale.size() != num_of_dofs_ ||
        params_.commands_scale.size() != 3 ||
        !std::isfinite(params_.policy_period) || params_.policy_period <= 0 ||
        !std::isfinite(params_.phase_period) || params_.phase_period <= 0 ||
        !std::isfinite(params_.clip_obs) || params_.clip_obs <= 0 ||
        !std::isfinite(params_.commands_rate_max) ||
        params_.commands_rate_max < 0) {
        throw std::invalid_argument("Invalid policy dimensions or timing");
    }
    std::vector<bool> mapped(num_of_dofs_, false);
    for (auto joint : params_.rl_joint_mapping) {
        if (joint < 0 || static_cast<size_t>(joint) >= num_of_dofs_ ||
            mapped[joint]) {
            throw std::invalid_argument(
                "Policy joint mapping must be a permutation");
        }
        mapped[joint] = true;
    }
    const bool clipped = !params_.clip_actions_lower.empty() ||
                         !params_.clip_actions_upper.empty();
    if (clipped && (params_.clip_actions_lower.size() != num_of_dofs_ ||
                    params_.clip_actions_upper.size() != num_of_dofs_)) {
        throw std::invalid_argument("Action bounds must match the joint count");
    }
    for (size_t i = 0; i < num_of_dofs_; ++i) {
        if (!std::isfinite(params_.default_dof_pos[i]) ||
            !std::isfinite(params_.action_scale[i]) ||
            !std::isfinite(params_.rl_kp[i]) || params_.rl_kp[i] < 0 ||
            !std::isfinite(params_.rl_kd[i]) || params_.rl_kd[i] < 0 ||
            (clipped &&
             (!std::isfinite(params_.clip_actions_lower[i]) ||
              !std::isfinite(params_.clip_actions_upper[i]) ||
              params_.clip_actions_lower[i] > params_.clip_actions_upper[i]))) {
            throw std::invalid_argument(
                "Invalid policy gains, positions or action bounds");
        }
    }
    for (double scale :
         {params_.ang_vel_scale, params_.dof_pos_scale, params_.dof_vel_scale,
          params_.commands_scale[0], params_.commands_scale[1],
          params_.commands_scale[2]}) {
        if (!std::isfinite(scale))
            throw std::invalid_argument("Non-finite observation scale");
    }
    for (auto age : params_.observations_history) {
        if (age < 0 || age >= std::numeric_limits<int>::max()) {
            throw std::invalid_argument("Invalid observation history age");
        }
    }
    std::vector<int> obs_dims;
    for (const auto& name : params_.observations) {
        if (name == "ang_vel" || name == "gravity_vec" || name == "commands") {
            obs_dims.push_back(3);
        } else if (name == "phase") {
            obs_dims.push_back(2);
        } else if (name == "dof_pos" || name == "dof_vel" ||
                   name == "actions") {
            obs_dims.push_back(num_of_dofs_);
        } else {
            throw std::invalid_argument("Unknown observation term: " + name);
        }
    }
    for (int dim : obs_dims) {
        num_observations_ += dim;
    }
    if (!params_.observations_history.empty()) {
        const int history_length =
            *std::max_element(params_.observations_history.begin(),
                              params_.observations_history.end()) +
            1;
        history_obs_buf_ = ObservationBuffer(
            1, obs_dims, history_length, params_.observations_history_priority);
    }
    model_ = InferenceRuntime::ModelFactory::load_model(params_.model_path);
    if (!model_) {
        throw std::runtime_error("Failed to load policy model: " +
                                 params_.model_path);
    }
    Reset();
}

void PolicyRuntime::Reset() {
    const size_t num_of_dofs = num_of_dofs_;
    obs_.clear();
    obs_.resize(num_observations_, 0.0f);
    actions_.clear();
    actions_.resize(num_of_dofs, 0.0f);
    output_.q.clear();
    output_.q.resize(num_of_dofs, 0.0f);
    output_.dq.clear();
    output_.dq.resize(num_of_dofs, 0.0f);
    output_.kp.clear();
    output_.kp.resize(num_of_dofs, 0.0f);
    output_.kd.clear();
    output_.kd.resize(num_of_dofs, 0.0f);
    output_.tau.clear();
    output_.tau.resize(num_of_dofs, 0.0f);

    for (size_t i = 0; i < num_of_dofs; ++i) {
        const size_t joint = params_.rl_joint_mapping[i];
        output_.q[joint] = params_.default_dof_pos[i];
    }
    prev_commands_ = {0.0f, 0.0f, 0.0f};
    episode_length_buf_ = 0;

    if (!params_.observations_history.empty()) {
        const std::vector<int> reset_envs = {0};
        history_obs_buf_.reset(reset_envs, obs_);
    }
}

const std::vector<float>& PolicyRuntime::ComputeObservation(
    const PolicyInput& input) {
    Eigen::Quaternionf quat(input.base_quat[0], input.base_quat[1],
                            input.base_quat[2], input.base_quat[3]);
    if (input.q.size() != num_of_dofs_ || input.dq.size() != num_of_dofs_ ||
        !quat.coeffs().allFinite() || !std::isfinite(quat.norm()) ||
        quat.norm() < 1e-6f) {
        throw std::invalid_argument("Invalid policy joint state or quaternion");
    }
    for (const auto* values : {&input.q, &input.dq}) {
        if (!std::all_of(values->begin(), values->end(),
                         [](float value) { return std::isfinite(value); })) {
            throw std::invalid_argument("Non-finite policy joint state");
        }
    }
    for (size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(input.commands[i]) ||
            !std::isfinite(input.ang_vel[i])) {
            throw std::invalid_argument(
                "Non-finite policy command or angular velocity");
        }
    }
    quat.normalize();
    const Eigen::Vector3f gravity =
        quat.conjugate() * Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    std::array<double, 3> commands = {input.commands[0], input.commands[1],
                                      input.commands[2]};

    for (size_t i = 0; i < commands.size(); ++i) {
        commands[i] =
            prev_commands_[i] + std::clamp(commands[i] - prev_commands_[i],
                                           -params_.commands_rate_max,
                                           params_.commands_rate_max);
    }
    prev_commands_ = commands;

    // Build each observation term in policy order, then concatenate in config
    // order.
    std::vector<std::vector<double>> obs_list;
    obs_list.reserve(params_.observations.size());
    for (const auto& name : params_.observations) {
        if (name == "ang_vel") {
            obs_list.push_back({input.ang_vel[0] * params_.ang_vel_scale,
                                input.ang_vel[1] * params_.ang_vel_scale,
                                input.ang_vel[2] * params_.ang_vel_scale});
        } else if (name == "gravity_vec") {
            obs_list.push_back({gravity.x(), gravity.y(), gravity.z()});
        } else if (name == "commands") {
            obs_list.push_back({commands[0] * params_.commands_scale[0],
                                commands[1] * params_.commands_scale[1],
                                commands[2] * params_.commands_scale[2]});
        } else if (name == "phase") {
            const float command_norm = std::sqrt(commands[0] * commands[0] +
                                                 commands[1] * commands[1] +
                                                 commands[2] * commands[2]);
            const double phase =
                std::fmod(episode_length_buf_ * params_.policy_period,
                          params_.phase_period) /
                params_.phase_period;
            if (command_norm < 0.1f) {
                obs_list.push_back({0.0f, 0.0f});
            } else {
                obs_list.push_back(
                    {static_cast<float>(std::sin(phase * 2 * M_PI)),
                     static_cast<float>(std::cos(phase * 2 * M_PI))});
            }
        } else if (name == "dof_pos") {
            std::vector<double> dof_pos(num_of_dofs_);
            for (size_t i = 0; i < dof_pos.size(); ++i) {
                dof_pos[i] = (input.q[params_.rl_joint_mapping[i]] -
                              params_.default_dof_pos[i]) *
                             params_.dof_pos_scale;
            }
            obs_list.push_back(dof_pos);
        } else if (name == "dof_vel") {
            std::vector<double> dof_vel(num_of_dofs_);
            for (size_t i = 0; i < dof_vel.size(); ++i) {
                dof_vel[i] = input.dq[params_.rl_joint_mapping[i]] *
                             params_.dof_vel_scale;
            }
            obs_list.push_back(dof_vel);
        } else if (name == "actions") {
            obs_list.emplace_back(actions_.begin(), actions_.end());
        }
    }

    obs_.clear();
    for (const auto& obs_vec : obs_list) {
        for (double value : obs_vec) {
            obs_.push_back(
                std::clamp(value, -params_.clip_obs, params_.clip_obs));
        }
    }
    return obs_;
}

const PolicyOutput* PolicyRuntime::ComputeOutput(
    const std::vector<float>& actions) {
    if (actions.size() != num_of_dofs_) {
        return nullptr;
    }
    for (float action : actions) {
        if (!std::isfinite(action)) {
            return nullptr;
        }
    }
    actions_ = actions;
    for (size_t i = 0; i < actions_.size(); ++i) {
        if (!params_.clip_actions_lower.empty()) {
            actions_[i] =
                std::clamp<double>(actions_[i], params_.clip_actions_lower[i],
                                   params_.clip_actions_upper[i]);
        }
        const size_t joint = params_.rl_joint_mapping[i];
        output_.q[joint] =
            params_.default_dof_pos[i] + actions_[i] * params_.action_scale[i];
        if (!std::isfinite(output_.q[joint])) return nullptr;
        output_.kp[joint] = params_.rl_kp[i];
        output_.kd[joint] = params_.rl_kd[i];
    }
    return &output_;
}

const PolicyOutput* PolicyRuntime::Compute(const PolicyInput& input) {
    ++episode_length_buf_;
    auto model_input = ComputeObservation(input);
    if (!params_.observations_history.empty()) {
        history_obs_buf_.insert(model_input);
        model_input =
            history_obs_buf_.get_obs_vec(params_.observations_history);
    }
    const auto actions = model_->forward({model_input});
    return ComputeOutput(actions);
}

}  // namespace policy_runtime
