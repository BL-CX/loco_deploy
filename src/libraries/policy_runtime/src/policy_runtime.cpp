/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "policy_runtime/policy_runtime.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace policy_runtime {
PolicyRuntime::PolicyRuntime(const Parameters& params,
                             size_t num_of_dofs)
    : params_(params), num_of_dofs_(num_of_dofs) {
    std::vector<int> obs_dims;
    for (const auto& name : params_.observations) {
        if (name == "ang_vel" || name == "gravity_vec" || name == "commands") {
            obs_dims.push_back(3);
        } else if (name == "phase") {
            obs_dims.push_back(2);
        } else if (name == "dof_pos" || name == "dof_vel" ||
                   name == "actions") {
            obs_dims.push_back(num_of_dofs_);
        }
    }
    if (!params_.observations_history.empty()) {
        const int history_length = *std::max_element(params_.observations_history.begin(), params_.observations_history.end()) + 1;
        history_obs_buf_ = ObservationBuffer(1, obs_dims, history_length, params_.observations_history_priority);
    }
    model_ = InferenceRuntime::ModelFactory::load_model(params_.model_path);
    if (!model_) {
        throw std::runtime_error("Failed to load policy model: " + params_.model_path);
    }
}

const std::vector<float>& PolicyRuntime::ComputeObservation(
    const PolicyInput& input) {
    Eigen::Quaternionf quat(input.base_quat[0], input.base_quat[1],
                            input.base_quat[2], input.base_quat[3]);
    quat.normalize();
    const Eigen::Vector3f gravity =
        quat.conjugate() * Eigen::Vector3f(0.0f, 0.0f, -1.0f);

    // Build joint terms in policy order and concatenate terms in configured order.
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
            obs_list.push_back({input.commands[0] * params_.commands_scale[0],
                                input.commands[1] * params_.commands_scale[1],
                                input.commands[2] * params_.commands_scale[2]});
        } else if (name == "phase") {
            const float command_norm = std::sqrt(input.commands[0] * input.commands[0] +
                                                 input.commands[1] * input.commands[1] +
                                                 input.commands[2] * input.commands[2]);
            const double phase =
                std::fmod(input.step_count * params_.policy_period,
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
            obs_list.emplace_back(input.actions.begin(), input.actions.end());
        }
    }

    obs_.clear();
    for (const auto& obs_vec : obs_list) {
        for (double value : obs_vec) {
            if (!params_.clip_obs.empty()) {
                const double limit = params_.clip_obs[params_.clip_obs.size() == 1 ? 0 : obs_.size()];
                value = std::clamp(value, -limit, limit);
            }
            obs_.push_back(value);
        }
    }
    return obs_;
}

std::vector<float> PolicyRuntime::Compute(const PolicyInput& input) {
    auto model_input = ComputeObservation(input);
    if (!params_.observations_history.empty()) {
        if (input.step_count == 1) {
            history_obs_buf_.reset({0}, model_input);
        } else {
            history_obs_buf_.insert(model_input);
        }
        model_input =
            history_obs_buf_.get_obs_vec(params_.observations_history);
    }
    return model_->forward({model_input});
}

}  // namespace policy_runtime
