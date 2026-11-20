/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include <array>
#include <cstddef>
#include <legged_parameters/policy_parameters.hpp>
#include <memory>
#include <vector>

#include "policy_runtime/inference_runtime.hpp"
#include "policy_runtime/observation_buffer.hpp"

namespace policy_runtime {

using Parameters = policy_parameters::Params::MapNames;

struct PolicyInput {
    size_t episode = 0;        // Queue metadata; excluded from model observations.
    std::vector<float> q, dq;  // Controller joint order.
    std::array<float, 4> base_quat{1.0f, 0.0f, 0.0f,
                                   0.0f};  // Quaternion in w, x, y, z order; body to world.
    std::array<float, 3> ang_vel{};        // Body-frame angular velocity in rad/s.
    std::array<float, 3> commands{};       // Forward, lateral, and yaw commands before rate limiting and scaling.
};

struct PolicyOutput {
    size_t episode = 0;  // Match outputs to the current policy episode.
    std::vector<float> q, dq, kp, kd,
        tau;  // Controller joint order; tau contains feedforward torque only.
};

// Fixed policy parameters and state for one inference sequence.
class PolicyRuntime {
public:
    PolicyRuntime(const Parameters& params, size_t num_of_dofs);
    void Reset();  // Initialize observations, outputs and episode history.

    // Compute one policy step; return nullptr if model output is invalid.
    // Invalid observations may throw an exception.
    const PolicyOutput* Compute(const PolicyInput& input);
    // One clipped observation frame, in configured term order.
    const std::vector<float>& ComputeObservation(const PolicyInput& input);
    // Clip and scale policy actions, then map them to controller joint order.
    const PolicyOutput* ComputeOutput(const std::vector<float>& actions);

private:
    const Parameters params_;
    const size_t num_of_dofs_;
    size_t num_observations_ = 0;
    ObservationBuffer history_obs_buf_;
    std::unique_ptr<InferenceRuntime::Model> model_;
    std::vector<float> obs_;
    std::vector<float>
        actions_;  // Previous clipped actions, in policy joint order.
    std::array<double, 3> prev_commands_{};
    size_t episode_length_buf_ = 0;
    PolicyOutput output_;
};

}  // namespace policy_runtime
