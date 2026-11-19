// Copyright (c) 2024-2025 Ziqi Fan
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <legged_parameters/policy_parameters.hpp>
#include <memory>
#include <string>
#include <vector>

#include "policy_runtime/inference_runtime.hpp"
#include "policy_runtime/observation_buffer.hpp"

namespace policy_runtime {

using Parameters = policy_parameters::Params;

struct PolicyInput {
    size_t episode = 0;        // Queue metadata; excluded from model observations.
    std::vector<float> q, dq;  // controller joint order
    std::array<float, 4> base_quat{1.0f, 0.0f, 0.0f,
                                   0.0f};  // wxyz, body -> world
    std::array<float, 3> ang_vel{};        // body frame
    std::array<float, 3> commands{};       // vx, vy, yaw rate
};

struct PolicyOutput {
    size_t episode = 0;  // Match outputs to the current policy episode.
    std::vector<float> q, dq, kp, kd,
        tau;  // controller joint order; tau is feed-forward only
};

// Fixed parameters are supplied once; each Compute consumes one policy step.
class PolicyRuntime {
public:
    PolicyRuntime(const Parameters& params, size_t num_of_dofs);
    void Reset();  // Initialize observations, outputs and episode history.

    // One policy step: observation -> history -> inference -> output; nullptr
    // on inference failure.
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
