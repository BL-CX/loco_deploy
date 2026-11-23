/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include <array>
#include <cstddef>
#include <legged_parameters/policy_parameters.hpp>
#include <memory>
#include <sensor_msgs/msg/image.hpp>
#include <vector>

#include "policy_runtime/inference_runtime.hpp"
#include "policy_runtime/observation_buffer.hpp"

namespace policy_runtime {

using Parameters = policy_parameters::Params::MapNames;

struct PolicyInput {
    size_t step_count = 0;  // Starts at 1 on each RL entry; drives history initialization and phase.
    std::vector<float> q, dq;  // Controller joint order.
    std::vector<float> actions;  // Previous clipped actions, in policy joint order.
    std::array<float, 4> base_quat{0.0f, 0.0f, 0.0f, 1.0f};  // Eigen order: x, y, z, w; body to world.
    std::array<float, 3> ang_vel{};        // Body-frame angular velocity in rad/s.
    std::array<float, 3> commands{};       // Forward, lateral, and yaw commands before scaling.
    std::array<sensor_msgs::msg::Image::ConstSharedPtr, 5> depth{};  // Newest first.
};

// Fixed policy parameters and state for one inference sequence.
class PolicyRuntime {
public:
    PolicyRuntime(const Parameters& params, size_t num_of_dofs);

    // Build observations/history and return raw model actions in policy order.
    std::vector<float> Compute(const PolicyInput& input);
    // One clipped observation frame, in configured term order.
    const std::vector<float>& ComputeObservation(const PolicyInput& input);

private:
    const Parameters params_;
    const size_t num_of_dofs_;
    ObservationBuffer history_obs_buf_;
    std::unique_ptr<InferenceRuntime::Model> model_;
    std::vector<float> obs_;
    std::vector<float> model_state_;  // Actor state, independent of depth encoding.

    // Visual processing: frame selection, preprocessing, encoder rate and feature cache.
    const std::vector<float>& ComputeDepthFeatures(const PolicyInput& input);
    std::unique_ptr<InferenceRuntime::Model> depth_encoder_;
    std::vector<float> depth_features_;
};

}  // namespace policy_runtime
