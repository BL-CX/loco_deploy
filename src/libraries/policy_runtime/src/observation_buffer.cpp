/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "policy_runtime/observation_buffer.hpp"

#include <algorithm>
#include <numeric>
#include <stdexcept>

ObservationBuffer::ObservationBuffer() {}

ObservationBuffer::ObservationBuffer(int num_envs,
                                     const std::vector<int>& obs_dims,
                                     int history_length,
                                     const std::string& priority)
    : num_envs(num_envs),
      obs_dims(obs_dims),
      priority(priority),
      history_length(history_length) {
    if (num_envs <= 0 || history_length <= 0 || obs_dims.empty() ||
        std::any_of(obs_dims.begin(), obs_dims.end(),
                    [](int dim) { return dim <= 0; })) {
        throw std::invalid_argument(
            "Observation buffer dimensions must be positive");
    }
    if (priority != "time" && priority != "term") {
        throw std::invalid_argument(
            "Observation priority must be time or term");
    }
    num_obs = std::accumulate(obs_dims.begin(), obs_dims.end(), 0);
    num_obs_total = num_obs;

    // Initialize buffer: [env][time][obs].
    obs_buf.assign(
        num_envs, std::vector<std::vector<float>>(
                      history_length, std::vector<float>(num_obs_total, 0.0f)));
}

void ObservationBuffer::reset(std::vector<int> reset_idxs,
                              const std::vector<float>& new_obs) {
    if (obs_buf.empty() ||
        new_obs.size() != static_cast<size_t>(num_obs_total)) {
        return;
    }
    // Copy new observation data to all time steps in the selected environments.
    for (int env_idx : reset_idxs) {
        if (env_idx < 0 || env_idx >= num_envs) continue;
        for (int t = 0; t < history_length; ++t) {
            obs_buf[env_idx][t] = new_obs;
        }
    }
}

void ObservationBuffer::insert(const std::vector<float>& new_obs) {
    if (obs_buf.empty() ||
        new_obs.size() != static_cast<size_t>(num_obs_total)) {
        return;
    }

    // Shift historical observations forward by one position for all
    // environments
    for (int env_idx = 0; env_idx < num_envs; ++env_idx) {
        // Move from back to front to avoid overwriting
        for (int t = history_length - 1; t > 0; --t) {
            obs_buf[env_idx][t] = obs_buf[env_idx][t - 1];
        }

        // Insert new observation at the first position
        obs_buf[env_idx][0] = new_obs;
    }
}

/**
 * @brief Gets history of observations indexed by obs_ids.
 *
 * @param obs_ids An array of integers with which to index the desired
 *                observations, where 0 is the latest observation and
 *                history_length - 1 is the oldest observation.
 * @return A vector containing the concatenated observations.
 */
std::vector<float> ObservationBuffer::get_obs_vec(
    const std::vector<int64_t>& obs_ids) {
    if (obs_buf.empty() || obs_ids.empty()) {
        return std::vector<float>();
    }

    // History indices are ages, not observation term indices.
    std::vector<float> output;
    output.reserve(static_cast<size_t>(num_envs) * obs_ids.size() *
                   num_obs_total);

    if (this->priority == "time") {
        // Time priority: iterate environments first, then time steps, finally
        // observation dimensions
        for (int env_idx = 0; env_idx < num_envs; ++env_idx) {
            for (int obs_id : obs_ids) {
                if (obs_id >= 0 && obs_id < history_length) {
                    // obs_id=0 is newest (at index 0), obs_id=N is oldest (at
                    // index N)
                    int slice_idx = obs_id;
                    for (int i = 0; i < num_obs_total; ++i) {
                        output.push_back(obs_buf[env_idx][slice_idx][i]);
                    }
                }
            }
        }
    } else if (this->priority == "term") {
        // Term priority: iterate environments first, then observation terms,
        // finally time steps
        for (int env_idx = 0; env_idx < num_envs; ++env_idx) {
            int obs_offset = 0;
            for (size_t i = 0; i < obs_dims.size(); ++i) {
                int dim = obs_dims[i];
                for (int step : obs_ids) {
                    if (step >= 0 && step < history_length) {
                        // step=0 is newest (at index 0), step=N is oldest (at
                        // index N)
                        int time_offset = step;
                        for (int j = 0; j < dim; ++j) {
                            output.push_back(
                                obs_buf[env_idx][time_offset][obs_offset + j]);
                        }
                    }
                }
                obs_offset += dim;
            }
        }
    }

    return output;
}
