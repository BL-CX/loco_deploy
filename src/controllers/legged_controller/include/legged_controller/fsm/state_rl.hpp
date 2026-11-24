/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include <tbb/concurrent_queue.h>

#include <atomic>
#include <cstddef>
#include <memory>
#include <policy_runtime/policy_runtime.hpp>
#include <thread>
#include <vector>

#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
// Samples robot inputs and applies joint actions; PolicyRuntime builds all policy observations.
class StateRL final : public FSMState {
public:
    StateRL(State id, const robot_model::QuadrupedRobot& model,
            const legged_parameters::Params& params,
            const policy_runtime::Parameters& policy,
            ControlContext* context, const State& previous_state);
    ~StateRL() override;
    void enter() override;
    void run() override;
    void exit() override;
    State checkChange() const override;
    double inferenceTimeMs() const override { return inference_ms_.load(std::memory_order_relaxed); }

private:
    enum class WorkerState { Idle,
                             Running,
                             Failed,
                             Stopping };
    void sendInput();
    void runPolicy();

    std::unique_ptr<policy_runtime::PolicyRuntime> runtime_;
    policy_runtime::PolicyInput policy_input_;  // Proprioception, commands and raw camera frames.
    std::vector<float> last_actions_;           // Last applied clipped actions, in policy order.
    const policy_runtime::Parameters policy_;
    tbb::concurrent_bounded_queue<policy_runtime::PolicyInput> input_queue_;
    tbb::concurrent_bounded_queue<std::vector<float>> output_queue_;
    size_t num_of_dofs_ = 0;
    std::atomic<size_t> step_count_{0};
    std::atomic<double> inference_ms_{-1.0};
    std::atomic<WorkerState> worker_state_{WorkerState::Idle};
    std::thread worker_;
};
}  // namespace legged_controller
