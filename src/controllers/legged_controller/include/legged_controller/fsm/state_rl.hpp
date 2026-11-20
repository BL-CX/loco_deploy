/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <thread>

#include <policy_runtime/policy_runtime.hpp>
#include <tbb/concurrent_queue.h>

#include "legged_controller/fsm/state.hpp"

namespace legged_controller {
class StateRL final : public FSMState {
public:
    StateRL(State id, const robot_model::QuadrupedRobot& model,
            const legged_parameters::Params& params,
            const policy_runtime::Parameters& policy,
            const RobotState& state, const UserInput& input,
            RobotCommand& command, const State& previous_state);
    ~StateRL() override;
    void enter() override;
    void run() override;
    void exit() override;
    State checkChange() const override;

private:
    void sendInput(size_t episode);
    void runPolicy();

    std::unique_ptr<policy_runtime::PolicyRuntime> runtime_;
    policy_runtime::PolicyInput policy_input_;    // Control-thread snapshot.
    policy_runtime::PolicyOutput policy_output_;  // Control-thread receive buffer.
    const double policy_period_;
    tbb::concurrent_bounded_queue<policy_runtime::PolicyInput> input_queue_;
    tbb::concurrent_bounded_queue<policy_runtime::PolicyOutput> output_queue_;
    size_t episode_ = 0;
    bool inference_failed_ = false;
    std::atomic<bool> stopping_{false};
    std::thread worker_;
};
}  // namespace legged_controller
