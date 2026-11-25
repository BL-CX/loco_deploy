/* Copyright (c) 2026-2027 xjtuir zyp */
#pragma once

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <functional>
#include <memory>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_box_best_effort.hpp>

#include "legged_controller/fsm/types.hpp"

namespace legged_controller {
class ControllerDiagnostics {
    struct Snapshot {
        State state = State::Passive;
        UserInput input{};
        robot_model::Vec3 gyro = robot_model::Vec3::Zero();
        Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
        double inference_ms = -1.0;
        double depth_hz = 0.0;
        bool active = false;
    };
    using SnapshotBuffer = realtime_tools::RealtimeBoxBestEffort<Snapshot>;
    std::shared_ptr<SnapshotBuffer> snapshot_ = std::make_shared<SnapshotBuffer>();
    diagnostic_updater::Updater updater_;

    static void diagnose(const std::shared_ptr<SnapshotBuffer> &snapshot, diagnostic_updater::DiagnosticStatusWrapper &status) {
        const auto value = snapshot->get();  // Copy under the box's lock; format after releasing it.
        status.summary(value.active ? status.OK : status.WARN, value.active ? "Active" : "Inactive");
        if (!value.active) return;
        status.add("FSM", StateToString(value.state));
        status.addf("Input fwd/lat/yaw", "%+.2f / %+.2f / %+.2f",
                    value.input.ly, value.input.lx, value.input.rx);
        status.addf("Orientation xyzw", "%.3f / %.3f / %.3f / %.3f",
                    value.orientation.x(), value.orientation.y(), value.orientation.z(), value.orientation.w());
        status.addf("Gyro xyz (rad/s)", "%+.2f / %+.2f / %+.2f", value.gyro.x(), value.gyro.y(), value.gyro.z());
        status.addf("Inference (ms)", "%.2f", value.inference_ms);
        status.addf("Depth RX (Hz)", "%.2f", value.depth_hz);
    }

public:
    explicit ControllerDiagnostics(const rclcpp_lifecycle::LifecycleNode::SharedPtr &node) : updater_(node, 1.0) {
        updater_.setHardwareID("none");
        // Bind shared storage so an in-flight callback does not borrow this controller.
        updater_.add("Control loop", std::bind(&ControllerDiagnostics::diagnose, snapshot_, std::placeholders::_1));
    }

    void sample(State state, const ControlContext &context, double inference_ms, double depth_hz) {
        // Best effort: skip this sample if the non-RT reader is copying it.
        snapshot_->trySet(Snapshot{state, context.input, context.state.angular_velocity,
                                   context.state.orientation, inference_ms, depth_hz, true});
    }

    void deactivate() { snapshot_->set(Snapshot{}); }
};
}  // namespace legged_controller
