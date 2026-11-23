/*
 * Copyright (c) 2026-2027 xjtuir zyp
 */

#include "policy_runtime/policy_runtime.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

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
    model_state_.assign(params_.depth.state_size, 0.0f);

    if (!params_.depth.encoder_path.empty()) {
        depth_encoder_ = InferenceRuntime::ModelFactory::load_model(params_.depth.encoder_path);
    }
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

    if (!params_.depth.shape.empty()) {
        const auto& features = ComputeDepthFeatures(input);
        if (features.empty()) return {};
        model_input.insert(model_input.end(), features.begin(), features.end());
    }

    // Packed actor input: observations followed by the previous model state.
    model_input.insert(model_input.end(), model_state_.begin(), model_state_.end());
    auto model_output = model_->forward({model_input});

    // Packed actor output: joint actions followed by the next model state.
    std::copy_n(model_output.begin() + num_of_dofs_, model_state_.size(), model_state_.begin());

    return {model_output.begin(), model_output.begin() + num_of_dofs_};
}

const std::vector<float>& PolicyRuntime::ComputeObservation(
    const PolicyInput& input) {
    const auto quat = Eigen::Map<const Eigen::Quaternionf>(input.base_quat.data()).normalized();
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
            const double limit = params_.clip_obs[params_.clip_obs.size() == 1 ? 0 : obs_.size()];
            obs_.push_back(std::clamp(value, -limit, limit));
        }
    }
    return obs_;
}

const std::vector<float>& PolicyRuntime::ComputeDepthFeatures(const PolicyInput& input) {
    const auto& config = params_.depth;
    if ((input.step_count - 1) % config.encoder_decimation != 0 && !depth_features_.empty()) {
        return depth_features_;
    }

    depth_features_.clear();
    std::vector<float> images;
    cv::Mat depth;
    for (const auto age : config.history) {
        if (!input.depth[age]) return depth_features_;
        const auto& frame = *input.depth[age];

        // Decode to metres; cv_bridge handles row padding and byte order.
        if (frame.encoding != "16UC1" && frame.encoding != "32FC1") return depth_features_;
        const auto image = cv_bridge::toCvCopy(frame);
        // Preserve the declared pixel type after Humble's byte-order conversion.
        const cv::Mat pixels(frame.height, frame.width, cv_bridge::getCvType(frame.encoding),
                             image->image.data, image->image.step);
        pixels.convertTo(depth, CV_32FC1, frame.encoding == "16UC1" ? 0.001 : 1.0);
        depth.forEach<float>([&](float& value, const int*) {
            if (!std::isfinite(value) || value <= 0.0f) value = config.range[1];
        });

        // Resize to configured height/width, then crop the border.
        cv::resize(depth, depth, cv::Size(config.shape[1], config.shape[0]), 0, 0, cv::INTER_NEAREST);
        const int crop = config.crop;
        depth = depth(cv::Rect(crop, crop, depth.cols - 2 * crop, depth.rows - 2 * crop)).clone();

        // Training filter: 3x3 Gaussian, sigma=1, reflection at the cropped edges.
        cv::GaussianBlur(depth, depth, cv::Size(3, 3), 1.0, 1.0, cv::BORDER_REFLECT_101);

        // Clip, normalize to [0, 1], and flatten in row-major order.
        cv::max(depth, config.range[0], depth);
        cv::min(depth, config.range[1], depth);
        depth = (depth - config.range[0]) / (config.range[1] - config.range[0]);
        images.insert(images.end(), depth.begin<float>(), depth.end<float>());
    }
    if (std::getenv("SHOW_DEPTH")) {
        cv::Mat preview;
        cv::resize(depth, preview, cv::Size(), 8, 8, cv::INTER_NEAREST);
        cv::imshow("Policy depth", preview);
        cv::waitKey(1);
    }
    depth_features_ = depth_encoder_->forward({images});
    return depth_features_;
}

}  // namespace policy_runtime
