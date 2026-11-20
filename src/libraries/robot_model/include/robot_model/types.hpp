/*
 * Copyright (c) MEI23
 */

#pragma once

#include <Eigen/Dense>

namespace robot_model {
using Vec3 = Eigen::Vector3d;
using Vec12 = Eigen::Matrix<double, 12, 1>;
using Mat3x3 = Eigen::Matrix3d;
using Mat3x4 = Eigen::Matrix<double, 3, 4>;
// All joint vectors and matrix columns use FR, FL, RR, RL order.
enum class FrameType { BODY,
                       HIP };
inline Mat3x4 vec12ToVec34(const Vec12& vec12) {
    return Eigen::Map<const Mat3x4>(vec12.data());
}
inline Vec12 vec34ToVec12(const Mat3x4& vec34) {
    return Eigen::Map<const Vec12>(vec34.data());
}
}  // namespace robot_model
