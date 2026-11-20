/*
 * Copyright (c) MEI23
 */

#pragma once
#include <array>
#include <legged_parameters/legged_parameters.hpp>
#include <memory>

#include "robot_model/leg.hpp"
namespace robot_model {
// Quadruped kinematics and dynamics configured from robot_model parameters.
class QuadrupedRobot {
public:
    explicit QuadrupedRobot(const legged_parameters::Params &params);
    Vec3 getX(const Mat3x4 &qLegs) const;
    Mat3x4 getVecXP(const Mat3x4 &qLegs) const;
    // Inverse kinematics for foot positions in the selected frame.
    Vec12 getQ(const Mat3x4 &feetPosition, FrameType frame) const;
    Vec12 getQd(const Mat3x4 &feetPosition, const Mat3x4 &feetVelocity,
                FrameType frame) const;
    Vec12 getTau(const Vec12 &q, const Mat3x4 &feetForce) const;

    // Forward kinematics; each input column contains one leg's joint angles.
    Vec3 getFootPosition(const Mat3x4 &qLegs, int id, FrameType frame) const;
    // Foot velocity relative to the body, expressed in body axes.
    Vec3 getFootVelocity(const Mat3x4 &qLegs, const Mat3x4 &qdLegs,
                         int id) const;
    Mat3x4 getFeet2BPositions(const Mat3x4 &qLegs, FrameType frame) const;
    Mat3x3 getJaco(const Mat3x4 &qLegs, int legID) const;
    // Single-leg feedforward torque with gravity set to 9.8 m/s^2.
    Vec3 getTff(const Mat3x4 &qLegs, const Mat3x4 &qdLegs, int legID,
                const Vec3 &aref) const;

private:
    // Owned legs in FR, FL, RR, RL order.
    std::array<std::unique_ptr<QuadrupedLeg>, 4> _Legs;
    QuadrupedLeg &leg(int id) const;
};
}  // namespace robot_model
