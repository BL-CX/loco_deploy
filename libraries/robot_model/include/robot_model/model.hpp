#pragma once
#include <array>
#include <legged_parameters/legged_parameters.hpp>
#include <memory>

#include "robot_model/leg.hpp"
namespace robot_model {
using Parameters = legged_parameters::Params;

// Kinematics and dynamics use the robot_model section of the shared parameter
// snapshot.
class QuadrupedRobot {
public:
    explicit QuadrupedRobot(const Parameters &params);
    Vec3 getX(const Mat3x4 &qLegs) const;
    Mat3x4 getVecXP(const Mat3x4 &qLegs) const;
    // Inverse Kinematics — input: 3x4 foot positions in body/hip frame
    Vec12 getQ(const Mat3x4 &feetPosition, FrameType frame) const;
    Vec12 getQd(const Mat3x4 &feetPosition, const Mat3x4 &feetVelocity,
                FrameType frame) const;
    Vec12 getTau(const Vec12 &q, const Mat3x4 &feetForce) const;

    // Forward Kinematics — input: 3x4 joint angles (each column = one leg)
    Vec3 getFootPosition(const Mat3x4 &qLegs, int id, FrameType frame) const;
    // Velocity is relative to body/hip, expressed in body axes; excludes base
    // motion.
    Vec3 getFootVelocity(const Mat3x4 &qLegs, const Mat3x4 &qdLegs,
                         int id) const;
    Mat3x4 getFeet2BPositions(const Mat3x4 &qLegs, FrameType frame) const;
    Mat3x3 getJaco(const Mat3x4 &qLegs, int legID) const;
    // Original single-leg feedforward, gravity=9.8, not whole-body inverse
    // dynamics.
    Vec3 getTff(const Mat3x4 &qLegs, const Mat3x4 &qdLegs, int legID,
                const Vec3 &aref) const;

private:
    // Keep the original member name; RAII replaces manual new/delete.
    std::array<std::unique_ptr<QuadrupedLeg>, 4> _Legs;
    QuadrupedLeg &leg(int id) const;
};
}  // namespace robot_model
