// Ported from rl_sar quadruped_robot.cpp and RobotModel::InitFromParams.
#include "robot_model/model.hpp"

#include <stdexcept>
namespace robot_model {
QuadrupedRobot::QuadrupedRobot(const legged_parameters::Params &params) {
    const auto &config = params.robot_model;
    if (config.hip_positions.size() != 12 || config.link_lengths.size() != 3 ||
        config.link_masses.size() != 3 || config.leg_inertia.size() != 6) {
        throw std::invalid_argument("Invalid robot model parameter dimensions");
    }
    for (const auto *values : {&config.hip_positions, &config.link_lengths,
                               &config.link_masses, &config.leg_inertia}) {
        for (double value : *values) {
            if (!std::isfinite(value))
                throw std::invalid_argument("Non-finite robot model parameter");
        }
    }
    for (double length : config.link_lengths) {
        if (length <= 0)
            throw std::invalid_argument("Link lengths must be positive");
    }
    const Eigen::Map<const Mat3x4> hip(config.hip_positions.data());
    const Eigen::Map<const Vec3> links(config.link_lengths.data());
    const Eigen::Map<const Vec3> mass(config.link_masses.data());
    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> inert(
        config.leg_inertia.data());

    // 创建腿
    for (int i = 0; i < 4; ++i) {
        Vec3 hip_pos = hip.col(i);
        _Legs[i] = std::make_unique<QuadrupedLeg>(
            i, links[0], links[1], links[2], hip_pos, mass, inert[0], inert[1],
            inert[2], inert[3], inert[4], inert[5]);
    }
}
QuadrupedLeg &QuadrupedRobot::leg(int id) const {
    if (id < 0 || id >= 4) {
        throw std::out_of_range("leg ID must be in [0, 3]");
    }
    return *_Legs[id];
}
Vec3 QuadrupedRobot::getX(const Mat3x4 &qLegs) const {
    return getFootPosition(qLegs, 0, FrameType::BODY);
}

Mat3x4 QuadrupedRobot::getVecXP(const Mat3x4 &qLegs) const {
    Vec3 x = getX(qLegs);
    Mat3x4 vecXP;

    for (int i(0); i < 4; ++i) {
        vecXP.col(i) = leg(i).calcPEe2B(qLegs.col(i)) - x;
    }
    return vecXP;
}

Vec12 QuadrupedRobot::getQ(const Mat3x4 &vecP, FrameType frame) const {
    Vec12 q;
    for (int i = 0; i < 4; ++i)
        q.segment(3 * i, 3) = leg(i).calcQ(vecP.col(i), frame);
    return q;
}

Vec12 QuadrupedRobot::getQd(const Mat3x4 &pos, const Mat3x4 &vel,
                            FrameType frame) const {
    Vec12 qd;
    for (int i = 0; i < 4; ++i)
        qd.segment(3 * i, 3) = leg(i).calcQd(pos.col(i), vel.col(i), frame);
    return qd;
}

Vec12 QuadrupedRobot::getTau(const Vec12 &q, const Mat3x4 &feetForce) const {
    Vec12 tau;
    for (int i = 0; i < 4; ++i)
        tau.segment(3 * i, 3) =
            leg(i).calcTau(q.segment(3 * i, 3), feetForce.col(i));
    return tau;
}

Vec3 QuadrupedRobot::getFootPosition(const Mat3x4 &qLegs, int id,
                                     FrameType frame) const {
    if (id < 0 || id >= 4) throw std::out_of_range("leg ID must be in [0, 3]");
    if (frame == FrameType::BODY)
        return leg(id).calcPEe2B(qLegs.col(id));
    else if (frame == FrameType::HIP)
        return leg(id).calcPEe2H(qLegs.col(id));
    else {
        throw std::invalid_argument("frame must be HIP or BODY");
    }
}

Vec3 QuadrupedRobot::getFootVelocity(const Mat3x4 &qLegs, const Mat3x4 &qdLegs,
                                     int id) const {
    if (id < 0 || id >= 4) throw std::out_of_range("leg ID must be in [0, 3]");
    return leg(id).calcVEe(qLegs.col(id), qdLegs.col(id));
}

Mat3x4 QuadrupedRobot::getFeet2BPositions(const Mat3x4 &qLegs,
                                          FrameType frame) const {
    Mat3x4 feetPos;
    for (int i = 0; i < 4; ++i)
        feetPos.col(i) = getFootPosition(qLegs, i, frame);
    return feetPos;
}

Mat3x3 QuadrupedRobot::getJaco(const Mat3x4 &qLegs, int legID) const {
    return leg(legID).calcJaco(qLegs.col(legID));
}

Vec3 QuadrupedRobot::getTff(const Mat3x4 &qLegs, const Mat3x4 &qdLegs,
                            int legID, const Vec3 &aref) const {
    return leg(legID).calcTff(qLegs.col(legID), qdLegs.col(legID), aref);
}

}  // namespace robot_model
