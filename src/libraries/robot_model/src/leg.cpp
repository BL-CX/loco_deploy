/*
 * Copyright (c) MEI23
 */

#include "robot_model/leg.hpp"

#include <cmath>
#include <stdexcept>
namespace robot_model {
// Symbolic expressions for single-leg kinematics and dynamics.
static inline void fk(double L1, double L2, double L3, const double in4[3],
                      double pt1[3]) {
    double t2;
    double t4;
    double t5;
    double t9;
    // Forward position from Symbolic Math Toolbox 9.0 expressions.
    t2 = cos(in4[0]);
    t4 = sin(in4[0]);
    t5 = in4[1] + in4[2];
    t9 = L2 * cos(in4[1]) + L3 * cos(t5);
    pt1[0] = -L2 * sin(in4[1]) - L3 * sin(t5);
    pt1[1] = L1 * t2 + t4 * t9;
    pt1[2] = L1 * t4 - t2 * t9;
}
static inline void dfk(double L1, double L2, double L3, const double in4[3],
                       double jaco[9]) {
    double t11;
    double t14;
    double t15;
    double t2;
    double t4;
    double t6;
    double t7;
    // Position Jacobian from Symbolic Math Toolbox 9.0 expressions.
    t2 = cos(in4[0]);
    t4 = sin(in4[0]);
    t6 = in4[1] + in4[2];
    t7 = L2 * cos(in4[1]);
    t11 = L3 * cos(t6);
    t6 = L3 * sin(t6);
    t14 = t7 + t11;
    t15 = L2 * sin(in4[1]) + t6;
    jaco[0] = 0.0;
    jaco[1] = -L1 * t4 + t2 * t14;
    jaco[2] = L1 * t2 + t4 * t14;
    jaco[3] = -t7 + -t11;
    jaco[4] = -t4 * t15;
    jaco[5] = t2 * t15;
    jaco[6] = -t11;
    jaco[7] = -t4 * t6;
    jaco[8] = t2 * t6;
}
static inline void tff(float L1, float L2, float L3, float G, float IC11,
                       float IC22, float IC32, float PC2Y, float PC2Z,
                       float PC3Z, const float in11[3], const float in12[3],
                       const float in13[3], const float in14[3], float tau[3]) {
    float b_t112_tmp;
    float b_t151_tmp;
    float b_t237_tmp;
    float c_t237_tmp;
    float d_t237_tmp;
    float e_t237_tmp;
    float f;
    float f1;
    float f2;
    float f_t237_tmp;
    float g_t237_tmp;
    float h_t237_tmp;
    float i_t237_tmp;
    float t10;
    float t100;
    float t105;
    float t111;
    float t112;
    float t112_tmp;
    float t113;
    float t115;
    float t117;
    float t117_tmp;
    float t12;
    float t13;
    float t14;
    float t145;
    float t145_tmp;
    float t148;
    float t148_tmp;
    float t15;
    float t151;
    float t151_tmp;
    float t151_tmp_tmp;
    float t153;
    float t153_tmp;
    float t154;
    float t154_tmp;
    float t155;
    float t155_tmp;
    float t16;
    float t17;
    float t18;
    float t19;
    float t2;
    float t20;
    float t202;
    float t208;
    float t214;
    float t215;
    float t216;
    float t217;
    float t22;
    float t224;
    float t237_tmp;
    float t24;
    float t241;
    float t241_tmp_tmp;
    float t25;
    float t26;
    float t28;
    float t29;
    float t3;
    float t30;
    float t31;
    float t33;
    float t34;
    float t36;
    float t37;
    float t38;
    float t39;
    float t4;
    float t41;
    float t42;
    float t49;
    float t49_tmp;
    float t5;
    float t52_tmp;
    float t55;
    float t56;
    float t6;
    float t7;
    float t72;
    float t73;
    float t74;
    float t76;
    float t83;
    float t85;
    float t86;
    float t9;
    float t90;
    float t91;
    float t92;
    float t95;
    float t95_tmp;
    float t97;
    float t97_tmp;
    float t98;
    float t99;
    // Feedforward torque from Symbolic Math Toolbox 9.0 expressions.
    t2 = cosf(in12[0]);
    t3 = cosf(in12[1]);
    t4 = cosf(in12[2]);
    t5 = sinf(in12[0]);
    t6 = sinf(in12[1]);
    t7 = sinf(in12[2]);
    t9 = in13[1] + in13[2];
    t10 = in12[1] + in12[2];
    t12 = L2 * L2;
    t13 = L3 * L3;
    t14 = in13[0] * in13[0];
    t15 = in13[1] * in13[1];
    t16 = in13[2] * in13[2];
    t17 = t2 * t2;
    t18 = t3 * t3;
    t19 = t5 * t5;
    t20 = t6 * t6;
    t22 = L2 * t3;
    t24 = in14[1] * t2;
    t25 = cosf(t10);
    t26 = in14[2] * t5;
    t28 = sinf(t10);
    t10 = in13[0] * in13[1];
    t29 = t10 * t6;
    t30 = L1 * t14;
    t31 = L2 * t15;
    t36 = t10 * t3;
    t33 = L1 * t24;
    t34 = L1 * t26;
    t37 = t25 * t25;
    t38 = powf(t25, 3.0F);
    t39 = t28 * t28;
    t41 = L3 * t25;
    t42 = L2 * t29;
    t49_tmp = in14[1] * t5;
    t49 = t49_tmp * t22;
    t52_tmp = t22 * t28;
    t55 = t17 * t22;
    t56 = t19 * t22;
    t10 = L1 * L1 * t14;
    t74 = t10 * t17;
    t76 = t10 * t19;
    t95_tmp = in13[0] * t3;
    t95 = t95_tmp * t7 + in13[0] * t4 * t6;
    t10 = L3 * in13[0];
    t97_tmp = t10 * in13[1];
    t97 = t97_tmp * t17 * t28 * 2.0F;
    t10 *= in13[2];
    t98 = t10 * t17 * t28 * 2.0F;
    t99 = t97_tmp * t19 * t28 * 2.0F;
    t100 = t10 * t19 * t28 * 2.0F;
    t10 = t12 * t14;
    t111 = t10 * t17 * t18;
    t112_tmp = t12 * t15;
    b_t112_tmp = t112_tmp * t17;
    t112 = b_t112_tmp * t18;
    t113 = t10 * t18 * t19;
    t115 = t112_tmp * t18 * t19;
    t72 = t17 * t41;
    t73 = t19 * t41;
    t83 = PC2Z * in13[1] + -(PC2Y * in13[0] * t6);
    t85 = t17 * t42 * 2.0F;
    t86 = t19 * t42 * 2.0F;
    t90 = 1.0F / (t17 + t19);
    t117_tmp = in13[0] * t6;
    t117 = t95_tmp * t4 + -(t117_tmp * t7);
    t10 = t13 * t15;
    t145_tmp = t10 * t17;
    t145 = t145_tmp * t39;
    t224 = t13 * t16;
    t148_tmp = t224 * t17;
    t148 = t148_tmp * t39;
    t151_tmp_tmp = in13[1] * in13[2];
    t151_tmp = t151_tmp_tmp * t13;
    b_t151_tmp = t151_tmp * t17;
    t151 = b_t151_tmp * t39 * 2.0F;
    t153_tmp = t10 * t19;
    t153 = t153_tmp * t39;
    t154_tmp = t224 * t19;
    t154 = t154_tmp * t39;
    t155_tmp = t151_tmp * t19;
    t155 = t155_tmp * t39 * 2.0F;
    t91 = L1 * t85;
    t92 = L1 * t86;
    t105 = 1.0F / (t22 + t41);
    t208 = ((((((((t24 + t26) + t17 * t30) + t19 * t30) + t85) + t86) + t97) +
             t98) +
            t99) +
           t100;
    t202 = 1.0F / (L2 * t6 * t25 + -t52_tmp);
    t10 = G * t2 + L1 * t90 * t105 * t208;
    t214 = t36 + t6 * t90 * t105 * t208;
    f = in14[2] * t2;
    f1 = -(f * t22);
    f2 = L2 * in14[0] * t6;
    t237_tmp = L3 * in14[0];
    b_t237_tmp = t16 * t41;
    c_t237_tmp = t151_tmp_tmp * t41;
    d_t237_tmp = L2 * L3;
    e_t237_tmp = d_t237_tmp * t6 * t16;
    d_t237_tmp = d_t237_tmp * in13[1] * in13[2] * t6;
    t24 = t13 * t14;
    f_t237_tmp = t14 * t41;
    g_t237_tmp = t15 * t41;
    h_t237_tmp = L3 * t6;
    i_t237_tmp = t24 * t19;
    t215 = t3 * t10;
    t216 = t6 * t10;
    t217 = t29 + -(t3 * t90 * t105 * t208);
    t26 = in14[0] * t28;
    t224 = L1 * in13[0];
    t241 = t224 * in13[1] * t28;
    t224 = t224 * in13[2] * t28;
    t10 = L3 * t16;
    t151_tmp = t10 * t37;
    t241_tmp_tmp = L3 * in13[1] * in13[2];
    t85 = t241_tmp_tmp * t37;
    t16 = L3 * t15;
    t86 = t16 * t39;
    t95_tmp = t10 * t39;
    t97_tmp = t241_tmp_tmp * t39;
    t39 = t3 * t6 * t12 * t15;
    t12 = L3 * t14 * t37;
    t10 = t16 * t37;
    t16 = t6 * t28 * t31;
    t15 = t24 * t17;
    t241 = t202 * (1.0F / (((t55 + t56) + t72) + t73)) * (((((((((((((((((((((((((((((((((((((((((((((((((((((t25 * t33 + t25 * t34) + t25 * t49) + L3 * in14[1] * t5 * t37) + t25 * f1) + -(L3 * in14[2] * t2 * t37)) + t25 * t74) + t25 * t76) + in14[0] * t17 * -t52_tmp) + in14[0] * t19 * -t52_tmp) + t25 * t91) + t25 * t92) + t15 * t38) + t145_tmp * t38) + t148_tmp * t38) + t151_tmp_tmp * t13 * t17 * t38 * 2.0F) + i_t237_tmp * t38) + t153_tmp * t38) + t154_tmp * t38) + t155_tmp * t38 * 2.0F) + -(t26 * t72)) + -(t26 * t73)) + t241 * t72 * 2.0F) + t224 * t72 * 2.0F) + t241 * t73 * 2.0F) + t224 * t73 * 2.0F) + t151_tmp * t55) + t85 * t55 * 2.0F) + t86 * t55) + t151_tmp * t56) + t95_tmp * t55) + t85 * t56 * 2.0F) + t97_tmp * t55 * 2.0F) + t86 * t56) + t95_tmp * t56) + t97_tmp * t56 * 2.0F) + t39 * t17 * t28) + t39 * t19 * t28) + t12 * t55 * 2.0F) + t10 * t55 * 2.0F) + t12 * t56 * 2.0F) + t10 * t56 * 2.0F) + t25 * t111) + t25 * t112) + t25 * t113) + t25 * t115) + t16 * t72) + t16 * t73) + t25 * t145) + t25 * t148) + t25 * t151) + t25 * t153) + t25 * t154) + t25 * t155);
    t224 = (t31 + L2 * t14 * t18) + t215;
    t15 = 1.0F / L3 * t90 * t202 * (((((((((((((((((((((((((((((((((((((((((((((((((((t33 + t34) + t49) + t49_tmp * t41) + f1) + t74) + t76) + -(f2 * t17)) + -(f2 * t19)) + -(f * t41)) + t91) + t92) + -(t237_tmp * t19 * t28)) + -(t237_tmp * t17 * t28)) + L1 * t97) + L1 * t98) + L1 * t99) + L1 * t100) + t111) + t112) + t113) + b_t112_tmp * t20) + t115) + t112_tmp * t19 * t20) + b_t237_tmp * t55) + c_t237_tmp * t55 * 2.0F) + b_t237_tmp * t56) + c_t237_tmp * t56 * 2.0F) + e_t237_tmp * t17 * t28) + d_t237_tmp * t17 * t28 * 2.0F) + e_t237_tmp * t19 * t28) + d_t237_tmp * t19 * t28 * 2.0F) + t15 * t37) + t145_tmp * t37) + t148_tmp * t37) + b_t151_tmp * t37 * 2.0F) + i_t237_tmp * t37) + t153_tmp * t37) + t145) + t154_tmp * t37) + t148) + t155_tmp * t37 * 2.0F) + t151) + t153) + t154) + t155) + f_t237_tmp * t55 * 2.0F) + g_t237_tmp * t55 * 2.0F) + f_t237_tmp * t56 * 2.0F) + g_t237_tmp * t56 * 2.0F) + h_t237_tmp * t17 * t28 * t31 * 2.0F) + h_t237_tmp * t19 * t28 * t31 * 2.0F) - t241;
    t16 = (in13[2] * t95 + t7 * t214) + t4 * t217;
    t12 = ((PC2Z * t14 * t18 + in13[1] * t83) + -t215) + PC2Y * t217;
    t39 = (((-(PC2Y * t36) + -(PC2Z * t3 * t6 * t14)) + t216) + PC2Y * t214) +
          PC2Z * t241;
    t10 = (t6 * t14 * t22 + t216) + -(L2 * t241);
    t241_tmp_tmp = G * t5 + t30;
    t24 = (((t241_tmp_tmp + t42) + -(PC3Z * t9 * t95)) + L2 * t217) +
          -(PC3Z * t16);
    t26 = ((PC3Z * (t9 * t9) + PC3Z * (t117 * t117)) + -(t4 * t224)) + t7 * t10;
    t224 = ((-(PC3Z * t95 * t117) + t7 * t224) + t4 * t10) + -PC3Z * t15;
    t151_tmp = in11[2] * t7;
    t85 = in11[2] * PC3Z;
    t86 = in11[2] * t4;
    t10 = (IC32 * t9 * t95 + IC32 * t16) + -(t85 * t24);
    t16 = in11[1] * PC2Y;
    t97_tmp = t151_tmp * t26 + t86 * t224;
    t95_tmp = in11[1] * PC2Z;
    tau[0] =
        ((-t3 *
              (((((IC22 * t29 + IC22 * t217) + t4 * t10) + L2 * in11[2] * t24) +
                t16 * t12) -
               t95_tmp * (((t241_tmp_tmp - PC2Z * t217) + PC2Y * t14 * t18) -
                          t117_tmp * t83)) +
          L1 * (t6 * (t97_tmp + in11[1] * t39) -
                t3 * ((in11[1] * t12 + t86 * t26) - t151_tmp * t224))) +
         t6 * (t7 * t10 + t16 * t39)) +
        IC11 * t90 * t105 * t208;
    t16 = (IC32 * t95 * t117 + IC32 * t15) + -(t85 * t224);
    tau[1] = (((t16 - IC22 * t241) + L2 * t97_tmp) - t95_tmp * t39) +
             IC22 * t3 * t6 * t14;
    tau[2] = t16;
}

// Single-leg model.
QuadrupedLeg::QuadrupedLeg(int legID, float abadLinkLength, float hipLinkLength,
                           float kneeLinkLength, Vec3 pHip2B, Vec3 mass,
                           float ix1, float iy2, float iy3, float pc1y,
                           float pc2z, float pc3z)
    : _abadLinkLength(abadLinkLength),
      _hipLinkLength(hipLinkLength),
      _kneeLinkLength(kneeLinkLength),
      _pHip2B(pHip2B),
      _ix1(ix1),
      _iy2(iy2),
      _iy3(iy3),
      _pc1y(pc1y),
      _pc2z(pc2z),
      _pc3z(pc3z) {
    if (legID == 0 || legID == 2)
        _sideSign = -1;
    else if (legID == 1 || legID == 3)
        _sideSign = 1;
    else {
        throw std::invalid_argument("leg ID must be in [0, 3]");
    }
    _mass[0] = mass(0);
    _mass[1] = mass(1);
    _mass[2] = mass(2);
    _pc1y *= _sideSign;
}

// Forward kinematics.
Vec3 QuadrupedLeg::calcPEe2H(Vec3 q) {
    Vec3 pEe2H;
    double l1 = _sideSign * _abadLinkLength;
    double l2 = _hipLinkLength;
    double l3 = _kneeLinkLength;

    fk(l1, l2, l3, q.data(), pEe2H.data());

    return pEe2H;
}

// Forward kinematics.
Vec3 QuadrupedLeg::calcPEe2B(Vec3 q) { return _pHip2B + calcPEe2H(q); }

// Foot velocity from joint velocities.
Vec3 QuadrupedLeg::calcVEe(Vec3 q, Vec3 qd) { return calcJaco(q) * qd; }

// Inverse kinematics.
Vec3 QuadrupedLeg::calcQ(Vec3 pEe, FrameType frame) {
    Vec3 pEe2H;
    if (frame == FrameType::HIP)
        pEe2H = pEe;
    else if (frame == FrameType::BODY)
        pEe2H = pEe - _pHip2B;
    else {
        throw std::invalid_argument("frame must be HIP or BODY");
    }

    // Reject unreachable targets rather than silently projecting them onto the
    // workspace.
    const double radius2 =
        pEe2H.squaredNorm() - _abadLinkLength * _abadLinkLength;
    const double lateral2 = pEe2H.y() * pEe2H.y() + pEe2H.z() * pEe2H.z();
    const double min_radius = std::abs(_hipLinkLength - _kneeLinkLength);
    const double max_radius = _hipLinkLength + _kneeLinkLength;
    if (!pEe2H.allFinite() || lateral2 < _abadLinkLength * _abadLinkLength ||
        radius2 < min_radius * min_radius ||
        radius2 > max_radius * max_radius) {
        throw std::domain_error("foot target outside analytical IK workspace");
    }
    float q1, q2, q3;
    Vec3 qResult;
    float px, py, pz;
    float b2y, b3z, b4z, a, b, c;

    px = pEe2H(0);
    py = pEe2H(1);
    pz = pEe2H(2);

    b2y = _abadLinkLength * _sideSign;
    b3z = -_hipLinkLength;
    b4z = -_kneeLinkLength;
    a = _abadLinkLength;
    c = sqrt(pow(px, 2) + pow(py, 2) + pow(pz, 2));  // Hip-to-foot distance.
    b = sqrt(pow(c, 2) - pow(a, 2));                 // Distance in the leg bending plane.

    q1 = q1_ik(py, pz, b2y);
    q3 = q3_ik(b3z, b4z, b);
    q2 = q2_ik(q1, q3, px, py, pz, b3z, b4z);

    qResult(0) = q1;
    qResult(1) = q2;
    qResult(2) = q3;

    return qResult;
}

// Joint velocities from foot velocity.
Vec3 QuadrupedLeg::calcQd(Vec3 q, Vec3 vEe) {
    const Mat3x3 jacobian = calcJaco(q);
    Eigen::FullPivLU<Mat3x3> solver(jacobian);
    solver.setThreshold(1e-6);
    if (!solver.isInvertible()) {
        throw std::domain_error("singular leg Jacobian");
    }
    return solver.solve(vEe);
}

// Joint velocities from foot velocity.
Vec3 QuadrupedLeg::calcQd(Vec3 pEe, Vec3 vEe, FrameType frame) {
    Vec3 q = calcQ(pEe, frame);
    const Mat3x3 jacobian = calcJaco(q);
    Eigen::FullPivLU<Mat3x3> solver(jacobian);
    solver.setThreshold(1e-6);
    if (!solver.isInvertible()) {
        throw std::domain_error("singular leg Jacobian");
    }
    return solver.solve(vEe);
}

// Joint torques from foot force.
Vec3 QuadrupedLeg::calcTau(Vec3 q, Vec3 force) {
    return calcJaco(q).transpose() * force;
}

// Foot position Jacobian.
Mat3x3 QuadrupedLeg::calcJaco(Vec3 q) {
    Mat3x3 jaco;
    double l1 = _abadLinkLength * _sideSign;
    double l2 = _hipLinkLength;
    double l3 = _kneeLinkLength;

    dfk(l1, l2, l3, q.data(), jaco.data());

    return jaco;
}

// Single-leg feedforward dynamics.
Vec3 QuadrupedLeg::calcTff(Vec3 q, Vec3 dq, Vec3 aref) {
    Vec3 ret;
    float qf[3], dqf[3], areff[3], resf[3];
    float l1 = _abadLinkLength * _sideSign;
    float l2 = _hipLinkLength;
    float l3 = _kneeLinkLength;

    for (int i = 0; i < 3; i++) {
        qf[i] = q[i];
        dqf[i] = dq[i];
        areff[i] = aref[i];
    }

    tff(l1, l2, l3, 9.8f, _ix1, _iy2, _iy3, _pc1y, _pc2z, _pc3z, _mass, qf, dqf,
        areff, resf);

    for (int i = 0; i < 3; i++) ret[i] = resf[i];
    return ret;
}

float QuadrupedLeg::q1_ik(float py, float pz, float l1) {
    float q1;
    float L = sqrt(pow(py, 2) + pow(pz, 2) - pow(l1, 2));
    q1 = atan2(pz * l1 + py * L, py * l1 - pz * L);
    return q1;
}

float QuadrupedLeg::q3_ik(float b3z, float b4z, float b) {
    float q3, temp;
    temp = (pow(b3z, 2) + pow(b4z, 2) - pow(b, 2)) / (2 * fabs(b3z * b4z));
    if (temp > 1) temp = 1;
    if (temp < -1) temp = -1;
    q3 = acos(temp);
    q3 = -(M_PI - q3);  // Convert the interior knee angle to the joint convention.
    return q3;
}

float QuadrupedLeg::q2_ik(float q1, float q3, float px, float py, float pz,
                          float b3z, float b4z) {
    float q2, a1, a2, m1, m2;

    a1 = py * sin(q1) - pz * cos(q1);
    a2 = px;
    m1 = b4z * sin(q3);
    m2 = b3z + b4z * cos(q3);
    q2 = atan2(m1 * a1 + m2 * a2, m1 * a2 - m2 * a1);
    return q2;
}

}  // namespace robot_model
