/**********************************************************************
  Copyright (c) MEI23
***********************************************************************/
#pragma once
#include "robot_model/types.hpp"
namespace robot_model {
// Ported from rl_sar; original single-leg formulas and float precision
// retained.
class QuadrupedLeg {
public:
    QuadrupedLeg(int legID, float abadLinkLength, float hipLinkLength,
                 float kneeLinkLength, Vec3 pHip2B, Vec3 mass, float ix1,
                 float iy2, float iy3, float pc1y, float pc2z, float pc3z);
    ~QuadrupedLeg() {}
    Vec3 calcPEe2H(Vec3 q);
    Vec3 calcPEe2B(Vec3 q);
    Vec3 calcVEe(Vec3 q, Vec3 qd);
    Vec3 calcQ(Vec3 pEe, FrameType frame);
    Vec3 calcQd(Vec3 q, Vec3 vEe);
    Vec3 calcQd(Vec3 pEe, Vec3 vEe, FrameType frame);
    Vec3 calcTau(Vec3 q, Vec3 force);
    Vec3 calcTff(Vec3 q, Vec3 dq, Vec3 aref);
    Mat3x3 calcJaco(Vec3 q);
    Vec3 getHip2B() { return _pHip2B; }

protected:
    float q1_ik(float py, float pz, float b2y);
    float q3_ik(float b3z, float b4z, float b);
    float q2_ik(float q1, float q3, float px, float py, float pz, float b3z,
                float b4z);
    float _sideSign, _mass[3], _pc1y, _pc2z, _pc3z;
    const float _abadLinkLength, _hipLinkLength, _kneeLinkLength;
    const float _ix1, _iy2, _iy3;
    const Vec3 _pHip2B;
};

}  // namespace robot_model
