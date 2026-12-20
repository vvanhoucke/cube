#include "robot/robot_model.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

namespace {

inline Mat3 axisAngleToMat3(const Vec3& axis, double angle) {
    return quatToMat3(axisAngleToQuat(axis, angle));
}

inline Quat quatFromYDir(const Vec3& dir) {
    const Vec3 d = dir.normalized(Vec3{0.0, 1.0, 0.0});
    const double c = std::clamp(d.y, -1.0, 1.0);
    if (c > 1.0 - 1e-12) return Quat::identity();
    if (c < -1.0 + 1e-12) return axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, kPi);
    const Vec3 ax = cross(Vec3{0.0, 1.0, 0.0}, d).normalized();
    return axisAngleToQuat(ax, std::acos(c));
}

// Solve 6x6 SPD linear system A * x = b via Gaussian elimination with partial pivoting
bool solve6x6(double A[6][6], const double b[6], double x[6]) {
    double M[6][7];
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) M[i][j] = A[i][j];
        M[i][6] = b[i];
    }
    for (int col = 0; col < 6; ++col) {
        int piv = col;
        double maxVal = std::abs(M[col][col]);
        for (int r = col + 1; r < 6; ++r) {
            const double v = std::abs(M[r][col]);
            if (v > maxVal) {
                maxVal = v;
                piv = r;
            }
        }
        if (maxVal < 1e-14) return false;
        if (piv != col) {
            for (int c = col; c < 7; ++c) std::swap(M[col][c], M[piv][c]);
        }
        const double invPiv = 1.0 / M[col][col];
        for (int r = col + 1; r < 6; ++r) {
            const double factor = M[r][col] * invPiv;
            if (factor == 0.0) continue;
            for (int c = col; c < 7; ++c) {
                M[r][c] -= factor * M[col][c];
            }
        }
    }
    for (int i = 5; i >= 0; --i) {
        double sum = M[i][6];
        for (int j = i + 1; j < 6; ++j) sum -= M[i][j] * x[j];
        x[i] = sum / M[i][i];
    }
    return true;
}

// Fixed rotation from wrist frame to hand frame at nominal elbow=90 deg
constexpr Mat3 kWristToHandRot(
    1.0,  0.0,  0.0,
    0.0,  0.0, -1.0,
    0.0,  1.0,  0.0
);

} // namespace

Vec3 RobotModel::shoulderPos(int side) {
    return (side == 0) ? Vec3{+0.23, 1.32, 0.02} : Vec3{-0.23, 1.32, 0.02};
}

const std::array<double, RobotModel::kDofsPerSide>& RobotModel::jointMin() {
    static const std::array<double, kDofsPerSide> kMin = {
        // Arm (7): shoulder_pitch, shoulder_roll, shoulder_yaw, elbow_pitch, forearm_roll, wrist_pitch, wrist_yaw
        -1.5, -1.6, -1.8, 0.05, -2.6, -1.6, -2.2,
        // Thumb (3): cmc_abd, cmc_flex, ip_flex
        -0.6, -0.3, 0.0,
        // Index (3): mcp_abd, mcp_flex, pip_flex
        -0.85, -0.2, 0.0,
        // Middle (3): mcp_abd, mcp_flex, pip_flex
        -0.3, -0.75, 0.0,
        // Ring (2): mcp_flex, pip_flex
        -0.75, 0.0
    };
    return kMin;
}

const std::array<double, RobotModel::kDofsPerSide>& RobotModel::jointMax() {
    static const std::array<double, kDofsPerSide> kMax = {
        // Arm (7)
        2.4, 1.6, 1.8, 2.75, 2.6, 1.6, 2.2,
        // Thumb (3)
        0.9, 1.4, 1.5,
        // Index (3)
        0.85, 1.85, 2.05,
        // Middle (3)
        0.3, 1.6, 2.00,
        // Ring (2)
        1.6, 2.00
    };
    return kMax;
}

const std::array<double, RobotModel::kDofsPerSide>& RobotModel::jointInertia() {
    static const std::array<double, kDofsPerSide> kI = {
        // Arm (SPEC.md §3.3)
        0.15, 0.15, 0.10, 0.06, 0.02, 0.015, 0.015,
        // Thumb (prox, prox, dist)
        1.2e-4, 1.2e-4, 5.0e-5,
        // Index (prox, prox, dist)
        1.2e-4, 1.2e-4, 5.0e-5,
        // Middle (prox, prox, dist)
        1.2e-4, 1.2e-4, 5.0e-5,
        // Ring (prox, dist)
        1.2e-4, 5.0e-5
    };
    return kI;
}

const std::array<double, RobotModel::kDofsPerSide>& RobotModel::jointVelMax() {
    static const std::array<double, kDofsPerSide> kV = {
        kArmVelMax, kArmVelMax, kArmVelMax, kArmVelMax, kArmVelMax, kArmVelMax, kArmVelMax,
        kFingerVelMax, kFingerVelMax, kFingerVelMax,
        kFingerVelMax, kFingerVelMax, kFingerVelMax,
        kFingerVelMax, kFingerVelMax, kFingerVelMax,
        kFingerVelMax, kFingerVelMax
    };
    return kV;
}

const std::array<double, RobotModel::kDofsPerSide>& RobotModel::jointTorqueMax() {
    static const std::array<double, kDofsPerSide> kT = {
        // Arm (SPEC.md §3.3)
        45.0, 45.0, 35.0, 30.0, 15.0, 12.0, 12.0,
        // Fingers (11)
        kFingerTorqueMax, kFingerTorqueMax, kFingerTorqueMax,
        kFingerTorqueMax, kFingerTorqueMax, kFingerTorqueMax,
        kFingerTorqueMax, kFingerTorqueMax, kFingerTorqueMax,
        kFingerTorqueMax, kFingerTorqueMax
    };
    return kT;
}

const char* RobotModel::fingerName(int fingerIdx) {
    static constexpr const char* kNames[4] = {"thumb", "index", "middle", "ring"};
    if (fingerIdx < 0 || fingerIdx >= 4) return "unknown";
    return kNames[fingerIdx];
}

std::array<double, RobotModel::kHandDofs> RobotModel::openHandAngles() {
    return {
        // Thumb: abducted outward, slightly extended
        -0.55, -0.15, 0.05,
        // Index: open slightly outward & flat
        -0.25, -0.15, 0.05,
        // Middle: droop well below palm plane for catch clearance
        0.0, -0.68, 0.05,
        // Ring: droop well below palm plane for catch clearance
        -0.68, 0.05
    };
}

std::array<double, RobotModel::kHandDofs> RobotModel::gripBaseAngles(double pinchScale) {
    const double s = std::clamp(pinchScale, 0.0, 1.3);
    return {
        // Thumb: clamps side face of base 2 layers (y <= +0.005) without lifting
        0.62 * s, -0.10 * s, 0.55 * s,
        // Index: parked ready clear above/outside top layer unless actively turning
        -0.35, 0.15, 0.10,
        // Middle: curled onto +Z face of base 2 layers (y <= +0.005, clears 45-deg top corner)
        0.0, 0.78 * s, 1.90,
        // Ring: curled onto +Z face of base 2 layers (y <= +0.005, clears 45-deg top corner)
        0.78 * s, 1.90
    };
}

RobotModel::RobotModel() {
    reset();
}

void RobotModel::reset() {
    reset(Vec3{+0.20, 0.90, 0.30}, Quat::identity(),
          Vec3{-0.20, 1.12, 0.30}, Quat::identity());
}

void RobotModel::reset(const Vec3& leftHandPos, const Quat& leftHandQuat,
                       const Vec3& rightHandPos, const Quat& rightHandQuat) {
    const std::array<Vec3, 2> targetPos = {leftHandPos, rightHandPos};
    const std::array<Quat, 2> targetQuat = {leftHandQuat.normalized(), rightHandQuat.normalized()};
    const auto openF = openHandAngles();

    for (int side = 0; side < kNumSides; ++side) {
        ArmHandState& st = sides_[side];
        std::array<double, kArmDofs> qArm = {0.2, 0.0, 0.0, 1.4, 0.0, 0.0, 0.0};
        solvePalmIK(side, targetPos[side], quatToMat3(targetQuat[side]), qArm, &qArm, 40);

        for (int j = 0; j < kArmDofs; ++j) st.q[j] = qArm[j];
        for (int j = 0; j < kHandDofs; ++j) st.q[kArmDofs + j] = openF[j];
        st.qDes = st.q;
        st.qDot.fill(0.0);
        st.qDotDes.fill(0.0);
        st.lastTorque.fill(0.0);
    }
    forwardKinematics();
}

SideKinematics RobotModel::computeSideFK(int side, const std::array<double, kDofsPerSide>& q) {
    SideKinematics fk{};
    const double s = (side == 0) ? 1.0 : -1.0;

    Vec3 p = shoulderPos(side);
    Mat3 R = Mat3::identity();

    // 0: shoulder_pitch around local -X
    fk.jointPos[0] = p;
    fk.jointAxis[0] = R * Vec3{-1.0, 0.0, 0.0};
    R = R * axisAngleToMat3(Vec3{-1.0, 0.0, 0.0}, q[0]);

    // 1: shoulder_roll around local (0, 0, s)
    fk.jointPos[1] = p;
    fk.jointAxis[1] = R * Vec3{0.0, 0.0, s};
    R = R * axisAngleToMat3(Vec3{0.0, 0.0, s}, q[1]);

    // 2: shoulder_yaw around local (0, -1, 0)
    fk.jointPos[2] = p;
    fk.jointAxis[2] = R * Vec3{0.0, -1.0, 0.0};
    R = R * axisAngleToMat3(Vec3{0.0, -1.0, 0.0}, q[2]);

    const Vec3 pElbow = p + R * Vec3{0.0, -kUpperArmLen, 0.0};
    {
        const Vec3 dir = (pElbow - p).normalized();
        fk.armLinks[0] = {0.5 * (p + pElbow), quatFromYDir(dir), kUpperArmLen, 0.028};
    }

    // 3: elbow_pitch around local (-1, 0, 0)
    fk.jointPos[3] = pElbow;
    fk.jointAxis[3] = R * Vec3{-1.0, 0.0, 0.0};
    R = R * axisAngleToMat3(Vec3{-1.0, 0.0, 0.0}, q[3]);

    // 4: forearm_roll around local (0, -1, 0)
    fk.jointPos[4] = pElbow;
    fk.jointAxis[4] = R * Vec3{0.0, -1.0, 0.0};
    R = R * axisAngleToMat3(Vec3{0.0, -1.0, 0.0}, q[4]);

    const Vec3 pWrist = pElbow + R * Vec3{0.0, -kForearmLen, 0.0};
    {
        const Vec3 dir = (pWrist - pElbow).normalized();
        fk.armLinks[1] = {0.5 * (pElbow + pWrist), quatFromYDir(dir), kForearmLen, 0.024};
    }

    // 5: wrist_pitch around local (-1, 0, 0)
    fk.jointPos[5] = pWrist;
    fk.jointAxis[5] = R * Vec3{-1.0, 0.0, 0.0};
    R = R * axisAngleToMat3(Vec3{-1.0, 0.0, 0.0}, q[5]);

    // 6: wrist_yaw around local (0, 0, +1) (becomes +Y_hand!)
    fk.jointPos[6] = pWrist;
    fk.jointAxis[6] = R * Vec3{0.0, 0.0, 1.0};
    R = R * axisAngleToMat3(Vec3{0.0, 0.0, 1.0}, q[6]);

    // Hand-local frame
    const Mat3 RHand = R * kWristToHandRot;
    const Vec3 pHand = pWrist + RHand * Vec3{0.0, 0.0, kPalmLen};
    fk.handPos = pHand;
    fk.handRot = RHand;
    fk.handQuat = mat3ToQuat(RHand);

    // Palm link visual & OBB collider
    const Vec3 palmWorldCenter = pHand + RHand * kPalmLocalCenter;
    fk.palmOBB = OBB{palmWorldCenter, RHand, kPalmHalfExtents};
    fk.armLinks[2] = {palmWorldCenter, fk.handQuat, 0.064, 0.018};

    // --- 4 Fingers (11 DOFs) ---
    auto addFingerCapsule = [&](int fingerIdx, int linkIdx, const Vec3& segA, const Vec3& segB, double len) {
        const int id = fingerIdx * 2 + linkIdx;
        FingerCapsule cap{};
        cap.segA = segA;
        cap.segB = segB;
        cap.center = 0.5 * (segA + segB);
        cap.quat = quatFromYDir(segB - segA);
        cap.len = len;
        cap.radius = kFingerRadius;
        cap.fingerIdx = fingerIdx;
        cap.linkIdx = linkIdx;
        cap.bodyId = id;
        fk.fingerCapsules[id] = cap;
    };

    // 1) Thumb (DOFs 7, 8, 9): L1=0.036, L2=0.030, mount=(s*0.036, -0.020, -0.010)
    {
        constexpr double L1 = 0.036;
        constexpr double L2 = 0.030;
        const Vec3 p0Local{s * 0.036, -0.020, -0.010};
        const Vec3 p0 = pHand + RHand * p0Local;

        const Vec3 aAbdLocal{0.0, -s, 0.0};
        const Vec3 aFlexLocal = Vec3{0.0, -s * 0.25, s * 0.96824583655}.normalized();
        const Vec3 aIpLocal = Vec3{0.0, -s, 0.0};
        const Vec3 d0Local = Vec3{s * 0.55, 0.25, 0.80}.normalized();

        // Joint 7: cmc_abd
        fk.jointPos[7] = p0;
        fk.jointAxis[7] = RHand * aAbdLocal;
        const Mat3 RAbd = axisAngleToMat3(aAbdLocal, q[7]);

        // Joint 8: cmc_flex
        fk.jointPos[8] = p0;
        fk.jointAxis[8] = RHand * (RAbd * aFlexLocal);
        const Mat3 RFlex1 = RAbd * axisAngleToMat3(aFlexLocal, q[8]);

        const Vec3 d1Local = RFlex1 * d0Local;
        const Vec3 p1 = p0 + RHand * (L1 * d1Local);
        const Vec3 seg1A = p0 + RHand * (0.005 * d1Local);
        addFingerCapsule(0, 0, seg1A, p1, L1);

        // Joint 9: ip_flex (horizontal wrap around Y so tip presses base 2 layers cleanly)
        fk.jointPos[9] = p1;
        fk.jointAxis[9] = RHand * (RFlex1 * aIpLocal);
        const Mat3 RFlex2 = RFlex1 * axisAngleToMat3(aIpLocal, q[9]);

        const Vec3 d2Local = RFlex2 * d0Local;
        const Vec3 p2 = p1 + RHand * (L2 * d2Local);
        addFingerCapsule(0, 1, p1, p2, L2);
        fk.fingerTips[0] = p2;
    }

    // Helper for Index (finger 1), Middle (finger 2), Ring (finger 3)
    auto buildThreeOrTwoDofFinger = [&](int fingerIdx, int baseJ, bool hasAbd,
                                        const Vec3& mountLocal, double medialCant,
                                        double L1, double L2) {
        const Vec3 p0 = pHand + RHand * mountLocal;
        // Axis (0, 0, s): +angle swings +Y medially toward -s * X
        const Vec3 aAbdLocal{0.0, 0.0, s};
        Mat3 Rf = axisAngleToMat3(aAbdLocal, medialCant);

        if (hasAbd) {
            fk.jointPos[baseJ] = p0;
            fk.jointAxis[baseJ] = RHand * (Rf * aAbdLocal);
            Rf = Rf * axisAngleToMat3(aAbdLocal, q[baseJ]);
        }

        const int jFlex = hasAbd ? (baseJ + 1) : baseJ;
        const int jPip  = jFlex + 1;

        // mcp_flex around local -X (flex = 0 -> +Z horizontal, positive -> curls +Y then -Z)
        const Vec3 aFlexLocal{-1.0, 0.0, 0.0};
        fk.jointPos[jFlex] = p0;
        fk.jointAxis[jFlex] = RHand * (Rf * aFlexLocal);
        const Mat3 R1 = Rf * axisAngleToMat3(aFlexLocal, q[jFlex]);

        const Vec3 d1Local = R1 * Vec3{0.0, 0.0, 1.0};
        const Vec3 p1 = p0 + RHand * (L1 * d1Local);
        const double proxOffset = (fingerIdx == 1) ? 0.011 : 0.0040;
        const Vec3 seg1A = p0 + RHand * (proxOffset * d1Local);
        addFingerCapsule(fingerIdx, 0, seg1A, p1, L1);

        fk.jointPos[jPip] = p1;
        fk.jointAxis[jPip] = RHand * (Rf * aFlexLocal);
        const Mat3 R2 = R1 * axisAngleToMat3(aFlexLocal, q[jPip]);

        const Vec3 d2Local = R2 * Vec3{0.0, 0.0, 1.0};
        const Vec3 p2 = p1 + RHand * (L2 * d2Local);
        addFingerCapsule(fingerIdx, 1, p1, p2, L2);
        fk.fingerTips[fingerIdx] = p2;
    };

    // 2) Index (DOFs 10, 11, 12): L1=0.047, L2=0.036, mount=(s*0.022, -0.018, +0.034)
    buildThreeOrTwoDofFinger(1, 10, true, Vec3{s * 0.022, -0.018, +0.034}, 0.35, 0.047, 0.036);

    // 3) Middle (DOFs 13, 14, 15): L1=0.020, L2=0.024, mount=(0.0, -0.025, +0.041)
    buildThreeOrTwoDofFinger(2, 13, true, Vec3{0.0, -0.025, +0.041}, 0.0, 0.020, 0.024);

    // 4) Ring (DOFs 16, 17): L1=0.020, L2=0.022, mount=(-s*0.022, -0.025, +0.041)
    buildThreeOrTwoDofFinger(3, 16, false, Vec3{-s * 0.022, -0.025, +0.041}, -0.08, 0.020, 0.022);

    return fk;
}

void RobotModel::forwardKinematics() {
    for (int side = 0; side < kNumSides; ++side) {
        sides_[side].fk = computeSideFK(side, sides_[side].q);
    }
}

void RobotModel::computeContactJacobian(int side, int linkBodyId, const Vec3& worldPoint,
                                        std::array<Vec3, kDofsPerSide>& outCols) const {
    outCols.fill(Vec3{0.0, 0.0, 0.0});
    const SideKinematics& fk = sides_[side].fk;

    auto setCol = [&](int j) {
        outCols[j] = cross(fk.jointAxis[j], worldPoint - fk.jointPos[j]);
    };

    // All hand links depend on the 7 arm joints
    for (int j = 0; j < kArmDofs; ++j) {
        setCol(j);
    }

    if (linkBodyId < 0 || linkBodyId >= SideKinematics::kNumFingerCapsules) {
        return; // Palm contact
    }

    const int fingerIdx = linkBodyId / 2;
    const int linkIdx = linkBodyId % 2;

    switch (fingerIdx) {
        case 0: // Thumb: 7, 8, 9
            setCol(7);
            setCol(8);
            if (linkIdx == 1) setCol(9);
            break;
        case 1: // Index: 10, 11, 12
            setCol(10);
            setCol(11);
            if (linkIdx == 1) setCol(12);
            break;
        case 2: // Middle: 13, 14, 15
            setCol(13);
            setCol(14);
            if (linkIdx == 1) setCol(15);
            break;
        case 3: // Ring: 16, 17
            setCol(16);
            if (linkIdx == 1) setCol(17);
            break;
        default:
            break;
    }
}

bool RobotModel::solvePalmIK(int side, const Vec3& targetPos, const Mat3& targetRot,
                             std::array<double, kArmDofs>& outQArm,
                             const std::array<double, kArmDofs>* seedQArm,
                             int maxIter) const {
    const auto& qMin = jointMin();
    const auto& qMax = jointMax();

    std::array<double, kDofsPerSide> qFull = sides_[side].q;
    if (seedQArm) {
        for (int j = 0; j < kArmDofs; ++j) qFull[j] = (*seedQArm)[j];
    }
    for (int j = 0; j < kArmDofs; ++j) {
        qFull[j] = std::clamp(qFull[j], qMin[j], qMax[j]);
    }

    const std::array<double, kArmDofs> qNominal = {0.2, 0.0, 0.0, 1.4, 0.0, 0.0, 0.0};
    constexpr double lambda = 0.02;
    constexpr double lambdaSq = lambda * lambda;

    bool converged = false;
    for (int iter = 0; iter < maxIter; ++iter) {
        const SideKinematics fk = computeSideFK(side, qFull);
        const Vec3 ePos = targetPos - fk.handPos;
        const Mat3 RErr = targetRot * fk.handRot.transpose();
        Vec3 ax;
        double ang = 0.0;
        quatToAxisAngle(mat3ToQuat(RErr), ax, ang);
        const Vec3 eRot = ax * ang;

        if (ePos.norm() < 1e-5 && ang < 1e-4) {
            converged = true;
            break;
        }

        // Build 6x7 geometric Jacobian J = [J_v; J_w]
        double J[6][7];
        for (int j = 0; j < kArmDofs; ++j) {
            const Vec3 jv = cross(fk.jointAxis[j], fk.handPos - fk.jointPos[j]);
            const Vec3 jw = fk.jointAxis[j];
            J[0][j] = jv.x;
            J[1][j] = jv.y;
            J[2][j] = jv.z;
            J[3][j] = jw.x;
            J[4][j] = jw.y;
            J[5][j] = jw.z;
        }

        // A = J * J^T + lambda^2 * I
        double A[6][6];
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                double sum = (r == c) ? lambdaSq : 0.0;
                for (int j = 0; j < 7; ++j) sum += J[r][j] * J[c][j];
                A[r][c] = sum;
            }
        }

        const double err[6] = {ePos.x, ePos.y, ePos.z, eRot.x, eRot.y, eRot.z};
        double y[6] = {};
        if (!solve6x6(A, err, y)) break;

        // Nullspace projection: q_null = 0.05 * (qNominal - qFull), proj = q_null - J^T (A^{-1} (J q_null))
        double qNull[7] = {};
        double JqNull[6] = {};
        for (int j = 0; j < 7; ++j) {
            qNull[j] = 0.05 * (qNominal[j] - qFull[j]);
        }
        for (int r = 0; r < 6; ++r) {
            double s = 0.0;
            for (int j = 0; j < 7; ++j) s += J[r][j] * qNull[j];
            JqNull[r] = s;
        }
        double yNull[6] = {};
        solve6x6(A, JqNull, yNull);

        double dq[7] = {};
        double maxStep = 0.0;
        for (int j = 0; j < 7; ++j) {
            double s = 0.0;
            double jtYNull = 0.0;
            for (int r = 0; r < 6; ++r) {
                s += J[r][j] * y[r];
                jtYNull += J[r][j] * yNull[r];
            }
            dq[j] = s + (qNull[j] - jtYNull);
            maxStep = std::max(maxStep, std::abs(dq[j]));
        }

        const double stepScale = (maxStep > 0.4) ? (0.4 / maxStep) : 1.0;
        for (int j = 0; j < kArmDofs; ++j) {
            qFull[j] = std::clamp(qFull[j] + stepScale * dq[j], qMin[j], qMax[j]);
        }
    }

    if (!converged) {
        const SideKinematics fk = computeSideFK(side, qFull);
        const double pErr = (targetPos - fk.handPos).norm();
        const double aErr = quatAngle(mat3ToQuat(targetRot), fk.handQuat);
        if (pErr < 1e-4 && aErr < 1e-3) converged = true;
    }

    for (int j = 0; j < kArmDofs; ++j) outQArm[j] = qFull[j];
    return converged;
}

void RobotModel::solvePalmVelocityIK(int side, const Vec3& targetVel, const Vec3& targetOmega,
                                     std::array<double, kArmDofs>& outQDotArm) const {
    const SideKinematics& fk = sides_[side].fk;
    double J[6][7];
    for (int j = 0; j < kArmDofs; ++j) {
        const Vec3 jv = cross(fk.jointAxis[j], fk.handPos - fk.jointPos[j]);
        const Vec3 jw = fk.jointAxis[j];
        J[0][j] = jv.x;
        J[1][j] = jv.y;
        J[2][j] = jv.z;
        J[3][j] = jw.x;
        J[4][j] = jw.y;
        J[5][j] = jw.z;
    }

    constexpr double lambdaSq = 0.02 * 0.02;
    double A[6][6];
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            double sum = (r == c) ? lambdaSq : 0.0;
            for (int j = 0; j < 7; ++j) sum += J[r][j] * J[c][j];
            A[r][c] = sum;
        }
    }

    const double rhs[6] = {
        targetVel.x, targetVel.y, targetVel.z,
        targetOmega.x, targetOmega.y, targetOmega.z
    };
    double y[6] = {};
    if (!solve6x6(A, rhs, y)) {
        outQDotArm.fill(0.0);
        return;
    }

    for (int j = 0; j < kArmDofs; ++j) {
        double s = 0.0;
        for (int r = 0; r < 6; ++r) s += J[r][j] * y[r];
        outQDotArm[j] = std::clamp(s, -kArmVelMax, kArmVelMax);
    }
}

void RobotModel::setPalmTarget(int side, const Vec3& pos, const Quat& quat,
                               const Vec3& vel, const Vec3& omega) {
    ArmHandState& st = sides_[side];
    std::array<double, kArmDofs> qCur{};
    for (int j = 0; j < kArmDofs; ++j) qCur[j] = st.q[j];

    std::array<double, kArmDofs> qDesArm{};
    solvePalmIK(side, pos, quatToMat3(quat), qDesArm, &qCur, 25);

    std::array<double, kArmDofs> qDotDesArm{};
    solvePalmVelocityIK(side, vel, omega, qDotDesArm);

    for (int j = 0; j < kArmDofs; ++j) {
        st.qDes[j] = qDesArm[j];
        st.qDotDes[j] = qDotDesArm[j];
    }
}

void RobotModel::setFingerTargets(int side, const std::array<double, kHandDofs>& qHandDes) {
    ArmHandState& st = sides_[side];
    const auto& qMin = jointMin();
    const auto& qMax = jointMax();
    for (int j = 0; j < kHandDofs; ++j) {
        st.qDes[kArmDofs + j] = std::clamp(qHandDes[j], qMin[kArmDofs + j], qMax[kArmDofs + j]);
        st.qDotDes[kArmDofs + j] = 0.0;
    }
}

void RobotModel::openHand(int side) {
    setFingerTargets(side, openHandAngles());
}

void RobotModel::gripBasePose(int side, double pinchScale) {
    setFingerTargets(side, gripBaseAngles(pinchScale));
}

void RobotModel::indexSwipePose(int side, double abdAngle, double mcpFlex, double pipFlex) {
    ArmHandState& st = sides_[side];
    const auto& qMin = jointMin();
    const auto& qMax = jointMax();
    st.qDes[10] = std::clamp(abdAngle, qMin[10], qMax[10]);
    st.qDes[11] = std::clamp(mcpFlex, qMin[11], qMax[11]);
    st.qDes[12] = std::clamp(pipFlex, qMin[12], qMax[12]);
    st.qDotDes[10] = 0.0;
    st.qDotDes[11] = 0.0;
    st.qDotDes[12] = 0.0;
}

void RobotModel::setIndexTipTarget(int side, const Vec3& tipLocalPos, const Vec3& tipLocalVel) {
    auto solveAngles = [&](const Vec3& p, double& outAbd, double& outMcp, double& outPip) {
        const double s = (side == 0) ? 1.0 : -1.0;
        constexpr double L1 = 0.047;
        constexpr double L2 = 0.036;
        constexpr double kMedialCant = 0.35;

        const double dx = p.x - s * 0.022;
        const double dy = p.y - (-0.018);
        const double dz = p.z - 0.034;

        const double totalAngle = std::atan2(-s * dx, std::max(1e-4, dy));
        outAbd = totalAngle - kMedialCant;

        const double rPlane = std::hypot(dx, dy);
        const double d = std::clamp(std::hypot(rPlane, dz), 0.015, L1 + L2 - 0.001);

        const double cosPip = std::clamp((d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -1.0, 1.0);
        outPip = std::acos(cosPip);

        const double alpha = std::atan2(rPlane, dz);
        const double cosBeta = std::clamp((d * d + L1 * L1 - L2 * L2) / (2.0 * L1 * d), -1.0, 1.0);
        outMcp = alpha - std::acos(cosBeta);
    };

    double abd = 0.0, mcp = 0.0, pip = 0.0;
    solveAngles(tipLocalPos, abd, mcp, pip);
    indexSwipePose(side, abd, mcp, pip);

    if (tipLocalVel.normSq() > 1e-12) {
        constexpr double kEps = 1e-5;
        double abd2 = 0.0, mcp2 = 0.0, pip2 = 0.0;
        solveAngles(tipLocalPos + tipLocalVel * kEps, abd2, mcp2, pip2);
        ArmHandState& st = sides_[side];
        st.qDotDes[10] = std::clamp((abd2 - abd) / kEps, -kFingerVelMax, kFingerVelMax);
        st.qDotDes[11] = std::clamp((mcp2 - mcp) / kEps, -kFingerVelMax, kFingerVelMax);
        st.qDotDes[12] = std::clamp((pip2 - pip) / kEps, -kFingerVelMax, kFingerVelMax);
    }
}

void RobotModel::stepPDAndPredict(double dt) {
    if (dt <= 0.0) return;
    const auto& inertias = jointInertia();
    const auto& tMax = jointTorqueMax();
    const auto& vMax = jointVelMax();
    const auto& qMin = jointMin();
    const auto& qMax = jointMax();

    // Critically damped arm PD (~16 Hz bandwidth: omega_n = 100 rad/s, zeta = 1.0)
    constexpr double kArmOmegaN = 100.0;

    for (int side = 0; side < kNumSides; ++side) {
        ArmHandState& st = sides_[side];
        for (int j = 0; j < kDofsPerSide; ++j) {
            const double I = inertias[j];
            double kp = 0.0;
            double kd = 0.0;
            if (j < kArmDofs) {
                kp = I * (kArmOmegaN * kArmOmegaN);
                kd = 2.0 * I * kArmOmegaN;
            } else {
                kp = kFingerKp;
                kd = kFingerKd;
            }

            const double qTarget = std::clamp(st.qDes[j], qMin[j], qMax[j]);
            double tau = kp * (qTarget - st.q[j]) + kd * (st.qDotDes[j] - st.qDot[j]);
            tau = std::clamp(tau, -tMax[j], tMax[j]);
            st.lastTorque[j] = tau;

            st.qDot[j] = std::clamp(st.qDot[j] + (tau / I) * dt, -vMax[j], vMax[j]);
        }
    }
}

void RobotModel::applyJointImpulse(int side, int linkBodyId, const Vec3& worldPoint,
                                   const Vec3& impulseOnRobot) {
    std::array<Vec3, kDofsPerSide> JCols{};
    computeContactJacobian(side, linkBodyId, worldPoint, JCols);

    const auto& inertias = jointInertia();
    const auto& vMax = jointVelMax();
    ArmHandState& st = sides_[side];

    for (int j = 0; j < kDofsPerSide; ++j) {
        const double tauImp = dot(JCols[j], impulseOnRobot);
        if (tauImp != 0.0) {
            st.qDot[j] = std::clamp(st.qDot[j] + tauImp / inertias[j], -vMax[j], vMax[j]);
        }
    }
}

void RobotModel::integratePositions(double dt) {
    if (dt <= 0.0) return;
    const auto& qMin = jointMin();
    const auto& qMax = jointMax();
    const auto& vMax = jointVelMax();

    for (int side = 0; side < kNumSides; ++side) {
        ArmHandState& st = sides_[side];
        for (int j = 0; j < kDofsPerSide; ++j) {
            st.qDot[j] = std::clamp(st.qDot[j], -vMax[j], vMax[j]);
            const double qNext = st.q[j] + st.qDot[j] * dt;
            if (qNext <= qMin[j]) {
                st.q[j] = qMin[j];
                if (st.qDot[j] < 0.0) st.qDot[j] = 0.0;
            } else if (qNext >= qMax[j]) {
                st.q[j] = qMax[j];
                if (st.qDot[j] > 0.0) st.qDot[j] = 0.0;
            } else {
                st.q[j] = qNext;
            }
        }
    }

    // Recompute FK immediately so colliders ALWAYS match FK(q) within < 1e-6
    forwardKinematics();
}

bool RobotModel::verifyFKAlignment(double posTol, double angTol) const {
    for (int side = 0; side < kNumSides; ++side) {
        const SideKinematics ref = computeSideFK(side, sides_[side].q);
        const SideKinematics& cur = sides_[side].fk;

        if ((cur.handPos - ref.handPos).norm() > posTol) return false;
        if (quatAngle(cur.handQuat, ref.handQuat) > angTol) return false;

        if ((cur.palmOBB.center - ref.palmOBB.center).norm() > posTol) return false;
        if (quatAngle(mat3ToQuat(cur.palmOBB.axes), mat3ToQuat(ref.palmOBB.axes)) > angTol) return false;

        for (int k = 0; k < SideKinematics::kNumFingerCapsules; ++k) {
            if ((cur.fingerCapsules[k].segA - ref.fingerCapsules[k].segA).norm() > posTol) return false;
            if ((cur.fingerCapsules[k].segB - ref.fingerCapsules[k].segB).norm() > posTol) return false;
        }
    }
    return true;
}

} // namespace cube
