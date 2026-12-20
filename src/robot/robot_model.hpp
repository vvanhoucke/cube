#pragma once

#include "math/vec_math.hpp"
#include <array>
#include <string>

namespace cube {

struct ArmLinkTransform {
    Vec3 pos{0.0, 0.0, 0.0};       // Link midpoint in world frame
    Quat quat = Quat::identity();  // Orientation (local +Y along link axis)
    double len = 0.0;
    double rad = 0.025;
};

struct FingerCapsule {
    Vec3 segA{0.0, 0.0, 0.0};
    Vec3 segB{0.0, 0.0, 0.0};
    Vec3 center{0.0, 0.0, 0.0};
    Quat quat = Quat::identity();
    double len = 0.0;
    double radius = 0.0085;
    int fingerIdx = 0; // 0:thumb, 1:index, 2:middle, 3:ring
    int linkIdx = 0;   // 0:proximal, 1:distal
    int bodyId = 0;    // fingerIdx * 2 + linkIdx
};

struct SideKinematics {
    static constexpr int kDofsPerSide = 18;
    static constexpr int kNumArmLinks = 3; // upper arm, forearm, palm
    static constexpr int kNumFingers = 4;
    static constexpr int kNumFingerCapsules = 8; // 2 per finger

    Vec3 handPos{0.0, 0.0, 0.0};
    Quat handQuat = Quat::identity();
    Mat3 handRot = Mat3::identity();

    OBB palmOBB{};
    std::array<ArmLinkTransform, kNumArmLinks> armLinks{};
    std::array<FingerCapsule, kNumFingerCapsules> fingerCapsules{};
    std::array<Vec3, kNumFingers> fingerTips{};

    // World joint pivot positions and rotation axes for exact geometric Jacobians
    std::array<Vec3, kDofsPerSide> jointPos{};
    std::array<Vec3, kDofsPerSide> jointAxis{};
};

struct ArmHandState {
    static constexpr int kDofsPerSide = 18;
    std::array<double, kDofsPerSide> q{};
    std::array<double, kDofsPerSide> qDot{};
    std::array<double, kDofsPerSide> qDes{};
    std::array<double, kDofsPerSide> qDotDes{};
    std::array<double, kDofsPerSide> lastTorque{};
    SideKinematics fk{};
};

class RobotModel {
public:
    static constexpr int kNumSides = 2; // 0: Left (+X), 1: Right (-X)
    static constexpr int kArmDofs = 7;
    static constexpr int kHandDofs = 11;
    static constexpr int kDofsPerSide = kArmDofs + kHandDofs; // 18
    static constexpr int kTotalDofs = kNumSides * kDofsPerSide; // 36
    static constexpr int kNumFingers = 4;

    // Arm geometry (SPEC.md §2.2, §3.3)
    static constexpr double kUpperArmLen = 0.38;
    static constexpr double kForearmLen  = 0.36;
    static constexpr double kPalmLen     = 0.07;

    // Palm OBB (0.064 x 0.018 x 0.064 m), top surface at y_hand = -0.0285 m
    static constexpr Vec3 kPalmHalfExtents{0.032, 0.009, 0.032};
    static constexpr Vec3 kPalmLocalCenter{0.0, -0.0375, 0.0};

    // Finger collision & friction properties (SPEC.md §3.3)
    static constexpr double kFingerRadius        = 0.0085;
    static constexpr double kSiliconeMuS         = 1.15;
    static constexpr double kSiliconeMuK         = 1.00;
    static constexpr double kSiliconeRestitution = 0.04;
    static constexpr double kFingerKp            = 0.8;
    static constexpr double kFingerKd            = 0.022;
    static constexpr double kFingerTorqueMax     = 1.8;
    static constexpr double kFingerVelMax        = 35.0;
    static constexpr double kArmVelMax           = 18.0;

    RobotModel();

    void reset();
    void reset(const Vec3& leftHandPos, const Quat& leftHandQuat,
               const Vec3& rightHandPos, const Quat& rightHandQuat);

    // Compute exact FK for any side and joint vector (pure functional)
    static SideKinematics computeSideFK(int side, const std::array<double, kDofsPerSide>& q);
    void forwardKinematics();

    // Exact 3x18 linear velocity Jacobian J_c at world point r_c attached to linkBodyId
    // linkBodyId: -1 for palm, 0..7 for finger capsule (fingerIdx * 2 + linkIdx)
    void computeContactJacobian(int side, int linkBodyId, const Vec3& worldPoint,
                                std::array<Vec3, kDofsPerSide>& outCols) const;

    // Damped-least-squares Jacobian IK for desired palm/hand pose
    bool solvePalmIK(int side, const Vec3& targetPos, const Mat3& targetRot,
                     std::array<double, kArmDofs>& outQArm,
                     const std::array<double, kArmDofs>* seedQArm = nullptr,
                     int maxIter = 30) const;

    void solvePalmVelocityIK(int side, const Vec3& targetVel, const Vec3& targetOmega,
                             std::array<double, kArmDofs>& outQDotArm) const;

    // High-level targets
    void setPalmTarget(int side, const Vec3& pos, const Quat& quat,
                       const Vec3& vel = Vec3{0.0, 0.0, 0.0},
                       const Vec3& omega = Vec3{0.0, 0.0, 0.0});
    void setFingerTargets(int side, const std::array<double, kHandDofs>& qHandDes);
    void openHand(int side);
    void gripBasePose(int side, double pinchScale = 1.0);
    void indexSwipePose(int side, double abdAngle, double mcpFlex, double pipFlex);
    void setIndexTipTarget(int side, const Vec3& tipLocalPos,
                           const Vec3& tipLocalVel = Vec3{0.0, 0.0, 0.0});

    // Semi-implicit dynamics & PGS coupling
    void stepPDAndPredict(double dt);
    void applyJointImpulse(int side, int linkBodyId, const Vec3& worldPoint,
                           const Vec3& impulseOnRobot);
    void integratePositions(double dt);

    // Integrity check: collider primitives match FK(q) within tolerance
    bool verifyFKAlignment(double posTol = 1e-6, double angTol = 1e-6) const;

    const ArmHandState& sideState(int side) const { return sides_[side]; }
    ArmHandState& sideStateMut(int side) { return sides_[side]; }
    const SideKinematics& sideFK(int side) const { return sides_[side].fk; }

    static Vec3 shoulderPos(int side);
    static const std::array<double, kDofsPerSide>& jointMin();
    static const std::array<double, kDofsPerSide>& jointMax();
    static const std::array<double, kDofsPerSide>& jointInertia();
    static const std::array<double, kDofsPerSide>& jointVelMax();
    static const std::array<double, kDofsPerSide>& jointTorqueMax();
    static const char* fingerName(int fingerIdx);
    static std::array<double, kHandDofs> openHandAngles();
    static std::array<double, kHandDofs> gripBaseAngles(double pinchScale = 1.0);

private:
    std::array<ArmHandState, kNumSides> sides_{};
};

} // namespace cube
