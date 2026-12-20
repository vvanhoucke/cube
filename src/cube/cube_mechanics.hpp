#pragma once

#include "cube/cube_state.hpp"
#include "math/vec_math.hpp"
#include <array>

namespace cube {

class CubeMechanics {
public:
    // Physical constants from SPEC.md §3.2
    static constexpr double kEdgeLength      = 0.057;   // L_cube (m)
    static constexpr double kHalfExtent      = 0.0285;  // h = L_cube / 2 (m)
    static constexpr double kCubiePitch      = 0.019;   // m
    static constexpr double kCubieHalfExtent = 0.0092;  // m
    static constexpr double kMass            = 0.085;   // m_cube (kg)
    static constexpr double kI0              = (1.0 / 6.0) * kMass * kEdgeLength * kEdgeLength; // ~4.603e-5 kg*m^2
    static constexpr double kILayer          = kI0 / 3.0;           // ~1.534e-5 kg*m^2
    static constexpr double kIBase           = (2.0 * kI0) / 3.0;   // ~3.069e-5 kg*m^2
    static constexpr double kIEffLayer       = (kILayer * kIBase) / kI0; // ~1.023e-5 kg*m^2

    static constexpr double kEpsLock         = 0.035;   // rad (orthogonal layer interlock threshold)
    static constexpr double kMag             = 0.012;   // N*m (magnetic detent stiffness)
    static constexpr double kCore            = 1.2e-3;  // N*m*s/rad (viscous damping, zeta ~ 0.856)
    static constexpr double kTauCoulomb      = 0.0012;  // N*m (Coulomb dry stiction, deadband ~0.025 rad < eps_lock)
    static constexpr double kArmAngle        = kPi * 0.25;          // +/-45 deg hysteresis arm
    static constexpr double kCommitThreshold = kPi * 0.5 - 0.08;    // +/-85.4 deg commit threshold
    static constexpr double kCommitCooldown  = 0.015;               // 15 ms post-commit cooldown

    CubeMechanics();

    void reset(const CubeState& initialState = CubeState{});

    // Advance layer mechanics by dt (s) given cube-local angular impulses (N*m*s)
    // along the 6 face normals (0:U, 1:D, 2:L, 3:R, 4:F, 5:B).
    void stepWithImpulses(double dt,
                          const std::array<double, 6>& layerAngImpulse,
                          const std::array<double, 6>& totalAngImpulse,
                          const std::array<double, 6>& handLayerAngImpulse);

    // Torque-based overload (converts tau * dt to angular impulses).
    void step(double dt,
              const std::array<double, 6>& tauLayer,
              const std::array<double, 6>& tauTotal,
              const std::array<double, 6>& tauLayerHand);

    // Exact cubie world pose including active continuous layer angle theta_
    void getCubieWorldPose(int cubieIdx,
                           const Vec3& cubePos,
                           const Quat& cubeQuat,
                           Vec3& outPos,
                           Quat& outQuat) const;

    // True iff cubieIdx currently lies on the rotatable layer of axis (dot(p, n_axis) == +1)
    bool isCubieInLayer(int cubieIdx, int axis) const;

    // Orthogonally locked iff an active layer is displaced past +/-eps_lock
    bool isOrthogonallyLocked() const;

    // Accessors
    const CubeState& state() const { return state_; }
    int activeAxis() const { return activeAxis_; }
    double theta() const { return theta_; }
    double thetaDot() const { return thetaDot_; }
    bool armedPos() const { return armedPos_; }
    bool armedNeg() const { return armedNeg_; }
    double cooldownTimer() const { return cooldownTimer_; }

    // Telemetry & Integrity counters
    int physicalTurnsCommitted() const { return physicalTurnsCommitted_; }
    int directStateMutations() const { return directStateMutations_; }
    int zeroContactTurns() const { return zeroContactTurns_; }
    double turnIntegratedHandTorque() const { return turnIntegratedHandTorque_; }
    bool committedThisStep() const { return committedThisStep_; }
    int lastCommitAxis() const { return lastCommitAxis_; }
    int lastCommitDir() const { return lastCommitDir_; }
    bool interlockBlockedThisStep() const { return interlockBlockedThisStep_; }

    // Audited direct mutation (increments directStateMutations_ — NEVER used in valid simulation)
    void forceDirectMoveAudited(Move m);

private:
    void commitPhysicalDetent(int axis, int dir);

    CubeState state_{};
    int activeAxis_ = -1;
    double theta_ = 0.0;
    double thetaDot_ = 0.0;
    bool armedPos_ = false;
    bool armedNeg_ = false;
    double cooldownTimer_ = 0.0;
    int cooldownAxis_ = -1;

    int physicalTurnsCommitted_ = 0;
    int directStateMutations_ = 0;
    int zeroContactTurns_ = 0;
    double turnIntegratedHandTorque_ = 0.0;
    double turnIntegratedTotalTorque_ = 0.0;
    bool committedThisStep_ = false;
    int lastCommitAxis_ = -1;
    int lastCommitDir_ = 0;
    bool interlockBlockedThisStep_ = false;
};

} // namespace cube
