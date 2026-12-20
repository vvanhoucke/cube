#include "cube/cube_mechanics.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

CubeMechanics::CubeMechanics() {
    reset(CubeState{});
}

void CubeMechanics::reset(const CubeState& initialState) {
    state_ = initialState;
    activeAxis_ = -1;
    theta_ = 0.0;
    thetaDot_ = 0.0;
    armedPos_ = false;
    armedNeg_ = false;
    cooldownTimer_ = 0.0;
    cooldownAxis_ = -1;

    physicalTurnsCommitted_ = 0;
    directStateMutations_ = 0;
    zeroContactTurns_ = 0;
    turnIntegratedHandTorque_ = 0.0;
    turnIntegratedTotalTorque_ = 0.0;
    committedThisStep_ = false;
    lastCommitAxis_ = -1;
    lastCommitDir_ = 0;
    interlockBlockedThisStep_ = false;
}

bool CubeMechanics::isCubieInLayer(int cubieIdx, int axis) const {
    if (cubieIdx < 0 || cubieIdx >= CubeState::kNumCubies || axis < 0 || axis >= 6) {
        return false;
    }
    const IntVec3& p = state_.cubie(cubieIdx).pos;
    const IntVec3 n = faceNormalInt(axis);
    return (p.x * n.x + p.y * n.y + p.z * n.z) == 1;
}

bool CubeMechanics::isOrthogonallyLocked() const {
    return activeAxis_ >= 0 && std::abs(theta_) > kEpsLock;
}

void CubeMechanics::getCubieWorldPose(int cubieIdx,
                                      const Vec3& cubePos,
                                      const Quat& cubeQuat,
                                      Vec3& outPos,
                                      Quat& outQuat) const {
    const Cubie& c = state_.cubie(cubieIdx);
    Vec3 localPos{
        static_cast<double>(c.pos.x) * kCubiePitch,
        static_cast<double>(c.pos.y) * kCubiePitch,
        static_cast<double>(c.pos.z) * kCubiePitch
    };
    Quat localQuat = mat3ToQuat(c.rot.toMat3());

    if (activeAxis_ >= 0 && isCubieInLayer(cubieIdx, activeAxis_) && std::abs(theta_) > 1e-12) {
        const Quat qLayer = axisAngleToQuat(faceNormalVec3(activeAxis_), theta_);
        localPos = qLayer.rotate(localPos);
        localQuat = (qLayer * localQuat).normalized();
    }

    outPos = cubePos + cubeQuat.rotate(localPos);
    outQuat = (cubeQuat * localQuat).normalized();
}

void CubeMechanics::step(double dt,
                         const std::array<double, 6>& tauLayer,
                         const std::array<double, 6>& tauTotal,
                         const std::array<double, 6>& tauLayerHand) {
    std::array<double, 6> jLayer{};
    std::array<double, 6> jTotal{};
    std::array<double, 6> jHand{};
    for (int i = 0; i < 6; ++i) {
        jLayer[i] = tauLayer[i] * dt;
        jTotal[i] = tauTotal[i] * dt;
        jHand[i]  = tauLayerHand[i] * dt;
    }
    stepWithImpulses(dt, jLayer, jTotal, jHand);
}

void CubeMechanics::stepWithImpulses(double dt,
                                     const std::array<double, 6>& layerAngImpulse,
                                     const std::array<double, 6>& totalAngImpulse,
                                     const std::array<double, 6>& handLayerAngImpulse) {
    if (dt <= 0.0) return;

    committedThisStep_ = false;
    interlockBlockedThisStep_ = false;

    if (cooldownTimer_ > 0.0) {
        cooldownTimer_ = std::max(0.0, cooldownTimer_ - dt);
        if (cooldownTimer_ == 0.0) cooldownAxis_ = -1;
    }

    std::array<double, 6> netImp{};
    for (int a = 0; a < 6; ++a) {
        netImp[a] = layerAngImpulse[a] - (kILayer / kI0) * totalAngImpulse[a];
    }

    const double stictionImpulse = kTauCoulomb * dt;

    // Find strongest orthogonal driving impulse
    int bestOtherAxis = -1;
    double bestOtherAbs = 0.0;
    for (int a = 0; a < 6; ++a) {
        if (a == activeAxis_) continue;
        const double v = std::abs(netImp[a]);
        if (v > bestOtherAbs) {
            bestOtherAbs = v;
            bestOtherAxis = a;
        }
    }

    if (activeAxis_ >= 0) {
        if (bestOtherAxis >= 0 && bestOtherAbs > stictionImpulse) {
            if (std::abs(theta_) > kEpsLock) {
                // Orthogonal layer interlock: internal piece interference blocks orthogonal turns
                interlockBlockedThisStep_ = true;
            } else if (std::abs(thetaDot_) <= 0.40 &&
                       (std::abs(netImp[activeAxis_]) <= stictionImpulse ||
                        (std::abs(theta_) <= 0.005 &&
                         std::abs(netImp[activeAxis_]) <= 4.0 * stictionImpulse &&
                         bestOtherAbs > 4.0 * std::abs(netImp[activeAxis_])))) {
                // Settled inside +/-eps_lock and unforced (or dominated >4x near center against micro-torque): allow switching to new orthogonal axis
                activeAxis_ = bestOtherAxis;
                theta_ = 0.0;
                thetaDot_ = 0.0;
                armedPos_ = false;
                armedNeg_ = false;
                turnIntegratedHandTorque_ = 0.0;
                turnIntegratedTotalTorque_ = 0.0;
            }
        }
    } else {
        if (bestOtherAxis >= 0 && bestOtherAbs > stictionImpulse) {
            activeAxis_ = bestOtherAxis;
            theta_ = 0.0;
            thetaDot_ = 0.0;
            armedPos_ = false;
            armedNeg_ = false;
            turnIntegratedHandTorque_ = 0.0;
            turnIntegratedTotalTorque_ = 0.0;
        }
    }

    if (activeAxis_ < 0) return;

    // Accumulate hand vs total contact angular impulse during turn motion
    if (std::abs(theta_) > 1e-6 || std::abs(thetaDot_) > 1e-6 || std::abs(layerAngImpulse[activeAxis_]) > 0.0) {
        turnIntegratedHandTorque_ += std::abs(handLayerAngImpulse[activeAxis_]);
        turnIntegratedTotalTorque_ += std::abs(layerAngImpulse[activeAxis_]);
    }

    // Magnetic detent + core viscous damping (SPEC.md §3.2)
    const double tauMag = -kMag * std::sin(4.0 * theta_);
    const double tauViscous = -kCore * thetaDot_;

    const double thetaDotTmp =
        thetaDot_ + (netImp[activeAxis_] + (tauMag + tauViscous) * dt) / kIEffLayer;

    // Semi-implicit impulse-clamped Coulomb dry stiction
    const double dOmegaC = stictionImpulse / kIEffLayer;
    if (std::abs(thetaDotTmp) <= dOmegaC) {
        thetaDot_ = 0.0;
    } else {
        thetaDot_ = thetaDotTmp - std::copysign(dOmegaC, thetaDotTmp);
    }

    theta_ += thetaDot_ * dt;

    // Hysteresis arming & disarming across zero
    if (theta_ >= kArmAngle) {
        armedPos_ = true;
    } else if (theta_ <= 0.0) {
        armedPos_ = false;
    }

    if (theta_ <= -kArmAngle) {
        armedNeg_ = true;
    } else if (theta_ >= 0.0) {
        armedNeg_ = false;
    }

    // Hysteresis detent commit check (with 15 ms cooldown on same axis)
    const bool cooledDown = !(cooldownTimer_ > 0.0 && cooldownAxis_ == activeAxis_);
    if (cooledDown && armedPos_ && theta_ >= kCommitThreshold) {
        commitPhysicalDetent(activeAxis_, +1);
        theta_ -= kHalfPi;
        armedPos_ = false;
        armedNeg_ = false;
        cooldownTimer_ = kCommitCooldown;
        cooldownAxis_ = activeAxis_;
    } else if (cooledDown && armedNeg_ && theta_ <= -kCommitThreshold) {
        commitPhysicalDetent(activeAxis_, -1);
        theta_ += kHalfPi;
        armedPos_ = false;
        armedNeg_ = false;
        cooldownTimer_ = kCommitCooldown;
        cooldownAxis_ = activeAxis_;
    }

    // Keep theta bounded in [-pi, pi]
    while (theta_ > kPi) theta_ -= kTwoPi;
    while (theta_ < -kPi) theta_ += kTwoPi;

    // Clear turn torque accumulator if settled at rest inside eps_lock
    if (std::abs(theta_) <= kEpsLock && thetaDot_ == 0.0 && std::abs(netImp[activeAxis_]) <= stictionImpulse) {
        turnIntegratedHandTorque_ = 0.0;
        turnIntegratedTotalTorque_ = 0.0;
        if (std::abs(theta_) < 1e-6) {
            theta_ = 0.0;
            activeAxis_ = -1;
        }
    }
}

void CubeMechanics::commitPhysicalDetent(int axis, int dir) {
    state_.applyQuarterTurn(axis, dir);
    ++physicalTurnsCommitted_;
    committedThisStep_ = true;
    lastCommitAxis_ = axis;
    lastCommitDir_ = dir;

    const bool sufficientHandTorque = turnIntegratedHandTorque_ > 1e-4;
    const bool handDominant = (turnIntegratedTotalTorque_ <= 0.0) ||
                              (turnIntegratedHandTorque_ >= 0.99 * turnIntegratedTotalTorque_);
    if (!sufficientHandTorque || !handDominant) {
        ++zeroContactTurns_;
    }

    turnIntegratedHandTorque_ = 0.0;
    turnIntegratedTotalTorque_ = 0.0;
}

void CubeMechanics::forceDirectMoveAudited(Move m) {
    state_.applyMove(m);
    ++directStateMutations_;
}

} // namespace cube
