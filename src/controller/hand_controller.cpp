#include "controller/hand_controller.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

namespace {

void hermiteInterpolate(const Vec3& p0, const Vec3& v0,
                        const Vec3& p1, const Vec3& v1,
                        double T, double tau,
                        Vec3& outP, Vec3& outV) {
    if (T <= 1e-6) {
        outP = p1;
        outV = v1;
        return;
    }
    const double u = std::clamp(tau / T, 0.0, 1.0);
    const double u2 = u * u;
    const double u3 = u2 * u;

    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;

    const double dh00 = (6.0 * u2 - 6.0 * u) / T;
    const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    const double dh01 = (-6.0 * u2 + 6.0 * u) / T;
    const double dh11 = 3.0 * u2 - 2.0 * u;

    outP = p0 * h00 + v0 * (T * h10) + p1 * h01 + v1 * (T * h11);
    outV = p0 * dh00 + v0 * dh10 + p1 * dh01 + v1 * dh11;
}

Vec3 clampCatchPoint(int side, const Vec3& p) {
    const Vec3 nom = CascadePlanner::nominalCatchPos(side);
    return {
        std::clamp(p.x, nom.x - 0.14, nom.x + 0.14),
        std::clamp(p.y, nom.y - 0.08, nom.y + 0.08),
        std::clamp(p.z, 0.22, 0.46)
    };
}

Mat3 nearestAxisAlignedMat3(const Mat3& R) {
    const auto& rots = CascadePlanner::axisAlignedRotations();
    int best = 0;
    double bestTr = -1e30;
    const Mat3 rt = R.transpose();
    for (int i = 0; i < 24; ++i) {
        const double tr = (rots[i] * rt).trace();
        if (tr > bestTr) {
            bestTr = tr;
            best = i;
        }
    }
    return rots[best];
}

double nearestYawMod90(const Mat3& R) {
    const Mat3 rNear = nearestAxisAlignedMat3(R);
    const Mat3 rErr = R * rNear.transpose();
    return std::atan2(rErr(0, 2), rErr(2, 2));
}

} // namespace

void HandController::reset() {
    stageBStartDwell_[0] = -1.0;
    stageBStartDwell_[1] = -1.0;
    prevPhase_[0] = HandScheduleState::Phase::EmptyPreCatch;
    prevPhase_[1] = HandScheduleState::Phase::EmptyPreCatch;
    lastCmdPalmPos_[0] = Vec3{0.0, 0.0, 0.0};
    lastCmdPalmPos_[1] = Vec3{0.0, 0.0, 0.0};
    lastCmdPalmVel_[0] = Vec3{0.0, 0.0, 0.0};
    lastCmdPalmVel_[1] = Vec3{0.0, 0.0, 0.0};
    cushionP0_[0] = Vec3{0.0, 0.0, 0.0};
    cushionP0_[1] = Vec3{0.0, 0.0, 0.0};
    cushionV0_[0] = Vec3{0.0, 0.0, 0.0};
    cushionV0_[1] = Vec3{0.0, 0.0, 0.0};
    cushionTouchTime_[0] = -1.0;
    cushionTouchTime_[1] = -1.0;
    cushionDurY_[0] = 0.11;
    cushionDurY_[1] = 0.11;
    cushionEndZ_[0] = 0.37;
    cushionEndZ_[1] = 0.37;
    throwCenterOffset_[0] = Vec3{0.0, 0.0, 0.0};
    throwCenterOffset_[1] = Vec3{0.0, 0.0, 0.0};
    throwVelInt_[0] = Vec3{0.0, 0.0, 0.0};
    throwVelInt_[1] = Vec3{0.0, 0.0, 0.0};
    throwYDelay_[0] = 0.0;
    throwYDelay_[1] = 0.0;
    prevTurnCommitted_[0] = false;
    prevTurnCommitted_[1] = false;
    postTurnClearMR_[0] = false;
    postTurnClearMR_[1] = false;
    postTurnZShift_[0] = 0.0;
    postTurnZShift_[1] = 0.0;
    slipBailLatched_[0] = false;
    slipBailLatched_[1] = false;
    commitPalmQuat_[0] = Quat::identity();
    commitPalmQuat_[1] = Quat::identity();
    lastThumbContactTime_[0] = -1.0;
    lastThumbContactTime_[1] = -1.0;
    holdOpenMR_[0] = false;
    holdOpenMR_[1] = false;
    settleStartDwell_[0] = -1.0;
    settleStartDwell_[1] = -1.0;
    settleStartX_[0] = 0.0;
    settleStartX_[1] = 0.0;
    slipBailStartDwell_[0] = -1.0;
    slipBailStartDwell_[1] = -1.0;
    slipBailStartX_[0] = 0.0;
    slipBailStartX_[1] = 0.0;
}

void HandController::update(const CascadePlanner& planner, PhysicsWorld& world) {
    for (int side = 0; side < 2; ++side) {
        const auto& h = planner.handState(side);
        if (h.phase != HandScheduleState::Phase::FingerTurn || !h.turnActive) {
            stageBStartDwell_[side] = -1.0;
        }
        if (h.phase != HandScheduleState::Phase::FingerTurn) {
            postTurnClearMR_[side] = false;
            postTurnZShift_[side] = 0.0;
            slipBailLatched_[side] = false;
            settleStartDwell_[side] = -1.0;
            slipBailStartDwell_[side] = -1.0;
        }
        if (h.phase != HandScheduleState::Phase::CatchCushion &&
            h.phase != HandScheduleState::Phase::FingerTurn) {
            holdOpenMR_[side] = false;
        }
        if (h.phase == HandScheduleState::Phase::CatchCushion &&
            prevPhase_[side] != HandScheduleState::Phase::CatchCushion) {
            cushionP0_[side] = world.robot().sideFK(side).handPos;
            cushionV0_[side] = lastCmdPalmVel_[side];
            cushionTouchTime_[side] = -1.0;
            cushionDurY_[side] = 0.11;
            double cbZ = cushionP0_[side].z - 0.007;
            if (h.holdingCube >= 0) cbZ = world.cube(h.holdingCube).pos.z;
            cushionEndZ_[side] = std::clamp(cbZ + 0.0085, 0.315, 0.388);
        }
        if (h.phase == HandScheduleState::Phase::Throw &&
            prevPhase_[side] != HandScheduleState::Phase::Throw) {
            throwCenterOffset_[side] = Vec3{0.0, 0.0, 0.0};
            throwVelInt_[side] = Vec3{0.0, 0.0, 0.0};
            throwYDelay_[side] = 0.0;
        }
        switch (h.phase) {
            case HandScheduleState::Phase::EmptyPreCatch:
                driveEmptyPreCatch(side, planner, world);
                break;
            case HandScheduleState::Phase::CatchCushion:
                driveCatchCushion(side, planner, world);
                break;
            case HandScheduleState::Phase::FingerTurn:
                driveFingerTurn(side, planner, world);
                break;
            case HandScheduleState::Phase::Throw:
                driveThrow(side, planner, world);
                break;
        }
        prevPhase_[side] = h.phase;
    }
}

void HandController::driveEmptyPreCatch(int side, const CascadePlanner& planner, PhysicsWorld& world) {
    const HandScheduleState& h = planner.handState(side);
    const double t = world.simTime();
    const double tEmpty = (h.lastThrowTime >= 0.0) ? std::max(0.0, t - h.lastThrowTime) : 0.0;
    const double tCatchNom = h.nextCatchTime + h.incomingFlightOffset;
    const double dtRem = std::max(0.0, tCatchNom - t);
    const bool firstCatch = (h.lastThrowTime < 0.0);

    const Vec3 nomCatch = CascadePlanner::nominalCatchPos(side);
    Vec3 pIntercept = h.hasIncomingCatchPos ? clampCatchPoint(side, h.incomingCatchPos) : nomCatch;
    Vec3 vMatch{0.0, -5.20, 0.0};

    Vec3 vAtCatch{0.0, -5.20, 0.0};
    double dtEff = dtRem;
    if (h.incomingCube >= 0) {
        const CubeBody& cb = world.cube(h.incomingCube);
        double dtToArrival = dtRem;
        if (!firstCatch && dtRem <= 0.160 && cb.vel.y < -0.5) {
            if (cb.pos.y <= nomCatch.y) {
                dtToArrival = 0.0;
                dtEff = 0.0;
            } else {
                const double g = -PhysicsWorld::kGravity.y;
                const double disc = std::max(0.0, cb.vel.y * cb.vel.y + 2.0 * g * std::max(0.0, cb.pos.y - nomCatch.y));
                const double tBall = std::max(0.0, (cb.vel.y + std::sqrt(disc)) / g);
                dtToArrival = std::clamp(tBall, 0.0, 0.180);
                dtEff = dtToArrival;
            }
        }
        const Vec3 pPred = cb.pos + cb.vel * dtToArrival + 0.5 * PhysicsWorld::kGravity * (dtToArrival * dtToArrival);
        pIntercept = clampCatchPoint(side, pPred);
        vAtCatch = cb.vel + PhysicsWorld::kGravity * dtToArrival;
        vMatch = {
            std::clamp(vAtCatch.x, -1.4, 1.4),
            std::clamp(vAtCatch.y + (firstCatch ? 0.0 : 0.14), -5.55, -1.0),
            std::clamp(vAtCatch.z, -1.4, 1.4)
        };
    }

    const double s = (side == 0) ? 1.0 : -1.0;
    const bool turnCatch = planner.isLikelyTurnCatch(side);
    const double matchWindow = 0.068;
    const double zOffPre = 0.0085;
    const double xOffPre = turnCatch ? (+s * 0.0020) : (s * 0.0025);
    constexpr double kClearEmptyDur = 0.045;
    const Vec3 pTarget = pIntercept + Vec3{xOffPre, -0.008, zOffPre};
    const double gapReady = 0.008 + 0.32 * matchWindow + 6.0 * matchWindow * matchWindow;
    const double gapVelReady = 0.32 + 12.0 * matchWindow;
    const Vec3 vReady = firstCatch
        ? Vec3{0.0, 0.0, 0.0}
        : Vec3{
            std::clamp(vAtCatch.x - PhysicsWorld::kGravity.x * matchWindow, -1.4, 1.4),
            std::clamp(vAtCatch.y - PhysicsWorld::kGravity.y * matchWindow + gapVelReady, -5.55, -1.0),
            std::clamp(vAtCatch.z - PhysicsWorld::kGravity.z * matchWindow, -1.4, 1.4)
        };
    const Vec3 pReady = firstCatch
        ? (pTarget + Vec3{0.0, 0.085, 0.0})
        : (pIntercept - vAtCatch * matchWindow + 0.5 * PhysicsWorld::kGravity * (matchWindow * matchWindow) +
           Vec3{xOffPre, -gapReady, zOffPre});

    Vec3 pDes = pReady;
    Vec3 vDes{0.0, 0.0, 0.0};
    Quat qDes = Quat::identity();

    const Vec3 vBiasRetreat = h.palmAtDetachQuat.rotate(Vec3{0.0, -1.8, +0.25});
    const Vec3 aPullRetreat{0.0, -35.0, 0.0};
    const double dtClearTotal = (CascadePlanner::kTDwell - h.lastPalmDetachOffset) + kClearEmptyDur;

    if (!firstCatch && tEmpty < kClearEmptyDur) {
        const double dtAfter = (CascadePlanner::kTDwell - h.lastPalmDetachOffset) + tEmpty;
        vDes = h.velAtDetach + vBiasRetreat + aPullRetreat * dtAfter;
        pDes = h.palmAtDetachPos + (h.velAtDetach + vBiasRetreat) * dtAfter + 0.5 * aPullRetreat * (dtAfter * dtAfter);
        qDes = h.palmAtDetachQuat;
    } else if (dtEff > matchWindow) {
        const double startMoveTime = firstCatch ? 0.0 : (h.lastThrowTime + kClearEmptyDur);
        const double moveDur = std::max(0.015, (t + dtEff) - matchWindow - startMoveTime);
        const double tau = std::clamp(t - startMoveTime, 0.0, moveDur);
        const Vec3 pFrom = firstCatch
            ? h.emptyStartPos
            : (h.palmAtDetachPos + (h.velAtDetach + vBiasRetreat) * dtClearTotal + 0.5 * aPullRetreat * (dtClearTotal * dtClearTotal));
        const Vec3 vFrom = firstCatch
            ? Vec3{0.0, 0.0, 0.0}
            : (h.velAtDetach + vBiasRetreat + aPullRetreat * dtClearTotal);
        hermiteInterpolate(pFrom, vFrom, pReady, vReady, moveDur, tau, pDes, vDes);
        const double uQ = std::clamp(tau / std::min(moveDur, 0.140), 0.0, 1.0);
        qDes = firstCatch ? Quat::identity() : slerp(h.palmAtDetachQuat, Quat::identity(), uQ);
    } else if (!firstCatch && h.incomingCube >= 0) {
        const CubeBody& cb = world.cube(h.incomingCube);
        const double gapY = 0.008 + 0.32 * dtEff + 6.0 * dtEff * dtEff;
        const double gapVelY = 0.32 + 12.0 * dtEff;
        pDes = Vec3{
            std::clamp(cb.pos.x, nomCatch.x - 0.14, nomCatch.x + 0.14),
            cb.pos.y,
            std::clamp(cb.pos.z, 0.22, 0.46)
        } + Vec3{xOffPre, -gapY, zOffPre};
        vDes = {
            std::clamp(cb.vel.x, -1.4, 1.4),
            std::clamp(cb.vel.y + gapVelY, -5.55, -1.0),
            std::clamp(cb.vel.z, -1.4, 1.4)
        };
        pDes.z += std::clamp(0.80 * (pDes.z - world.robot().sideFK(side).handPos.z), -0.012, 0.012);
    } else {
        const double tau = std::clamp(matchWindow - dtEff, 0.0, matchWindow);
        hermiteInterpolate(pReady, vReady, pTarget, vMatch, matchWindow, tau, pDes, vDes);
        pDes.z += std::clamp(0.80 * (pDes.z - world.robot().sideFK(side).handPos.z), -0.012, 0.012);
    }

    world.robot().setPalmTarget(side, pDes, qDes, vDes, Vec3{0.0, 0.0, 0.0});
    lastCmdPalmPos_[side] = pDes;
    lastCmdPalmVel_[side] = vDes;
    world.robot().openHand(side);
}

void HandController::driveCatchCushion(int side, const CascadePlanner& planner, PhysicsWorld& world) {
    const HandScheduleState& h = planner.handState(side);
    const double t = world.simTime();
    const double tauRaw = std::max(0.0, t - h.catchActualTime);
    const double s = (side == 0) ? 1.0 : -1.0;

    // Wait softly at matched velocity until palm touches cube (or tauRaw >= 0.018 s)
    // so vertical gap closes at ~0.25 m/s instead of colliding into +55 m/s^2 braking!
    if (cushionTouchTime_[side] < 0.0) {
        bool touched = (tauRaw >= 0.032);
        if (!touched && h.holdingCube >= 0) {
            const auto& fk = world.robot().sideFK(side);
            const Vec3 cLoc = fk.handRot.transpose() * (world.cube(h.holdingCube).pos - fk.handPos);
            if (cLoc.y <= 0.001) touched = true;
            if (!touched) {
                for (const auto& cp : world.lastContacts()) {
                    if (cp.cubeId == h.holdingCube && cp.hand == side && cp.linkBodyId < 0) {
                        touched = true;
                        break;
                    }
                }
            }
        }
        if (touched) {
            cushionTouchTime_[side] = t;
            cushionP0_[side] = world.robot().sideFK(side).handPos;
            cushionV0_[side] = lastCmdPalmVel_[side];
            const double zOff = 0.0085;
            double cbZ = cushionP0_[side].z - zOff;
            if (h.holdingCube >= 0) cbZ = world.cube(h.holdingCube).pos.z;
            cushionEndZ_[side] = std::clamp(cbZ + zOff, 0.315, 0.388);
            cushionP0_[side].z = cushionEndZ_[side];
        } else {
            Vec3 pDes = cushionP0_[side] + cushionV0_[side] * tauRaw;
            Vec3 vDes = cushionV0_[side];
            if (h.holdingCube >= 0) {
                const CubeBody& cb = world.cube(h.holdingCube);
                const double zOff = 0.0085;
                const double targetZ = cb.pos.z + zOff;
                pDes.z = targetZ + std::clamp(1.40 * (targetZ - world.robot().sideFK(side).handPos.z), -0.012, 0.012);
                vDes.z = cb.vel.z;
            } else {
                pDes.z += std::clamp(0.80 * (pDes.z - world.robot().sideFK(side).handPos.z), -0.012, 0.012);
            }
            const Quat qPre = Quat::identity();
            world.robot().setPalmTarget(side, pDes, qPre, vDes, Vec3{0.0, 0.0, 0.0});
            lastCmdPalmPos_[side] = pDes;
            lastCmdPalmVel_[side] = vDes;
            auto openAngPre = RobotModel::openHandAngles();
            openAngPre[3] = -0.35; openAngPre[4] = -0.20; openAngPre[5] = 0.0;
            world.robot().setFingerTargets(side, openAngPre);
            return;
        }
    }

    const double touchLag = std::max(0.0, cushionTouchTime_[side] - h.catchActualTime);
    const double remBudget = std::max(0.092, 0.122 - 0.65 * touchLag);
    const double tau = std::max(0.0, t - cushionTouchTime_[side]);
    const Vec3 p0 = cushionP0_[side];
    const Vec3 v0 = cushionV0_[side];
    Vec3 pEnd = CascadePlanner::nominalCushionPos(side);
    const double nomEndX = pEnd.x;
    const double extraDur = std::max(0.0, (p0.y - pEnd.y) - 0.295) / 4.0;
    const double dY = std::max(0.05, p0.y - pEnd.y);
    const bool fastDownY = (v0.y <= -3.5);
    const double tNoOvershootY = 2.35 * dY / std::max(1.5, -v0.y);
    const double durY = fastDownY
        ? std::min({0.168, remBudget + extraDur, std::max(0.075, tNoOvershootY)})
        : std::min(0.168, remBudget + extraDur);
    cushionDurY_[side] = durY;
    const double scoopDurXZ = std::min(durY, std::max(0.065, remBudget - 0.004));
    const bool movingOutward = (v0.x * s > 0.10);
    const double absorbFrac = movingOutward ? 0.30 : 0.18;
    const double absorbDx = std::clamp(absorbFrac * v0.x * scoopDurXZ, -0.018, 0.018);
    const double pCenter = p0.x + absorbDx;
    const double kMaxPull = movingOutward
        ? (fastDownY ? 0.006 : 0.009)
        : (fastDownY ? 0.010 : 0.013);
    pEnd.x = std::clamp(pEnd.x, pCenter - kMaxPull, pCenter + kMaxPull);
    pEnd.x = std::clamp(pEnd.x, nomEndX - 0.075, nomEndX + 0.075);
    if (movingOutward) {
        const double xFloor = p0.x + 0.12 * v0.x * scoopDurXZ;
        if ((pEnd.x - xFloor) * s < 0.0) {
            pEnd.x = std::clamp(xFloor, nomEndX - 0.078, nomEndX + 0.078);
        }
    }
    pEnd.z = cushionEndZ_[side];

    Vec3 pDes = pEnd;
    Vec3 vDes{0.0, 0.0, 0.0};
    if (!fastDownY && tau < durY) {
        hermiteInterpolate(p0, v0, pEnd, Vec3{0.0, 0.0, 0.0}, durY, tau, pDes, vDes);
    }

    // Minimum-jerk quintic on X, Z (and Y when catching fast downward motion)
    auto quintic1D = [](double qp0, double qv0, double qp1, double T, double tt, double& outP, double& outV) {
        if (tt >= T) {
            outP = qp1;
            outV = 0.0;
            return;
        }
        const double u = std::clamp(tt / T, 0.0, 1.0);
        const double dp = qp1 - qp0;
        const double c3 = 10.0 * dp - 6.0 * qv0 * T;
        const double c4 = -15.0 * dp + 8.0 * qv0 * T;
        const double c5 = 6.0 * dp - 3.0 * qv0 * T;
        const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
        outP = qp0 + qv0 * (u * T) + c3 * u3 + c4 * u4 + c5 * u5;
        outV = qv0 + (3.0 * c3 * u2 + 4.0 * c4 * u3 + 5.0 * c5 * u4) / T;
    };
    quintic1D(p0.x, v0.x, pEnd.x, scoopDurXZ, tau, pDes.x, vDes.x);
    if (fastDownY) {
        quintic1D(p0.y, v0.y, pEnd.y, durY, tau, pDes.y, vDes.y);
    }
    quintic1D(p0.z, v0.z, pEnd.z, scoopDurXZ, tau, pDes.z, vDes.z);

    bool seatedOnPalm = (tau >= 0.060);

    bool needBackCup = false;
    bool needFrontCup = false;
    bool needSideCup = false;
    if (h.holdingCube >= 0) {
        const auto& fk = world.robot().sideFK(side);
        const CubeBody& cb = world.cube(h.holdingCube);
        const Vec3 cLoc = fk.handRot.transpose() * (cb.pos - fk.handPos);
        if (cLoc.z < -0.016 || (tau >= 0.035 && cLoc.z < -0.008 && cb.omega.x < -3.0)) needBackCup = true;
        else if (tau >= 0.015 && cLoc.z > -0.0055 && cb.omega.x > 1.5) needFrontCup = true;
        if (tau >= 0.025 && (cLoc.x * s < -0.007 || (cLoc.x * s < -0.002 && cb.omega.z * s > 2.5))) {
            needSideCup = true;
        }
    }
    const double uPitch = std::clamp((tau - 0.006) / std::max(0.05, scoopDurXZ - 0.010), 0.0, 1.0);
    const double backCup = needBackCup ? (+0.045 * std::sin(kPi * uPitch))
                         : (needFrontCup ? (-0.030 * std::sin(kPi * uPitch)) : 0.0);
    const double sideCup = needSideCup ? (-0.035 * std::sin(kPi * uPitch)) : 0.0;
    const Quat qCushionDes = (axisAngleToQuat(Vec3{0.0, 0.0, s}, sideCup) *
                              axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, backCup)).normalized();

    double cmdZ = pDes.z;
    if (h.holdingCube >= 0 && tau >= 0.030) {
        const auto& fkZ = world.robot().sideFK(side);
        const CubeBody& cbZ = world.cube(h.holdingCube);
        const Vec3 cLocZ = fkZ.handRot.transpose() * (cbZ.pos - fkZ.handPos);
        if (cLocZ.z < -0.014) {
            const double targetZ = std::clamp(cbZ.pos.z + 0.005, 0.318, 0.388);
            const double stepZ = std::clamp(targetZ - cushionEndZ_[side], -0.32 * PhysicsWorld::kDt, 0.32 * PhysicsWorld::kDt);
            cushionEndZ_[side] += stepZ;
            cmdZ = cushionEndZ_[side];
            vDes.z = stepZ / PhysicsWorld::kDt;
        }
    }
    const double zLeadGain = 1.40 * std::clamp(1.0 - tau / std::max(0.05, scoopDurXZ), 0.0, 1.0);
    const Vec3 pCmd{
        pDes.x,
        pDes.y,
        cmdZ + std::clamp(zLeadGain * (cmdZ - world.robot().sideFK(side).handPos.z), -0.012, 0.012)
    };
    world.robot().setPalmTarget(side, pCmd, qCushionDes, vDes, Vec3{0.0, 0.0, 0.0});
    lastCmdPalmPos_[side] = Vec3{pDes.x, pDes.y, cmdZ};
    lastCmdPalmVel_[side] = vDes;

    if (!seatedOnPalm) {
        auto openAng = RobotModel::openHandAngles();
        openAng[0] = -0.60; openAng[1] = -0.30; openAng[2] = 0.0;
        openAng[3] = -0.35; openAng[4] = -0.20; openAng[5] = 0.0;
        world.robot().setFingerTargets(side, openAng);
    } else {
        const double uGrip = std::clamp((tau - 0.065) / 0.045, 0.0, 1.0);
        double cLocXG = 0.0;
        double cLocYG = 0.0;
        double wNormG = 0.0;
        double yawG = 0.0;
        if (h.holdingCube >= 0) {
            const auto& fkG = world.robot().sideFK(side);
            const CubeBody& cbG = world.cube(h.holdingCube);
            const Mat3 rCG = fkG.handRot.transpose() * quatToMat3(cbG.quat);
            const Vec3 cLocG = fkG.handRot.transpose() * (cbG.pos - fkG.handPos);
            cLocXG = cLocG.x;
            cLocYG = cLocG.y;
            wNormG = cbG.omega.norm();
            yawG = std::abs(nearestYawMod90(rCG));
        }
        double ps = 0.38 + 0.22 * uGrip;
        bool openMR = (wNormG > 2.0 || cLocYG > 0.0032 || yawG > 0.12);
        auto openAng = RobotModel::openHandAngles();
        openAng[0] = -0.60; openAng[1] = -0.30; openAng[2] = 0.0;
        openAng[3] = -0.35; openAng[4] = -0.20; openAng[5] = 0.0;
        if (openMR) {
            auto grip = openAng;
            grip[7] = -0.75; grip[9] = -0.75;
            world.robot().setFingerTargets(side, grip);
        } else {
            auto grip = RobotModel::gripBaseAngles(ps);
            if (cLocXG * s > 0.006) {
                for (int k = 0; k < 3; ++k) grip[k] = openAng[k];
            }
            grip[3] = -0.35; grip[4] = -0.20; grip[5] = 0.0;
            const double mrAng = 0.54 + 0.175 * uGrip;
            grip[7] = mrAng;
            grip[9] = mrAng;
            world.robot().setFingerTargets(side, grip);
        }
    }
}

void HandController::driveFingerTurn(int side, const CascadePlanner& planner, PhysicsWorld& world) {
    const HandScheduleState& h = planner.handState(side);
    const double tDwell = std::max(0.0, world.simTime() - h.dwellStartTime);
    const double s = (side == 0) ? 1.0 : -1.0;

    Vec3 pPalmDes = CascadePlanner::nominalCushionPos(side);
    if (h.cushionEndHandPos.z > 0.1) {
        pPalmDes.x = std::clamp(h.cushionEndHandPos.x, pPalmDes.x - 0.08, pPalmDes.x + 0.08);
        pPalmDes.z = std::clamp(h.cushionEndHandPos.z, 0.318, 0.392);
    }
    double yCush = pPalmDes.y;
    double vyCush = 0.0;
    const double tauCush = (cushionTouchTime_[side] >= 0.0) ? (world.simTime() - cushionTouchTime_[side]) : 1.0;
    const bool cushionActiveY = (cushionTouchTime_[side] >= 0.0 && tauCush < cushionDurY_[side]);
    if (cushionActiveY) {
        const double T = std::max(0.05, cushionDurY_[side]);
        const double u = std::clamp(tauCush / T, 0.0, 1.0);
        const double qp0 = cushionP0_[side].y;
        const double qv0 = cushionV0_[side].y;
        const double dp = pPalmDes.y - qp0;
        const double c3 = 10.0 * dp - 6.0 * qv0 * T;
        const double c4 = -15.0 * dp + 8.0 * qv0 * T;
        const double c5 = 6.0 * dp - 3.0 * qv0 * T;
        const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
        yCush = qp0 + qv0 * (u * T) + c3 * u3 + c4 * u4 + c5 * u5;
        vyCush = qv0 + (3.0 * c3 * u2 + 4.0 * c4 * u3 + 5.0 * c5 * u4) / T;
    }
    pPalmDes.y = yCush;

    // Subphase 4c / PostTurnSettle: [0.46, 0.56] s (or once a turn has committed!)
    // Smoothly uncup to Quat::identity() and relax fingers to a light 0.25 cradle
    // so gravity seats the cube completely flat on the palm before Throw starts.
    if (!h.turnCommitted) {
        prevTurnCommitted_[side] = false;
    } else if (!prevTurnCommitted_[side]) {
        prevTurnCommitted_[side] = true;
        commitPalmQuat_[side] = world.robot().sideFK(side).handQuat;
    }

    const bool stageBFailed = (stageBStartDwell_[side] >= 0.0 &&
        (tDwell - stageBStartDwell_[side]) >= 0.035 &&
        tDwell >= 0.495 &&
        h.holdingCube >= 0 &&
        std::abs(world.cube(h.holdingCube).mechanics.theta()) < 0.30);
    const double activeDeadline = (stageBStartDwell_[side] >= 0.0) ? 0.550 : 0.535;
    const bool turnWindowDone = stageBFailed ||
        (slipBailLatched_[side] && tDwell >= CascadePlanner::kTurnEnd) ||
        (tDwell >= ((h.turnActive && !h.turnCommitted) ? activeDeadline : CascadePlanner::kTurnEnd));
    const bool inPostTurnSettle = turnWindowDone || (h.turnActive && h.turnCommitted);
    if (inPostTurnSettle) {
        if (settleStartDwell_[side] < 0.0) {
            settleStartDwell_[side] = tDwell;
            settleStartX_[side] = (lastCmdPalmPos_[side].y > 0.1) ? lastCmdPalmPos_[side].x : pPalmDes.x;
        }
        const double dtSettle = std::max(0.0, tDwell - settleStartDwell_[side]);
        const double uUncup = std::clamp(dtSettle / 0.022, 0.0, 1.0);

        const Quat qStart = h.turnCommitted ? commitPalmQuat_[side] : Quat::identity();
        Quat qSettle = slerp(qStart, Quat::identity(), uUncup);

        Vec3 vHold{0.0, 0.0, 0.0};
        pPalmDes.x = settleStartX_[side];
        if (lastCmdPalmPos_[side].y > 0.1) {
            pPalmDes.z = lastCmdPalmPos_[side].z;
        }
        if (h.holdingCube >= 0) {
            const auto& fkS = world.robot().sideFK(side);
            const CubeBody& cbS = world.cube(h.holdingCube);
            const Vec3 cLocS = fkS.handRot.transpose() * (cbS.pos - fkS.handPos);
            const Vec3 nomCS = CascadePlanner::nominalCushionPos(side);
            const double uCtr = std::clamp(dtSettle / 0.025, 0.0, 1.0);
            const double dxLoc = cLocS.x;
            const double maxVx = (cLocS.y > 0.0035) ? 0.35 : 0.20;
            const double maxStepX = maxVx * PhysicsWorld::kDt;
            const double xDeadband = (cLocS.y > 0.0025) ? 0.0035 : 0.010;
            const double uFadeOut = std::clamp((0.545 - tDwell) / 0.025, 0.0, 1.0);
            const double uWin = uCtr * uFadeOut;
            const bool quietFinish = (tDwell >= 0.545);
            if (!quietFinish && std::abs(dxLoc) > xDeadband && std::abs(cbS.vel.x) < 0.18) {
                const double xLimS = 0.028;
                const double xGoal = std::clamp(cbS.pos.x, nomCS.x - xLimS, nomCS.x + xLimS);
                const double dxErr = xGoal - pPalmDes.x;
                pPalmDes.x += std::clamp(dxErr * uWin, -maxStepX, maxStepX);
                vHold.x = std::clamp(dxErr * 12.0 * uWin, -maxVx, maxVx);
                settleStartX_[side] = pPalmDes.x;
            }
            bool frontFingerS = false;
            bool mrTouchS = false;
            bool thumbTouchS = false;
            for (const auto& cp : world.lastContacts()) {
                if (cp.cubeId == h.holdingCube && cp.hand == side) {
                    if (cp.linkBodyId == 0) thumbTouchS = true;
                    else if (cp.linkBodyId >= 2) {
                        frontFingerS = true;
                        if (cp.linkBodyId == 4 || cp.linkBodyId == 6) mrTouchS = true;
                    }
                }
            }
            const Mat3 rCubeS = fkS.handRot.transpose() * quatToMat3(cbS.quat);
            const double palmAlignYS = std::max({std::abs(rCubeS.m[1][0]), std::abs(rCubeS.m[1][1]), std::abs(rCubeS.m[1][2])});
            const bool tiltedS = (palmAlignYS < 0.986);
            const bool frontProppedS = (frontFingerS && (cLocS.y > 0.0028 || tiltedS));
            const double zPosThreshS = frontProppedS ? -0.0015 : ((tDwell >= 0.515 && mrTouchS) ? -0.0030 : (tiltedS ? -0.0010 : 0.0045));
            if ((!quietFinish || mrTouchS) && (cLocS.z < -0.0110 || cLocS.z > zPosThreshS) && std::abs(cbS.vel.z) < 0.25) {
                const double zGoalOff = (cLocS.z > zPosThreshS) ? (frontProppedS ? 0.0030 : 0.0020) : 0.0040;
                const double zMaxS = (frontProppedS || mrTouchS || tiltedS) ? 0.400 : 0.388;
                const double zGoal = std::clamp(cbS.pos.z + zGoalOff, 0.318, zMaxS);
                const double dzErr = zGoal - pPalmDes.z;
                const int msPhaseS = static_cast<int>(std::round(dtSettle * 1000.0)) % 50;
                const double distZS = (dzErr >= 0.0) ? std::max(0.0, zMaxS - pPalmDes.z) : std::max(0.0, pPalmDes.z - 0.318);
                if (frontProppedS && dzErr > 0.0005 && msPhaseS < 24 && distZS > 0.0015) {
                    const double vPulse = std::min(0.28, std::sqrt(2.0 * 2.2 * distZS));
                    pPalmDes.z += vPulse * PhysicsWorld::kDt;
                    vHold.z = vPulse;
                } else if (!frontProppedS) {
                    const double maxVzZ = (cLocS.z < -0.013) ? 0.24 : 0.08;
                    const double effMaxVzZ = std::min(maxVzZ, std::sqrt(2.0 * 2.2 * distZS));
                    const double maxStepZZ = effMaxVzZ * PhysicsWorld::kDt;
                    pPalmDes.z += std::clamp(dzErr * uWin, -maxStepZZ, maxStepZZ);
                    vHold.z = std::clamp(dzErr * 8.0 * uWin, -effMaxVzZ, effMaxVzZ);
                }
            }
            if (cLocS.z < -0.012) {
                const double backGuard = std::clamp((-cLocS.z - 0.012) / 0.012, 0.0, 1.0) * 0.045;
                qSettle = (axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, backGuard) * qSettle).normalized();
            } else if (frontProppedS && cLocS.z > 0.002 && !quietFinish) {
                const double frontGuard = -std::clamp((cLocS.z - 0.001) / 0.010, 0.0, 1.0) * 0.075;
                qSettle = (axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, frontGuard) * qSettle).normalized();
            }
            if (thumbTouchS && cLocS.y > 0.0035 && cLocS.x * s >= 0.001 && !quietFinish) {
                qSettle = (axisAngleToQuat(Vec3{0.0, 0.0, s}, 0.045) * qSettle).normalized();
            }
        }

        world.robot().setPalmTarget(side, pPalmDes, qSettle, vHold, Vec3{0.0, 0.0, 0.0});
        lastCmdPalmPos_[side] = pPalmDes;
        lastCmdPalmVel_[side] = vHold;

        if (h.holdingCube >= 0) {
            const auto& fkS = world.robot().sideFK(side);
            const CubeBody& cbS = world.cube(h.holdingCube);
            const Vec3 cLocS = fkS.handRot.transpose() * (cbS.pos - fkS.handPos);
            const Mat3 rCubeS = fkS.handRot.transpose() * quatToMat3(cbS.quat);
            const double palmAlignYS = std::max({std::abs(rCubeS.m[1][0]), std::abs(rCubeS.m[1][1]), std::abs(rCubeS.m[1][2])});
            const bool tiltedS = (palmAlignYS < 0.986);
            const double wTiltS = std::hypot(cbS.omega.x, cbS.omega.z);
            if (cLocS.y > 0.0042 || tiltedS || (cLocS.y > 0.0030 && wTiltS > 1.70)) {
                holdOpenMR_[side] = true;
            } else if (holdOpenMR_[side] && !tiltedS && cLocS.y <= 0.0038 && wTiltS <= 1.25) {
                holdOpenMR_[side] = false;
            }
        }
        auto openAng = RobotModel::openHandAngles();
        double cLocSettleY = 0.0;
        bool tiltedSettle = false;
        if (h.holdingCube >= 0) {
            const auto& fkS = world.robot().sideFK(side);
            const CubeBody& cbS = world.cube(h.holdingCube);
            cLocSettleY = (fkS.handRot.transpose() * (cbS.pos - fkS.handPos)).y;
            const Mat3 rCubeS = fkS.handRot.transpose() * quatToMat3(cbS.quat);
            const double palmAlignYS = std::max({std::abs(rCubeS.m[1][0]), std::abs(rCubeS.m[1][1]), std::abs(rCubeS.m[1][2])});
            tiltedSettle = (palmAlignYS < 0.986);
        }
        auto grip = openAng;
        if (holdOpenMR_[side] || slipBailLatched_[side] || tiltedSettle) {
            grip[0] = -0.60; grip[1] = -0.30; grip[2] = 0.0;
            grip[3] = 0.85; grip[4] = -0.20; grip[5] = 0.0;
            grip[7] = -0.75;
            grip[9] = -0.75;
        } else {
            const double pinchStart = h.turnActive ? 0.86 : 0.56;
            const double uRelax = std::clamp(dtSettle / (h.turnCommitted ? 0.004 : 0.010), 0.0, 1.0);
            const double pinchEnd = (cLocSettleY > 0.0032 && (dtSettle < 0.024 || cLocSettleY > 0.0045)) ? 0.0 : 0.22;
            const double pinchScale = pinchStart * (1.0 - uRelax) + pinchEnd * uRelax;
            grip = RobotModel::gripBaseAngles(pinchScale);
            grip[3] = -0.35; grip[4] = -0.20; grip[5] = 0.0;
            for (int k = 6; k < RobotModel::kHandDofs; ++k) {
                grip[k] = openAng[k];
            }
            if (cLocSettleY > 0.0028 || (h.turnCommitted && cLocSettleY > 0.0042 && dtSettle < 0.030)) {
                grip[0] = -0.60; grip[1] = -0.30; grip[2] = 0.0;
            }
            grip[7] = -0.75;
            grip[9] = -0.75;
        }
        const double mrPushStart = (!h.turnActive || slipBailLatched_[side]) ? 0.0 : 0.008;
        if (h.holdingCube >= 0 && dtSettle >= mrPushStart && dtSettle < 0.062 && tDwell < 0.526 &&
            !holdOpenMR_[side] && !tiltedSettle && cLocSettleY <= 0.0040 &&
            std::abs(world.cube(h.holdingCube).mechanics.theta()) <= 0.025) {
            const auto& fkS = world.robot().sideFK(side);
            const CubeBody& cbS = world.cube(h.holdingCube);
            const Vec3 cLocS = fkS.handRot.transpose() * (cbS.pos - fkS.handPos);
            const double yawS = std::abs(nearestYawMod90(fkS.handRot.transpose() * quatToMat3(cbS.quat)));
            bool mrTouchPush = false;
            for (const auto& cp : world.lastContacts()) {
                if (cp.cubeId == h.holdingCube && cp.hand == side && (cp.linkBodyId == 4 || cp.linkBodyId == 6)) {
                    mrTouchPush = true;
                    break;
                }
            }
            if (cLocS.z > -0.0030 || yawS > 0.07 || std::abs(cbS.omega.y) > 0.40 || mrTouchPush) {
                const double mrPush = (tDwell < 0.514 && dtSettle < 0.050) ? 0.88 : 0.76;
                grip[0] = -0.60; grip[1] = -0.30; grip[2] = 0.0;
                grip[7] = mrPush; grip[8] = 1.92;
                grip[9] = mrPush; grip[10] = 1.92;
            }
        }
        world.robot().setFingerTargets(side, grip);
        return;
    }

    // Non-turning hold during [0.12, 0.46) s: gently glide to nominalCushionPos.x + inward-roll guard
    if (!h.turnActive || h.holdingCube < 0) {
        const bool waitTurnReplan = planner.isLikelyTurnCatch(side);
        const double kMoveStart = waitTurnReplan ? 0.215 : 0.130;
        const double kMoveDur = waitTurnReplan ? 0.235 : 0.300;
        const double uX = std::clamp((tDwell - kMoveStart) / kMoveDur, 0.0, 1.0);
        const double uX2 = uX * uX, uX3 = uX2 * uX, uX4 = uX3 * uX, uX5 = uX4 * uX;
        const double blendX = 10.0 * uX3 - 15.0 * uX4 + 6.0 * uX5;
        const double dBlendX = (tDwell > kMoveStart && uX < 1.0) ? ((30.0 * uX2 - 60.0 * uX3 + 30.0 * uX4) / kMoveDur) : 0.0;
        const double targetNomX = CascadePlanner::nominalCushionPos(side).x;
        const double dxMove = targetNomX - pPalmDes.x;
        pPalmDes.x += dxMove * blendX;
        Vec3 vHoldDes{dxMove * dBlendX, vyCush, 0.0};
        if (cushionActiveY && lastCmdPalmPos_[side].y > 0.1) {
            pPalmDes.x = lastCmdPalmPos_[side].x;
            vHoldDes.x = 0.0;
        }

        Quat qHold = Quat::identity();
        Vec3 cLocHold{0.0, 0.0, 0.0};
        if (h.holdingCube >= 0) {
            const auto& fkHold = world.robot().sideFK(side);
            const CubeBody& cbHold = world.cube(h.holdingCube);
            cLocHold = fkHold.handRot.transpose() * (cbHold.pos - fkHold.handPos);
            bool frontFingerH = false;
            for (const auto& cp : world.lastContacts()) {
                if (cp.cubeId == h.holdingCube && cp.hand == side && cp.linkBodyId == 0) {
                    lastThumbContactTime_[side] = world.simTime();
                } else if (cp.cubeId == h.holdingCube && cp.hand == side && cp.linkBodyId >= 2) {
                    frontFingerH = true;
                }
            }
            const bool hasThumbContact = (lastThumbContactTime_[side] >= 0.0 &&
                                          world.simTime() - lastThumbContactTime_[side] <= 0.025);
            const Vec3 vRelH = cbHold.vel - lastCmdPalmVel_[side];
            const bool thumbPropped = (hasThumbContact && holdOpenMR_[side] && cLocHold.y > 0.0030 &&
                                       cLocHold.x * s >= 0.004 && cLocHold.x * s <= 0.035 &&
                                       cbHold.omega.norm() < 2.60 && std::abs(cbHold.vel.x) < 0.25 && tDwell >= 0.130);
            const bool thumbTiltHelp = (hasThumbContact && holdOpenMR_[side] && cLocHold.y > 0.0032 &&
                                        cLocHold.x * s >= 0.001 && tDwell >= 0.130);
            const bool xSlidingOutH = (std::abs(cLocHold.x) > 0.010 && vRelH.x * cLocHold.x > 0.03 * 0.010);
            const bool xNeedTrackH = (std::abs(cLocHold.x) > 0.016 && (xSlidingOutH || std::abs(vRelH.x) > 0.06)) || xSlidingOutH;
            if (xNeedTrackH && tDwell >= 0.125 && std::abs(cbHold.vel.x) < 0.70) {
                const double xGoalRaw = cbHold.pos.x;
                const double xLimSmooth = 0.024 - 0.006 * std::clamp((tDwell - 0.130) / 0.250, 0.0, 1.0);
                const double xLimH = thumbPropped ? 0.018 : xLimSmooth;
                const double xMinH = targetNomX - xLimH;
                const double xMaxH = targetNomX + xLimH;
                const double xGoalH = std::clamp(xGoalRaw, xMinH, xMaxH);
                const double curCmdX = (lastCmdPalmPos_[side].y > 0.1) ? lastCmdPalmPos_[side].x : pPalmDes.x;
                const double dxErrH = xGoalH - curCmdX;
                const double maxVelH = thumbPropped
                    ? 0.18
                    : std::clamp(0.08 + 1.2 * std::abs(vRelH.x), 0.08, 0.34);
                const double distXH = (dxErrH >= 0.0) ? std::max(0.0, xMaxH - curCmdX) : std::max(0.0, curCmdX - xMinH);
                const double effMaxVelH = std::min(maxVelH, std::sqrt(2.0 * 2.2 * distXH));
                const double maxStepH = effMaxVelH * PhysicsWorld::kDt;
                pPalmDes.x = curCmdX + std::clamp(dxErrH, -maxStepH, maxStepH);
                const double vxFeed = dxErrH * 5.0 + 0.40 * vRelH.x;
                vHoldDes.x = std::clamp(vxFeed, -effMaxVelH, effMaxVelH);
            } else if (lastCmdPalmPos_[side].y > 0.1 && tDwell >= 0.125) {
                const double curCmdX = lastCmdPalmPos_[side].x;
                if (std::abs(cLocHold.x) <= 0.011 && cLocHold.y <= 0.0032 && std::abs(vRelH.x) <= 0.10 && std::abs(cbHold.vel.x) <= 0.15) {
                    const double maxBlendStep = 0.12 * PhysicsWorld::kDt;
                    const double nextX = curCmdX + std::clamp(pPalmDes.x - curCmdX, -maxBlendStep, maxBlendStep);
                    vHoldDes.x = std::clamp((nextX - curCmdX) / PhysicsWorld::kDt, -0.12, 0.12);
                    pPalmDes.x = nextX;
                } else {
                    pPalmDes.x = curCmdX;
                    vHoldDes.x = 0.0;
                }
            }
            const Mat3 rCubeHPos = fkHold.handRot.transpose() * quatToMat3(cbHold.quat);
            const double palmAlignYHPos = std::max({std::abs(rCubeHPos.m[1][0]), std::abs(rCubeHPos.m[1][1]), std::abs(rCubeHPos.m[1][2])});
            const bool tiltedHPos = (palmAlignYHPos < 0.986);
            const bool fwdSlidingH = (cLocHold.z > 0.012 && vRelH.z > 0.06) || (cLocHold.z > 0.018 && tDwell >= 0.125) ||
                                     (tiltedHPos && cLocHold.z > -0.0010 && tDwell >= 0.145);
            const bool frontProppedH = (tDwell >= 0.145) && frontFingerH && (cLocHold.z > -0.0010 && (cLocHold.y > 0.0028 || tiltedHPos));
            const bool backSlidingH = (cLocHold.z < -0.012 && vRelH.z < -0.020) || (cLocHold.z < -0.016 && tDwell >= 0.135);
            const bool fwdDriftH = fwdSlidingH || frontProppedH;
            if ((backSlidingH || fwdDriftH) && tDwell >= 0.125 && std::abs(cbHold.vel.z) < 1.15) {
                const double zGoalOffH = backSlidingH ? 0.0030 : ((tiltedHPos || frontProppedH) ? 0.0030 : -0.0015);
                const double zMaxH = (tiltedHPos || frontProppedH || (cLocHold.z > 0.015 && vRelH.z > 0.18)) ? 0.400 : 0.388;
                const double zGoalH = std::clamp(cbHold.pos.z + zGoalOffH, 0.318, zMaxH);
                const double curCmdZ = (lastCmdPalmPos_[side].y > 0.1) ? lastCmdPalmPos_[side].z : pPalmDes.z;
                const double dzErrH = zGoalH - curCmdZ;
                const int msPhaseH = static_cast<int>(std::round(tDwell * 1000.0)) % 50;
                const double distZH = (dzErrH >= 0.0) ? std::max(0.0, zMaxH - curCmdZ) : std::max(0.0, curCmdZ - 0.318);
                if (frontProppedH && !backSlidingH && !fwdSlidingH) {
                    if (dzErrH > 0.0005 && msPhaseH < 24 && std::abs(vRelH.z) < 0.18 && distZH > 0.0015) {
                        const double vPulse = std::min(0.28, std::sqrt(2.0 * 2.2 * distZH));
                        pPalmDes.z = curCmdZ + vPulse * PhysicsWorld::kDt;
                        vHoldDes.z = vPulse;
                    } else {
                        pPalmDes.z = curCmdZ;
                        vHoldDes.z = 0.0;
                    }
                } else {
                    const double maxVelZH = backSlidingH
                        ? std::clamp(-vRelH.z * 1.2 + 0.06, 0.06, 0.42)
                        : std::clamp(vRelH.z * 1.2 + 0.08, 0.10, 0.36);
                    const double effMaxVelZH = std::min(maxVelZH, std::sqrt(2.0 * 2.2 * distZH));
                    const double maxStepZH = effMaxVelZH * PhysicsWorld::kDt;
                    pPalmDes.z = curCmdZ + std::clamp(dzErrH, -maxStepZH, maxStepZH);
                    const double vzFeed = dzErrH * 4.0 + 0.40 * vRelH.z;
                    vHoldDes.z = std::clamp(vzFeed, -effMaxVelZH, effMaxVelZH);
                }
            } else if (lastCmdPalmPos_[side].y > 0.1 && tDwell >= 0.125) {
                pPalmDes.z = lastCmdPalmPos_[side].z;
                vHoldDes.z = 0.0;
            }
            if (tDwell < 0.455) {
                const double errIn = std::max(0.0, -cLocHold.x * s - 0.003);
                const double velIn = std::max(0.0, cbHold.omega.z * s - 0.8);
                const double magOut = std::clamp(4.0 * errIn + 0.008 * velIn, 0.0, 0.05);
                const double magIn = (thumbTiltHelp && magOut < 1e-4) ? 0.070 : 0.0;
                const double angS = -magOut + magIn;
                const double errZ = std::max(0.0, -cLocHold.z - 0.009);
                const double velZ = (cLocHold.z < -0.005) ? std::max(0.0, -cbHold.omega.x - 1.0) : 0.0;
                const double errFZ = std::max(0.0, cLocHold.z - (frontProppedH ? 0.0015 : 0.011));
                const double velFZ = (cLocHold.z > 0.006) ? std::max(0.0, cbHold.omega.x - 1.5) : 0.0;
                const double maxFrontTilt = frontProppedH ? 0.075 : 0.045;
                const double magZ = std::clamp(4.0 * errZ + 0.008 * velZ, 0.0, 0.05)
                                  - std::clamp(6.0 * errFZ + 0.007 * velFZ, 0.0, maxFrontTilt);
                const double fade = std::clamp((0.455 - tDwell) / 0.045, 0.0, 1.0);
                if ((std::abs(angS) + std::abs(magZ)) * fade > 1e-4) {
                    qHold = (axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, magZ * fade) *
                             axisAngleToQuat(Vec3{0.0, 0.0, s}, angS * fade)).normalized();
                }
            }
        }
        world.robot().setPalmTarget(side, pPalmDes, qHold, vHoldDes, Vec3{0.0, 0.0, 0.0});
        lastCmdPalmPos_[side] = pPalmDes;
        lastCmdPalmVel_[side] = vHoldDes;
        if (h.holdingCube >= 0 && tDwell >= 0.135) {
            const auto& fkHold = world.robot().sideFK(side);
            const CubeBody& cbHold = world.cube(h.holdingCube);
            const Mat3 rCubeH = fkHold.handRot.transpose() * quatToMat3(cbHold.quat);
            const double palmAlignYH = std::max({std::abs(rCubeH.m[1][0]), std::abs(rCubeH.m[1][1]), std::abs(rCubeH.m[1][2])});
            const bool tiltedH = (palmAlignYH < 0.986);
            const double wHold = cbHold.omega.norm();
            if (cLocHold.y > 0.0038 || tiltedH || (cLocHold.y > 0.0026 && wHold > 1.70)) {
                holdOpenMR_[side] = true;
            } else if (holdOpenMR_[side] && !tiltedH && cLocHold.y <= 0.0028 && wHold <= 1.25) {
                holdOpenMR_[side] = false;
            }
        }
        const bool relaxForDetent = (h.holdingCube >= 0 &&
            std::abs(world.cube(h.holdingCube).mechanics.theta()) > 0.015);
        double yawHold = 0.0;
        bool tiltedHoldGrip = false;
        if (h.holdingCube >= 0) {
            const Mat3 rCubeH = world.robot().sideFK(side).handRot.transpose() *
                                quatToMat3(world.cube(h.holdingCube).quat);
            yawHold = std::abs(nearestYawMod90(rCubeH));
            const double palmAlignYH = std::max({std::abs(rCubeH.m[1][0]), std::abs(rCubeH.m[1][1]), std::abs(rCubeH.m[1][2])});
            tiltedHoldGrip = (palmAlignYH < 0.986);
        }
        auto openAng = RobotModel::openHandAngles();
        if (relaxForDetent || holdOpenMR_[side] || cushionActiveY || tiltedHoldGrip) {
            auto grip = openAng;
            grip[0] = -0.60; grip[1] = -0.30; grip[2] = 0.0;
            grip[3] = (tiltedHoldGrip || holdOpenMR_[side]) ? 0.85 : -0.35;
            grip[4] = -0.20; grip[5] = 0.0;
            grip[7] = -0.75; grip[8] = 0.05;
            grip[9] = -0.75; grip[10] = 0.05;
            world.robot().setFingerTargets(side, grip);
        } else {
            const double psHold = (cLocHold.y > 0.0028) ? 0.0 : 0.56;
            auto grip = RobotModel::gripBaseAngles(psHold);
            if (cLocHold.y > 0.0028) {
                grip[0] = -0.60; grip[1] = -0.30; grip[2] = 0.0;
            }
            grip[3] = -0.35; grip[4] = -0.20; grip[5] = 0.0;
            const bool keepMROpen = (cLocHold.y > 0.0028 || yawHold > 0.12);
            const double mrAng = keepMROpen
                ? -0.75
                : ((cLocHold.z > -0.0015 && std::abs(cLocHold.x) <= 0.008) ? 0.78 : 0.694);
            const double mrPip = keepMROpen ? 0.05 : grip[8];
            grip[7] = mrAng;
            grip[8] = mrPip;
            grip[9] = mrAng;
            grip[10] = mrPip;
            world.robot().setFingerTargets(side, grip);
        }
        return;
    }

    // Active Physical Finger Turn during [0.12, 0.56) s
    const double tau = std::max(0.0, tDwell - h.turnStartDwellOffset);
    const auto& fk = world.robot().sideFK(side);
    const CubeBody& cb = world.cube(h.holdingCube);
    const Mat3 rCubeInHand = fk.handRot.transpose() * quatToMat3(cb.quat);
    const Mat3 rNear = nearestAxisAlignedMat3(rCubeInHand);
    const Mat3 rTilt = rCubeInHand * rNear.transpose();
    const Vec3 cLocRaw = fk.handRot.transpose() * (cb.pos - fk.handPos);
    const Vec3 cLoc{
        std::clamp(cLocRaw.x, -0.025, 0.025),
        std::clamp(cLocRaw.y, -0.008, 0.015),
        std::clamp(cLocRaw.z, -0.025, 0.025)
    };

    const auto& task = planner.cubeTask(h.holdingCube);
    const int intendedAx = !task.qtmQueue.empty() ? static_cast<int>(moveAxis(task.qtmQueue.front())) : -1;
    const double curTheta = (cb.mechanics.activeAxis() == intendedAx) ? std::abs(cb.mechanics.theta()) : 0.0;
    const bool wrongAxSlip = (cb.mechanics.activeAxis() >= 0 && cb.mechanics.activeAxis() != intendedAx &&
                              std::abs(cb.mechanics.theta()) > 0.068 && curTheta < 0.20);
    const bool preStageB = (stageBStartDwell_[side] < 0.0);
    const bool stageBSafeAbort = !preStageB &&
                                 ((tau >= 0.055 && ((curTheta < 0.72 && cLocRaw.y > 0.0075) || cLocRaw.y > 0.015)) ||
                                  (curTheta < 0.62 && cb.omega.norm() > 7.5) ||
                                  (curTheta < 0.72 && cb.omega.norm() > 11.0) ||
                                  (cb.omega.norm() > 16.0));
    const bool slipBail = slipBailLatched_[side] ||
                          stageBSafeAbort ||
                          (preStageB && tau >= 0.060 && curTheta < 0.35 && cb.omega.norm() > 6.2) ||
                          (preStageB && tau >= 0.055 && curTheta < 0.58 &&
                           (cb.omega.norm() > 7.5 || cLocRaw.x * s > 0.018 || cLocRaw.y > 0.012)) ||
                          (preStageB && tau >= 0.175 && curTheta < 0.45 && cLocRaw.y > 0.0072) ||
                          (preStageB && tau >= 0.240 && curTheta < 0.15) ||
                          (preStageB && tau >= 0.070 && wrongAxSlip);
    if (slipBail) {
        if (!slipBailLatched_[side]) {
            slipBailLatched_[side] = true;
            slipBailStartDwell_[side] = tDwell;
            slipBailStartX_[side] = (lastCmdPalmPos_[side].y > 0.1) ? lastCmdPalmPos_[side].x : pPalmDes.x;
        }
        pPalmDes.x = slipBailStartX_[side];
        Vec3 vBailDes{0.0, vyCush, 0.0};
        const Vec3 nomCB = CascadePlanner::nominalCushionPos(side);
        if (std::abs(cLocRaw.x) > 0.012) {
            const double xGoalB = std::clamp(cb.pos.x, nomCB.x - 0.055, nomCB.x + 0.055);
            const double dxErrB = xGoalB - slipBailStartX_[side];
            const double maxStepB = 0.32 * PhysicsWorld::kDt;
            pPalmDes.x = slipBailStartX_[side] + std::clamp(dxErrB, -maxStepB, maxStepB);
            vBailDes.x = std::clamp(dxErrB * 6.0, -0.32, 0.32);
            slipBailStartX_[side] = pPalmDes.x;
        }
        if (cLocRaw.z < -0.013 && tDwell < 0.525) {
            const double curZB = (lastCmdPalmPos_[side].y > 0.1) ? lastCmdPalmPos_[side].z : pPalmDes.z;
            const double zAnchorB = (h.cushionEndHandPos.z > 0.1) ? h.cushionEndHandPos.z : pPalmDes.z;
            const double zGoalB = std::clamp(cb.pos.z + 0.004, std::max(0.335, zAnchorB - 0.006), std::min(0.388, zAnchorB + 0.006));
            const double dzErrB = zGoalB - curZB;
            const double maxStepZB = 0.35 * PhysicsWorld::kDt;
            pPalmDes.z = curZB + std::clamp(dzErrB, -maxStepZB, maxStepZB);
            vBailDes.z = std::clamp(dzErrB * 6.0, -0.35, 0.35);
        } else if (lastCmdPalmPos_[side].y > 0.1) {
            pPalmDes.z = lastCmdPalmPos_[side].z;
        }
        world.robot().setPalmTarget(side, pPalmDes, Quat::identity(), vBailDes, Vec3{0.0, 0.0, 0.0});
        lastCmdPalmPos_[side] = pPalmDes;
        lastCmdPalmVel_[side] = vBailDes;
        const bool dampYaw = (cb.omega.norm() > 0.45 && cLocRaw.y <= 0.003 && std::abs(cb.mechanics.theta()) <= 0.14);
        const double yawRelBail = std::abs(nearestYawMod90(rCubeInHand));
        const bool squareUpBail = (tDwell < 0.445 && cLocRaw.y <= 0.0025 && cb.omega.norm() <= 1.8 &&
                                   std::abs(cb.mechanics.theta()) <= 0.020 &&
                                   (cLocRaw.z > -0.0035 || yawRelBail > 0.07));
        auto grip = RobotModel::gripBaseAngles(squareUpBail ? 0.0 : (dampYaw ? 0.45 : 0.06));
        auto openAng = RobotModel::openHandAngles();
        if (squareUpBail) {
            for (int k = 0; k < 3; ++k) grip[k] = openAng[k];
        }
        grip[3] = -0.35; grip[4] = -0.20; grip[5] = 0.0;
        if (squareUpBail) {
            grip[7] = 0.73; grip[8] = 1.90;
            grip[9] = 0.73; grip[10] = 1.90;
        } else {
            for (int k = 6; k < RobotModel::kHandDofs; ++k) grip[k] = openAng[k];
            grip[7] = -0.75; grip[9] = -0.75;
        }
        world.robot().setFingerTargets(side, grip);
        return;
    }

    const double dxTurn = std::clamp(CascadePlanner::nominalCushionPos(side).x - pPalmDes.x, -0.024, 0.024);
    const double uGl = std::clamp((tau - 0.125) / 0.240, 0.0, 1.0);
    const double uGl2 = uGl * uGl, uGl3 = uGl2 * uGl, uGl4 = uGl3 * uGl, uGl5 = uGl4 * uGl;
    const double bGl = 10.0 * uGl3 - 15.0 * uGl4 + 6.0 * uGl5;
    const double dGl = (tau > 0.125 && uGl < 1.0) ? ((30.0 * uGl2 - 60.0 * uGl3 + 30.0 * uGl4) / 0.240) : 0.0;
    pPalmDes.x += dxTurn * bGl;
    const Vec3 vTurnDes{dxTurn * dGl, vyCush, 0.0};

    const Quat cupBase = (axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, 0.12) *
                          axisAngleToQuat(Vec3{0.0, 0.0, s}, 0.12)).normalized();
    const double yawCup = (curTheta >= 0.06) ? 0.14 * std::clamp((curTheta - 0.06) / 0.25, 0.0, 1.0) : 0.0;
    const Quat cupFull = (axisAngleToQuat(Vec3{0.0, s, 0.0}, yawCup) * cupBase).normalized();

    const double cupLag = (cushionTouchTime_[side] >= 0.0)
        ? std::max(0.0, (cushionTouchTime_[side] + cushionDurY_[side]) - (h.dwellStartTime + h.turnStartDwellOffset))
        : 0.0;
    const Quat qCmd = (stageBStartDwell_[side] < 0.0)
        ? slerp(Quat::identity(), cupFull, std::clamp((tau - cupLag + 0.001) / 0.110, 0.0, 1.0))
        : slerp(cupFull, Quat::identity(), std::clamp((tDwell - stageBStartDwell_[side]) / 0.110, 0.0, 1.0));

    world.robot().setPalmTarget(side, pPalmDes, qCmd, vTurnDes, Vec3{0.0, 0.0, 0.0});
    lastCmdPalmPos_[side] = pPalmDes;
    lastCmdPalmVel_[side] = vTurnDes;

    // Base grip for thumb/middle/ring with closed-loop cLoc tracking
    const double ps = std::clamp(0.89 - 30.0 * (cLoc.x * s), 0.72, 1.08);
    auto grip = RobotModel::gripBaseAngles(ps);
    const double uThumb = std::clamp((tau + 0.001) / 0.026, 0.0, 1.0);
    grip[1] = grip[1] * (1.0 - uThumb) + (-0.11) * uThumb;
    const double mrTarget = std::clamp(0.708 - 25.0 * cLoc.z, 0.25, 0.79);
    grip[7] = mrTarget;
    grip[9] = mrTarget;
    world.robot().setFingerTargets(side, grip);

    constexpr double kStepInDur = 0.026;
    if (tau < kStepInDur) {
        const double a = (tau + 0.001) / kStepInDur;
        Vec3 tipGoal{s * (-0.020), 0.0195, 0.0355};
        if (curTheta >= 0.35) {
            const double ang0 = std::max(0.0, curTheta - 0.18);
            const double c0 = std::cos(ang0), sn0 = std::sin(ang0);
            tipGoal = Vec3{(-0.015 * c0 + 0.0315 * sn0) * s, 0.0215, 0.015 * sn0 + 0.0315 * c0};
        }
        const Vec3 tipHand = cLoc + rTilt * Vec3{
            tipGoal.x * a + (s * (-0.020)) * (1.0 - a),
            0.041 + (tipGoal.y - 0.041) * a,
            0.058 + (tipGoal.z - 0.058) * a
        };
        const Vec3 tipVel = rTilt * Vec3{0.12 * s, -0.32, -0.28};
        world.robot().setIndexTipTarget(side, tipHand, tipVel);
        return;
    }

    const double tauS = tau - kStepInDur;
    constexpr double kPreSweepDur = 0.024;
    constexpr double kSweepDur2a = 0.200;
    constexpr double kStageBMinTau = 0.165;

    if (stageBStartDwell_[side] < 0.0 && tDwell <= 0.485 &&
        ((tauS >= 0.045 && curTheta >= 0.75 && cb.mechanics.thetaDot() == 0.0) ||
         (tauS >= 0.075 && curTheta >= 0.92) ||
         (tauS >= kStageBMinTau && curTheta >= 0.88) ||
         (tauS >= 0.220 && curTheta >= 0.90) ||
         (tauS >= 0.262 && curTheta >= 0.80))) {
        stageBStartDwell_[side] = tDwell;
    }

    Vec3 tipAligned{0.0, 0.0, 0.0};
    Vec3 velAligned{0.0, 0.0, 0.0};
    if (stageBStartDwell_[side] < 0.0) {
        if (tauS < kPreSweepDur) {
            const double u = std::clamp((tauS + 0.001) / kPreSweepDur, 0.0, 1.0);
            tipAligned = Vec3{(-0.020 + 0.014 * u) * s, 0.0195, 0.0355 - 0.0015 * u};
            velAligned = Vec3{0.32 * s, -0.045, 0.0};
        } else {
            const double u = std::clamp((tauS - kPreSweepDur + 0.001) / kSweepDur2a, 0.0, 1.0);
            const double ang = std::min({kHalfPi + 0.55,
                                         curTheta + 1.15,
                                         std::max(0.18 + u * 1.75, curTheta + 0.25)});
            const double c = std::cos(ang), sn = std::sin(ang);
            const double r = 0.0315 - 0.0008 * std::max(0.0, (ang - 0.85) / 0.8);
            tipAligned = Vec3{(-0.015 * c + r * sn) * s,
                              0.0195 + 0.004 * std::min(1.0, ang / kHalfPi),
                              0.015 * sn + r * c};
            velAligned = Vec3{0.26 * s, -0.040, 0.0};
        }
    } else {
        const double dtB = tDwell - stageBStartDwell_[side];
        const Vec3 idxTipLoc = fk.handRot.transpose() * (fk.fingerCapsules[3].segB - fk.handPos);
        const bool idxClearedTop = (idxTipLoc.y >= cLoc.y + 0.056);
        if (curTheta >= 1.15) {
            tipAligned = Vec3{0.028 * s, 0.050, 0.052};
            velAligned = Vec3{0.0, 0.0, 0.4};
        } else if (dtB < 0.014 || (!idxClearedTop && dtB < 0.044)) {
            tipAligned = Vec3{0.026 * s, 0.070, 0.042};
            velAligned = Vec3{0.20 * s, 0.95, 0.25};
        } else if (dtB < 0.050) {
            tipAligned = Vec3{-0.018 * s, 0.070, 0.058};
            velAligned = Vec3{-0.45 * s, 0.0, 0.35};
        } else if (dtB < 0.058) {
            tipAligned = Vec3{-0.038 * s, 0.048, 0.060};
            velAligned = Vec3{-0.35 * s, -0.15, 0.0};
        } else if (dtB < 0.068) {
            tipAligned = Vec3{-0.038 * s, 0.022, 0.060};
            velAligned = Vec3{-0.15 * s, -0.35, 0.0};
        } else if (dtB < 0.078) {
            tipAligned = Vec3{-0.036 * s, 0.020, 0.036};
            velAligned = Vec3{0.0, 0.0, -0.30};
        } else {
            const double u = std::clamp((dtB - 0.078) / 0.044, 0.0, 1.0);
            const double uExtra = (dtB > 0.122) ? std::clamp((dtB - 0.122) / 0.030, 0.0, 1.0) : 0.0;
            const double xRelEnd = std::clamp(0.025 - cLoc.x * s, 0.015, 0.027);
            const double xRel = -0.036 + (xRelEnd + 0.036) * u + 0.006 * uExtra;
            tipAligned = Vec3{xRel * s, 0.021, 0.036 - 0.003 * u - 0.003 * uExtra};
            velAligned = Vec3{0.48 * s, -0.04, -0.02};
        }
    }
    world.robot().setIndexTipTarget(side, cLoc + rTilt * tipAligned, rTilt * velAligned);
}

void HandController::driveThrow(int side, const CascadePlanner& planner, PhysicsWorld& world) {
    const HandScheduleState& h = planner.handState(side);
    const double tDwell = world.simTime() - h.dwellStartTime;
    const double tau = std::max(0.0, tDwell - h.throwStartDwellOffset);

    if (!h.palmDetached) {
        const double relOff = CascadePlanner::palmDetachOffset(h.turnCommitted);
        const double kTAccel = std::max(0.080, relOff - h.throwStartDwellOffset);

        constexpr double kRotDelay = 0.040;
        const double tauR = std::max(0.0, tau - kRotDelay);
        const double tRotAvail = std::max(0.030, kTAccel - kRotDelay);
        const double kTRamp = std::min(0.060, 0.40 * tRotAvail);

        const double omegaMag = h.omegaTarget.norm();
        const Vec3 ax = (omegaMag > 1e-8) ? (h.omegaTarget / omegaMag) : Vec3{0.0, 1.0, 0.0};

        double angleSoFar = 0.0;
        Vec3 omegaHandDes{0.0, 0.0, 0.0};
        if (tauR <= 0.0) {
            angleSoFar = 0.0;
            omegaHandDes = Vec3{0.0, 0.0, 0.0};
        } else if (tauR < kTRamp) {
            const double u = std::clamp(tauR / kTRamp, 0.0, 1.0);
            angleSoFar = omegaMag * kTRamp * (u * u * u - 0.5 * u * u * u * u);
            omegaHandDes = h.omegaTarget * (u * u * (3.0 - 2.0 * u));
        } else {
            angleSoFar = omegaMag * (0.5 * kTRamp + (tauR - kTRamp));
            omegaHandDes = h.omegaTarget;
        }
        const Quat qStartThrow = slerp(h.throwStartHandQuat, Quat::identity(), std::clamp(tau / 0.024, 0.0, 1.0));
        const Quat qHandDes = (axisAngleToQuat(ax, angleSoFar) * qStartThrow).normalized();

        // C^2 smoothstep velocity ramp: a_y(0) = 0 and a_y(kTAccel) = 0 so arm PD lag -> 0 before detach
        const double dWait = (throwYDelay_[side] > 0.0)
            ? std::min(throwYDelay_[side], std::max(0.0, kTAccel - 0.080)) : 0.0;
        const double tauEff = std::max(0.0, tau - dWait);
        const double kTEff = std::max(0.080, kTAccel - dWait);
        const double uThrow = std::clamp(tauEff / kTEff, 0.0, 1.0);
        const double sDisp = kTEff * (uThrow * uThrow * uThrow - 0.5 * uThrow * uThrow * uThrow * uThrow);
        const double sVel  = uThrow * uThrow * (3.0 - 2.0 * uThrow);

        double yDisp = h.vReleaseTarget.y * sDisp;
        double yVel  = h.vReleaseTarget.y * sVel;

        // Zero-jerk sin^2 velocity pulse inward scoop over [0.004, kTEff] s
        const Vec3 pRelNom = h.throwReleasePos;
        const double dpScoopX = pRelNom.x - (h.throwStartHandPos.x + 0.5 * h.vReleaseTarget.x * kTEff);
        constexpr double kTScoopStart = 0.004;
        const double tScoopDur = std::max(0.060, kTEff - kTScoopStart);
        const double uSc = std::clamp((tauEff - kTScoopStart) / tScoopDur, 0.0, 1.0);
        const double scPos = uSc - std::sin(2.0 * kPi * uSc) / (2.0 * kPi);
        const double scVel = (tauEff > kTScoopStart && tauEff < kTScoopStart + tScoopDur)
            ? ((1.0 - std::cos(2.0 * kPi * uSc)) / tScoopDur) : 0.0;

        const double vRelZCmd = std::clamp(h.vReleaseTarget.z, -0.10, 0.10);
        Vec3 pDes{
            h.throwStartHandPos.x + h.vReleaseTarget.x * sDisp + dpScoopX * scPos,
            h.throwStartHandPos.y + yDisp,
            h.throwStartHandPos.z + vRelZCmd * sDisp
        };
        Vec3 vDes{
            h.vReleaseTarget.x * sVel + dpScoopX * scVel,
            yVel,
            vRelZCmd * sVel
        };

        Vec3 pCmd = pDes;
        Quat qCmd = qHandDes;
        Vec3 vCmd = vDes;
        Vec3 wCmd = omegaHandDes;

        if (h.holdingCube >= 0) {
            const CubeBody& cb = world.cube(h.holdingCube);
            const auto& fk = world.robot().sideFK(side);
            const Vec3 rLever = cb.pos - fk.handPos;
            vCmd = vDes - cross(omegaHandDes, rLever);

            const Vec3 cLoc = fk.handRot.transpose() * rLever;
            const double zBias = 0.0030;
            const Vec3 cLatWorld = fk.handRot * Vec3{
                std::clamp(cLoc.x, -0.016, 0.016),
                0.0,
                std::clamp(cLoc.z + zBias, -0.0085, 0.0160)
            };
            const double uCenter = std::clamp((tau - 0.004) / 0.052, 0.0, 1.0);
            const double sCenter = uCenter * uCenter * (3.0 - 2.0 * uCenter);
            const double dsCenter = (tau > 0.004 && uCenter < 1.0) ? (6.0 * uCenter * (1.0 - uCenter) / 0.052) : 0.0;
            if (tau <= 0.80 * kTAccel) {
                throwCenterOffset_[side].x = cLatWorld.x * sCenter;
                vCmd.x += cLatWorld.x * dsCenter;
            }
            if (tau <= 0.68 * kTAccel) {
                throwCenterOffset_[side].z = cLatWorld.z * sCenter;
                vCmd.z += cLatWorld.z * dsCenter;
            }
            pCmd.x += throwCenterOffset_[side].x;
            pCmd.z += throwCenterOffset_[side].z;
            if (tau >= 0.015) {
                pCmd.z += std::clamp(1.60 * (pDes.z + throwCenterOffset_[side].z - fk.handPos.z), -0.010, 0.010);
            }
            if (tau >= 0.32 * kTAccel) {
                const double fadeIn = std::clamp((tau - 0.32 * kTAccel) / 0.035, 0.0, 1.0);
                const double fadeKp = fadeIn * std::clamp((kTAccel - tau) / 0.005, 0.0, 1.0);
                const Vec3 vErr = vDes - cb.vel;
                pCmd.x += fadeKp * std::clamp(0.25 * (pDes.x + throwCenterOffset_[side].x - fk.handPos.x), -0.006, 0.006);
                vCmd.x += fadeKp * std::clamp(0.90 * vErr.x, -0.35, 0.35);
                if (uCenter >= 1.0 && cLoc.z <= 0.004) {
                    vCmd.z += fadeKp * std::clamp(0.90 * vErr.z, -0.35, 0.35);
                }
                vCmd.y += fadeKp * std::clamp(1.20 * vErr.y, -0.35, 0.45);
            }

            // Keep palm cleanly tracking qCmd + omegaHandDes to suppress wrist recoil at detach
            const Quat qPalmErr = (qCmd * fk.handQuat.conjugate()).normalized();
            Vec3 axE{0.0, 1.0, 0.0};
            double angE = 0.0;
            quatToAxisAngle(qPalmErr, axE, angE);
            wCmd = omegaHandDes + axE * std::clamp(30.0 * angE, -1.60, 1.60);
        }

        world.robot().setPalmTarget(side, pCmd, qCmd, vCmd, wCmd);
        lastCmdPalmPos_[side] = pCmd;
        lastCmdPalmVel_[side] = vCmd;

        auto openDeep = RobotModel::openHandAngles();
        openDeep[0] = -0.60;
        openDeep[1] = -0.30;
        openDeep[2] = 0.0;
        openDeep[3] = 0.85;
        openDeep[4] = -0.20;
        openDeep[5] = 0.0;
        openDeep[7] = -0.75;
        openDeep[8] = 0.0;
        openDeep[9] = -0.75;
        openDeep[10] = 0.0;
        world.robot().setFingerTargets(side, openDeep);
    } else {
        const double dtAfter = std::max(0.0, tDwell - CascadePlanner::palmDetachOffset(h.turnCommitted));
        const Vec3 vBias = h.palmAtDetachQuat.rotate(Vec3{0.0, -1.0, 0.0});
        const Vec3 aPull{0.0, -95.0, 0.0};
        const Vec3 vDrop = h.velAtDetach + vBias + aPull * dtAfter;
        Vec3 pAfter = h.palmAtDetachPos + (h.velAtDetach + vBias) * dtAfter + 0.5 * aPull * (dtAfter * dtAfter);
        pAfter.z = lastCmdPalmPos_[side].z + h.velAtDetach.z * dtAfter;
        Vec3 wDecay = h.omegaTarget * std::max(0.0, 1.0 - dtAfter / 0.030);
        const auto& fkRet = world.robot().sideFK(side);
        const Quat qPalmErrRet = (h.palmAtDetachQuat * fkRet.handQuat.conjugate()).normalized();
        Vec3 axRet{0.0, 1.0, 0.0};
        double angRet = 0.0;
        quatToAxisAngle(qPalmErrRet, axRet, angRet);
        wDecay += axRet * std::clamp(18.0 * angRet, -1.8, 1.8);

        world.robot().setPalmTarget(side, pAfter, h.palmAtDetachQuat, vDrop, wDecay);
        lastCmdPalmVel_[side] = vDrop;
        auto openDeep = RobotModel::openHandAngles();
        openDeep[0] = -0.60;
        openDeep[1] = -0.30;
        openDeep[2] = 0.0;
        openDeep[3] = 0.85;
        openDeep[4] = -0.20;
        openDeep[5] = 0.0;
        openDeep[7] = -0.75;
        openDeep[8] = 0.0;
        openDeep[9] = -0.75;
        openDeep[10] = 0.0;
        world.robot().setFingerTargets(side, openDeep);
    }
}

} // namespace cube
