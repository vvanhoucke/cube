#include "controller/cascade_planner.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

const std::array<Mat3, 24>& CascadePlanner::axisAlignedRotations() {
    static const std::array<Mat3, 24> kRots = []() {
        std::array<Mat3, 24> arr{};
        int idx = 0;
        const std::array<Vec3, 6> dirs = {
            Vec3{+1, 0, 0}, Vec3{-1, 0, 0},
            Vec3{0, +1, 0}, Vec3{0, -1, 0},
            Vec3{0, 0, +1}, Vec3{0, 0, -1}
        };
        for (int i = 0; i < 6; ++i) {
            for (int j = 0; j < 6; ++j) {
                if (std::abs(dot(dirs[i], dirs[j])) > 0.5) continue;
                const Vec3 c2 = cross(dirs[i], dirs[j]);
                const Mat3 R = Mat3::fromCols(dirs[i], dirs[j], c2);
                if (R.determinant() > 0.5 && idx < 24) {
                    arr[idx++] = R;
                }
            }
        }
        return arr;
    }();
    return kRots;
}

CascadePlanner::CascadePlanner() = default;

Vec3 CascadePlanner::nominalCatchPos(int side) {
    return (side == 0) ? Vec3{+0.246, 1.02, 0.360} : Vec3{-0.246, 1.02, 0.360};
}

Vec3 CascadePlanner::nominalCushionPos(int side) {
    return (side == 0) ? Vec3{+0.204, 0.672, 0.374} : Vec3{-0.204, 0.672, 0.374};
}

Vec3 CascadePlanner::nominalReleasePos(int side) {
    return (side == 0) ? Vec3{+0.128, 1.070, 0.376} : Vec3{-0.128, 1.070, 0.376};
}

Vec3 CascadePlanner::computeBallisticReleaseVelocity(const Vec3& pRelease,
                                                     const Vec3& pCatch,
                                                     double tFlight) {
    const double t = std::max(0.05, tFlight);
    return (pCatch - pRelease) / t - 0.5 * PhysicsWorld::kGravity * t;
}

Mat3 CascadePlanner::chooseTargetCatchOrientation(int cubeId, int toSide, const Mat3& rRelease) const {
    const auto& rots = axisAlignedRotations();
    const int prefDir = naturalTurnDir(toSide);

    bool needTurnAlignment = false;
    Vec3 localFaceNormal{0.0, 1.0, 0.0};

    if (cubeId == activeCube_ && !cubes_[cubeId].qtmQueue.empty()) {
        const Move mNext = cubes_[cubeId].qtmQueue.front();
        if (moveDir(mNext) == prefDir) {
            needTurnAlignment = true;
            localFaceNormal = faceNormalVec3(moveAxis(mNext));
        }
    }

    const Mat3 rRelT = rRelease.transpose();

    if (needTurnAlignment && cubes_[cubeId].consecutiveTurnFails >= 4) {
        const double prefSign = (cubes_[cubeId].consecutiveTurnFails % 2 == 0) ? 1.0 : -1.0;
        int yawIdx = -1;
        double yawScore = -1e30;
        for (int i = 0; i < 24; ++i) {
            const Vec3 worldNormal = rots[i] * localFaceNormal;
            if (worldNormal.y < 0.99) continue;
            const Mat3 dR = rots[i] * rRelT;
            const double tr = dR.trace();
            if (tr < 0.75 || tr > 2.2) continue; // ~90-deg yaw step keeping turnable face on +Y
            const double sgnMatch = dR(0, 2) * prefSign;
            const double score = tr + 0.5 * sgnMatch;
            if (score > yawScore) {
                yawScore = score;
                yawIdx = i;
            }
        }
        if (yawIdx >= 0) return rots[yawIdx];
    }

    int bestIdx = 0;
    double bestTrace = -1e30;

    for (int i = 0; i < 24; ++i) {
        if (needTurnAlignment) {
            const Vec3 worldNormal = rots[i] * localFaceNormal;
            if (worldNormal.y < 0.99) continue; // Map turnable face to +Y_hand(toSide)
        }
        const double tr = (rots[i] * rRelT).trace();
        if (tr > bestTrace) {
            bestTrace = tr;
            bestIdx = i;
        }
    }

    // Avoid 180-deg flips (trace ~ -1, ~2.71 rad/s) that exceed single-throw palm torque/pitch authority;
    // instead step cleanly 90 deg (preferring Z-roll so face lands at +-X, 1.35 rad/s).
    if (needTurnAlignment && bestTrace < -0.5) {
        int stepIdx = bestIdx;
        double stepScore = -1e30;
        for (int i = 0; i < 24; ++i) {
            const double tr = (rots[i] * rRelT).trace();
            if (tr < 0.95 || tr > 1.5) continue; // Exact 90-deg rotation step toward +Y
            const Vec3 worldNormal = rots[i] * localFaceNormal;
            const double score = tr + 0.5 * std::abs(worldNormal.x);
            if (score > stepScore) {
                stepScore = score;
                stepIdx = i;
            }
        }
        return rots[stepIdx];
    }

    return rots[bestIdx];
}

void CascadePlanner::reset(uint64_t seed, int scrambleMoves, PhysicsWorld& world) {
    CubeSolver::init();

    seed_ = seed;
    activeCube_ = 0;
    allSolved_ = false;
    sumInitialQtm_ = 0;

    world.reset(3);

    for (int c = 0; c < 3; ++c) {
        CubeTaskState& task = cubes_[c];
        task = CubeTaskState{};
        task.seed = seed + static_cast<uint64_t>(c);

        CubeState scrambled;
        if (scrambleMoves > 0) {
            task.scrambleMoves = scrambled.scramble(task.seed, scrambleMoves);
            task.initialSolutionHtm = CubeSolver::solve(scrambled, 25);
            const auto qtm = toQuarterTurns(task.initialSolutionHtm);
            for (Move m : qtm) {
                task.qtmQueue.push_back(m);
            }
            task.initialQtmCount = task.qtmQueue.size();
            sumInitialQtm_ += task.initialQtmCount;
        }

        world.cube(c).mechanics.reset(scrambled);
        task.solvedFaces = scrambled.countSolvedFaces();
        task.solved = (task.solvedFaces == 6);
    }

    // Exact t = 0 mid-cascade initialization (SPEC.md §4.1: T_beat=0.60, T_dwell=0.74, T_empty=0.46, T_flight=1.06)
    const Vec3 leftInitPos = nominalCushionPos(0);
    const Vec3 rightInitPos = nominalCatchPos(1);

    world.robot().reset(leftInitPos, Quat::identity(), rightInitPos, Quat::identity());
    {
        auto grip = RobotModel::gripBaseAngles(0.25);
        auto openAng = RobotModel::openHandAngles();
        for (int k = 3; k < RobotModel::kHandDofs; ++k) grip[k] = openAng[k];
        world.robot().setFingerTargets(0, grip);
        auto& stL = world.robot().sideStateMut(0);
        for (int j = RobotModel::kArmDofs; j < RobotModel::kDofsPerSide; ++j) {
            stL.q[j] = stL.qDes[j];
        }
    }
    world.robot().openHand(1);
    world.robot().forwardKinematics();

    // Cube 0: resting cleanly on Left palm at t_dwell = 0.50 s (PostTurnSettle)
    {
        CubeBody& cb0 = world.cube(0);
        cb0.pos = leftInitPos + Vec3{0.0, 0.0, -0.0055};
        cb0.quat = Quat::identity();
        cb0.vel = Vec3{0.0, 0.0, 0.0};
        cb0.omega = Vec3{0.0, 0.0, 0.0};
    }

    constexpr double kFlightActual = (kTDwell - kPalmDetachOffset) + kTFlight; // 1.072 s

    // Cube 1: ballistic flight from Right release at t = -0.372 s -> Left catch at t = 0.70 s
    {
        const Vec3 pRel1 = nominalReleasePos(1);
        const Vec3 pCatch1 = nominalCatchPos(0);
        const Vec3 vRel1 = computeBallisticReleaseVelocity(pRel1, pCatch1, kFlightActual);
        constexpr double tElapsed = 0.372;
        CubeBody& cb1 = world.cube(1);
        cb1.pos = pRel1 + vRel1 * tElapsed + 0.5 * PhysicsWorld::kGravity * (tElapsed * tElapsed);
        cb1.vel = vRel1 + PhysicsWorld::kGravity * tElapsed;
        cb1.quat = Quat::identity();
        cb1.omega = Vec3{0.0, 0.0, 0.0};
    }

    // Cube 2: ballistic flight from Left release at t = -0.972 s -> Right catch at t = 0.10 s
    {
        const Vec3 pRel2 = nominalReleasePos(0);
        const Vec3 pCatch2 = nominalCatchPos(1);
        const Vec3 vRel2 = computeBallisticReleaseVelocity(pRel2, pCatch2, kFlightActual);
        constexpr double tElapsed = 0.972;
        CubeBody& cb2 = world.cube(2);
        cb2.pos = pRel2 + vRel2 * tElapsed + 0.5 * PhysicsWorld::kGravity * (tElapsed * tElapsed);
        cb2.vel = vRel2 + PhysicsWorld::kGravity * tElapsed;
        cb2.quat = Quat::identity();
        cb2.omega = Vec3{0.0, 0.0, 0.0};
    }

    // Hand schedules at t = 0
    hands_[0] = HandScheduleState{};
    hands_[0].phase = HandScheduleState::Phase::FingerTurn;
    hands_[0].holdingCube = 0;
    hands_[0].incomingCube = 1;
    hands_[0].dwellStartTime = -0.50;
    hands_[0].nextThrowTime = 0.24;
    hands_[0].nextCatchTime = 0.70;
    hands_[0].catchRecorded = true;
    hands_[0].cushionCaptured = true;
    hands_[0].cushionEndHandPos = leftInitPos;
    hands_[0].throwPlanned = false;

    hands_[1] = HandScheduleState{};
    hands_[1].phase = HandScheduleState::Phase::EmptyPreCatch;
    hands_[1].holdingCube = -1;
    hands_[1].incomingCube = 2;
    hands_[1].dwellStartTime = 0.0;
    hands_[1].nextCatchTime = 0.10;
    hands_[1].nextThrowTime = 0.84;
    hands_[1].lastThrowTime = -0.372;
    hands_[1].emptyStartPos = rightInitPos;

    refreshCubeSolveStatus(world);
}

void CascadePlanner::refreshCubeSolveStatus(PhysicsWorld& world) {
    bool all = true;
    for (int c = 0; c < 3; ++c) {
        const auto& mech = world.cube(c).mechanics;
        cubes_[c].solvedFaces = mech.state().countSolvedFaces();
        cubes_[c].solved = (cubes_[c].solvedFaces == 6);
        if (!cubes_[c].solved) all = false;
    }
    allSolved_ = all;

    while (activeCube_ < 2) {
        const auto& mech = world.cube(activeCube_).mechanics;
        if (mech.state().isSolved() && std::abs(mech.theta()) <= CubeMechanics::kEpsLock) {
            ++activeCube_;
        } else {
            break;
        }
    }
}

void CascadePlanner::planFingerTurnIfEligible(int side, PhysicsWorld& world) {
    HandScheduleState& h = hands_[side];
    h.turnActive = false;
    h.turnAxis = -1;
    h.turnDir = 0;
    h.turnCommitted = false;
    h.turnCommitDwellOffset = kTurnEnd;

    const int c = h.holdingCube;
    if (c < 0 || c != activeCube_) return;

    CubeTaskState& task = cubes_[c];
    const auto& mech = world.cube(c).mechanics;

    if (task.qtmQueue.empty() && !mech.state().isSolved() &&
        std::abs(mech.theta()) <= CubeMechanics::kEpsLock && mech.activeAxis() < 0) {
        const auto replan = CubeSolver::solve(mech.state(), 25);
        for (Move m : toQuarterTurns(replan)) {
            task.qtmQueue.push_back(m);
        }
    }

    if (task.qtmQueue.empty()) return;
    const Move mNext = task.qtmQueue.front();
    const int axis = moveAxis(mNext);
    const int dir = moveDir(mNext);
    const bool resumePartialTurn = (mech.activeAxis() == axis &&
        ((dir > 0 && mech.theta() > 0.15) || (dir < 0 && mech.theta() < -0.15)));
    if (!resumePartialTurn) {
        if (std::abs(mech.theta()) > 0.025) return;
        if (mech.activeAxis() >= 0 && mech.activeAxis() != axis && std::abs(mech.theta()) > 0.012) return;
    }
    if (world.cube(c).vel.norm() > 0.15 || world.cube(c).omega.norm() > 0.55) return;

    if (dir != naturalTurnDir(side)) return;

    const Vec3 localFaceInHand = h.settledCubeQuatLocal.rotate(faceNormalVec3(axis));
    if (localFaceInHand.y <= 0.960) return;

    const double xS = h.settledCubePosLocal.x * ((side == 0) ? 1.0 : -1.0);
    if (h.settledCubePosLocal.z < -0.0070 || h.settledCubePosLocal.z > 0.0035 ||
        h.settledCubePosLocal.y > 0.0035 ||
        xS < -0.0065 || xS > 0.0040 ||
        std::abs(h.cushionEndHandPos.x - nominalCushionPos(side).x) > 0.055) {
        return;
    }

    h.turnActive = true;
    h.turnAxis = axis;
    h.turnDir = dir;
    h.turnStartDwellOffset = std::max(kCushionEnd, world.simTime() - h.dwellStartTime);
}

void CascadePlanner::planThrow(int side, PhysicsWorld& world) {
    HandScheduleState& h = hands_[side];
    const int c = h.holdingCube;
    if (c < 0) return;

    const CubeBody& cb = world.cube(c);
    const SideKinematics& fk = world.robot().sideFK(side);

    h.throwPlanned = true;
    h.throwRecorded = false;
    h.releaseOpened = false;
    h.palmDetached = false;
    h.throwFlightTimeOffset = 0.0;
    h.throwStartDwellOffset = std::max(kThrowStart, world.simTime() - h.dwellStartTime);

    h.throwStartCubePos = cb.pos;
    h.throwStartCubeQuat = cb.quat;
    h.throwStartHandPos = fk.handPos;
    h.throwStartHandQuat = fk.handQuat;

    const int otherSide = 1 - side;
    const Mat3 rStart = quatToMat3(cb.quat);
    h.targetCatchRot = chooseTargetCatchOrientation(c, otherSide, rStart);

    const double tRelFromDwell = palmDetachOffset(h.turnCommitted);
    const double kTAccel = std::max(0.080, tRelFromDwell - h.throwStartDwellOffset);
    constexpr double fK = 0.5;

    constexpr double kRotDelay = 0.040;
    const double tRotAvail = std::max(0.030, kTAccel - kRotDelay);
    const double tRamp = std::min(0.060, 0.40 * tRotAvail);
    const double strokeRotTime = std::max(0.0, tRotAvail - 0.5 * tRamp);
    const double tAir = (kTDwell - tRelFromDwell) + kTFlight;
    const double tTotalRot = strokeRotTime + tAir;

    const Mat3 dR = h.targetCatchRot * rStart.transpose();
    Vec3 ax;
    double phi = 0.0;
    quatToAxisAngle(mat3ToQuat(dR), ax, phi);
    const Mat3 rRelHand = fk.handRot.transpose() * rStart;
    double bestNear = -1e30;
    const auto& rots = axisAlignedRotations();
    const Mat3 rRelHandT = rRelHand.transpose();
    for (int i = 0; i < 24; ++i) {
        const double tr = (rots[i] * rRelHandT).trace();
        if (tr > bestNear) bestNear = tr;
    }
    const bool badlyTiltedOnPalm = (bestNear < 2.80); // > ~21 deg tilt on edge
    h.omegaTarget = (!badlyTiltedOnPalm && phi > 1e-6) ? (ax * (phi / tTotalRot)) : Vec3{0.0, 0.0, 0.0};

    Vec3 pCatch = nominalCatchPos(otherSide);
    const Vec3 pRelNom = nominalReleasePos(side);
    const double vySolve = (pCatch.y - h.throwStartHandPos.y - 0.5 * PhysicsWorld::kGravity.y * (tAir * tAir)) /
                           (tAir + fK * kTAccel);
    const double sSide = (side == 0) ? 1.0 : -1.0;
    const Vec3 cLocLocal = fk.handRot.transpose() * (cb.pos - fk.handPos);
    const double baseScoopX = 0.076 * std::clamp((kTAccel / 0.152) * (kTAccel / 0.152), 0.62, 1.0);
    const double maxScoopX = (cLocLocal.y > 0.0038) ? std::min(baseScoopX, 0.050) : baseScoopX;
    double relX = (h.throwStartHandPos.x - pRelNom.x) * sSide > maxScoopX
        ? (h.throwStartHandPos.x - sSide * maxScoopX)
        : pRelNom.x;
    relX = std::clamp(relX, pRelNom.x - 0.030, pRelNom.x + 0.030);
    const Vec3 pRel{
        relX,
        std::clamp(h.throwStartHandPos.y + fK * vySolve * kTAccel, 1.00, 1.18),
        std::clamp(h.throwStartHandPos.z, 0.315, 0.405)
    };
    const Vec3 cLocRel = h.throwStartCubePos - h.throwStartHandPos;
    const Vec3 pRelCube{
        pRel.x + std::clamp(cLocRel.x, -0.025, 0.025),
        pRel.y + std::clamp(cLocRel.y, -0.015, 0.025),
        pRel.z + std::clamp(cLocRel.z, -0.025, 0.025)
    };

    h.throwCatchPos = pCatch;
    h.throwReleasePos = pRel;
    h.vReleaseTarget = computeBallisticReleaseVelocity(pRelCube, pCatch, tAir);
}

void CascadePlanner::updateBeforeStep(PhysicsWorld& world) {
    refreshCubeSolveStatus(world);

    const double t = world.simTime();

    for (int side = 0; side < 2; ++side) {
        HandScheduleState& h = hands_[side];

        if (h.phase == HandScheduleState::Phase::EmptyPreCatch) {
            const int c = h.incomingCube;
            if (c >= 0) {
                const CubeBody& cb = world.cube(c);
                const Vec3 handPos = world.robot().sideFK(side).handPos;
                const double tCatchNom = h.nextCatchTime + h.incomingFlightOffset;
                const double dtRem = tCatchNom - t;
                const double horizErr = std::hypot(cb.pos.x - handPos.x, cb.pos.z - handPos.z);
                const double vertGap = cb.pos.y - handPos.y;

                bool hasContactWithHand = false;
                if (dtRem <= ((h.lastThrowTime >= 0.0 && t - h.lastThrowTime >= 0.080) ? 0.090 : 0.045) &&
                    (cb.vel.y < -0.3 || cb.pos.y < handPos.y + 0.055)) {
                    for (const auto& cp : world.lastContacts()) {
                        if (cp.cubeId == c && cp.hand == side && (cp.linkBodyId < 0 || vertGap <= 0.006)) {
                            hasContactWithHand = true;
                            break;
                        }
                    }
                }
                const bool earlyPhysicalArrival =
                    hasContactWithHand ||
                    ((dtRem <= 0.012) && (horizErr < 0.065) && (vertGap <= 0.008) && (vertGap >= -0.020) &&
                     (cb.vel.y < 0.5));
                const bool nominalContactReady =
                    (t >= tCatchNom) && ((vertGap <= 0.015 && horizErr < 0.070) || (t >= tCatchNom + 0.050));

                if (nominalContactReady || earlyPhysicalArrival) {
                    h.phase = HandScheduleState::Phase::CatchCushion;
                    h.holdingCube = c;
                    h.incomingCube = -1;
                    h.hasIncomingCatchPos = false;
                    h.incomingFlightOffset = 0.0;
                    h.dwellStartTime = h.nextCatchTime;
                    h.catchActualTime = t;
                    h.cushionStarted = true;
                    h.cushionStartPos = handPos;
                    h.cushionStartVel = Vec3{
                        std::clamp(cb.vel.x, -1.4, 1.4),
                        std::clamp(cb.vel.y, -5.50, -0.8),
                        std::clamp(cb.vel.z, -1.4, 1.4)
                    };
                    h.cushionCaptured = false;
                    h.turnActive = false;
                    h.turnCommitted = false;
                    h.throwPlanned = false;
                    h.missedCatchRecorded = false;

                    if (!h.catchRecorded) {
                        h.catchRecorded = true;
                        world.auditor().addCatch();
                    }
                } else if (t > h.nextCatchTime + 0.08 && !h.missedCatchRecorded) {
                    h.missedCatchRecorded = true;
                    world.auditor().addMissedCatchDrop();
                }
            }
        }

        if (h.phase == HandScheduleState::Phase::CatchCushion) {
            const double tDwell = t - h.dwellStartTime;
            if (tDwell >= kCushionEnd) {
                if (h.holdingCube >= 0) {
                    const CubeBody& cb = world.cube(h.holdingCube);
                    const SideKinematics& fk = world.robot().sideFK(side);
                    const Vec3 nomC = nominalCushionPos(side);
                    h.cushionEndHandPos = {
                        std::clamp(fk.handPos.x, nomC.x - 0.14, nomC.x + 0.14),
                        std::clamp(fk.handPos.y, 0.65, 0.96),
                        std::clamp(fk.handPos.z, nomC.z - 0.14, nomC.z + 0.14)
                    };
                    h.settledCubePosLocal = fk.handRot.transpose() * (cb.pos - fk.handPos);
                    h.settledCubeQuatLocal = (fk.handQuat.conjugate() * cb.quat).normalized();
                    h.cushionCaptured = true;
                }
                h.phase = HandScheduleState::Phase::FingerTurn;
                planFingerTurnIfEligible(side, world);
            }
        }

        if (h.phase == HandScheduleState::Phase::FingerTurn) {
            const double tDwell = t - h.dwellStartTime;
            if (!h.turnActive && h.holdingCube >= 0) {
                const CubeBody& cb = world.cube(h.holdingCube);
                const bool partial = (std::abs(cb.mechanics.theta()) >= 0.15);
                if ((!partial && tDwell <= 0.215 && std::abs(cb.mechanics.theta()) <= CubeMechanics::kEpsLock) ||
                    (partial && tDwell <= 0.320)) {
                    const SideKinematics& fk = world.robot().sideFK(side);
                    h.settledCubePosLocal = fk.handRot.transpose() * (cb.pos - fk.handPos);
                    h.settledCubeQuatLocal = (fk.handQuat.conjugate() * cb.quat).normalized();
                    planFingerTurnIfEligible(side, world);
                }
            }
            bool finishTurnGrace = false;
            if (h.turnActive && !h.turnCommitted && h.holdingCube >= 0 && tDwell < 0.586) {
                const CubeBody& cb = world.cube(h.holdingCube);
                const double th = std::abs(cb.mechanics.theta());
                if (cb.mechanics.activeAxis() == h.turnAxis && th >= 1.05 &&
                    std::abs(cb.mechanics.thetaDot()) > 0.5) {
                    finishTurnGrace = true;
                }
            }
            bool finishSettleGrace = false;
            if (!finishTurnGrace && h.holdingCube >= 0 && tDwell >= kThrowStart && tDwell < 0.602) {
                const CubeBody& cb = world.cube(h.holdingCube);
                const SideKinematics& fk = world.robot().sideFK(side);
                const Vec3 cLoc = fk.handRot.transpose() * (cb.pos - fk.handPos);
                if (h.turnCommitted) {
                    if ((tDwell < 0.602 && (cLoc.y > 0.0040 || cb.omega.norm() > 2.20)) ||
                        (tDwell < 0.595 && (cLoc.y > 0.0022 || cb.omega.norm() > 1.25))) {
                        finishSettleGrace = true;
                    }
                }
            }
            const bool readyToThrow = (tDwell >= kThrowStart) && !finishTurnGrace && !finishSettleGrace;
            if (readyToThrow) {
                if (h.holdingCube >= 0 && h.holdingCube == activeCube_ && !cubes_[h.holdingCube].qtmQueue.empty()) {
                    CubeTaskState& tsk = cubes_[h.holdingCube];
                    const Move mFront = tsk.qtmQueue.front();
                    if (h.turnCommitted) {
                        tsk.consecutiveTurnFails = 0;
                    } else if (moveDir(mFront) == naturalTurnDir(side) &&
                               h.settledCubeQuatLocal.rotate(faceNormalVec3(moveAxis(mFront))).y > 0.85) {
                        tsk.consecutiveTurnFails++;
                    }
                }
                if (!h.turnCommitted) h.turnActive = false;
                h.phase = HandScheduleState::Phase::Throw;
                planThrow(side, world);
            }
        }

        if (h.phase == HandScheduleState::Phase::Throw) {
            if (!h.throwPlanned) {
                planThrow(side, world);
            }

            const double tDwell = t - h.dwellStartTime;
            const int c = h.holdingCube;
            if (c >= 0 && !h.palmDetached) {
                const CubeBody& cb = world.cube(c);
                const double relOff = palmDetachOffset(h.turnCommitted);
                const double kTAccel = std::max(0.080, relOff - h.throwStartDwellOffset);
                const double tau = tDwell - h.throwStartDwellOffset;
                const double u = std::clamp(tau / kTAccel, 0.0, 1.0);

                const double tRelWorld = h.dwellStartTime + relOff;
                const double tRemToRel = std::max(0.0, tRelWorld - t);
                const double tCatchOther = h.nextThrowTime + kTFlight + h.throwFlightTimeOffset;
                const double tAir = tCatchOther - tRelWorld;

                const Vec3 pRelNom = h.throwReleasePos;
                const Vec3 pCatchOther = h.throwCatchPos;

                if (u > 0.25 && u < 0.90) {
                    constexpr double fK = 0.5;
                    Vec3 pAim = pRelNom;
                    pAim.y = h.throwStartHandPos.y + h.vReleaseTarget.y * (fK * kTAccel);
                    if (tau >= 0.40 * kTAccel) {
                        const Vec3 pPredAtRel = cb.pos + cb.vel * tRemToRel +
                                                0.5 * PhysicsWorld::kGravity * (tRemToRel * tRemToRel);
                        const double blend = std::clamp((tau - 0.40 * kTAccel) / std::max(0.02, 0.45 * kTAccel), 0.0, 1.0);
                        pAim.x = pRelNom.x + blend * std::clamp(pPredAtRel.x - pRelNom.x, -0.05, 0.05);
                        pAim.z = pRelNom.z + blend * std::clamp(pPredAtRel.z - pRelNom.z, -0.05, 0.05);
                        if (tau >= kTAccel - 0.015) {
                            pAim.y = std::clamp(pPredAtRel.y, pRelNom.y - 0.06, pRelNom.y + 0.06);
                        }
                    }
                    h.vReleaseTarget = computeBallisticReleaseVelocity(pAim, pCatchOther, tAir);
                }

                if (u <= 0.65) {
                    const Mat3 dR = h.targetCatchRot * quatToMat3(cb.quat).transpose();
                    Vec3 ax;
                    double phiRem = 0.0;
                    quatToAxisAngle(mat3ToQuat(dR), ax, phiRem);
                    const double tRotRem = std::max(0.20, tRemToRel + tAir);
                    h.omegaTarget = (phiRem > 1e-6) ? (ax * (phiRem / tRotRem)) : Vec3{0.0, 0.0, 0.0};
                }
            }

            if (tDwell >= fingerOpenOffset(h.turnCommitted)) {
                h.releaseOpened = true;
            }
            if (tDwell >= palmDetachOffset(h.turnCommitted) && !h.palmDetached) {
                h.palmDetached = true;
                h.palmAtDetachTime = t;
                if (c >= 0) {
                    h.velAtDetach = world.cube(c).vel;
                }
                const SideKinematics& fk = world.robot().sideFK(side);
                h.palmAtDetachPos = fk.handPos;
                h.palmAtDetachQuat = fk.handQuat;
                if (!h.throwRecorded) {
                    h.throwRecorded = true;
                    world.auditor().addThrow();
                }
            }

            if (t >= h.nextThrowTime - 1e-9) {
                const int thrownCube = h.holdingCube;
                h.holdingCube = -1;
                h.lastThrowTime = h.nextThrowTime;
                h.nextThrowTime += 2.0 * kTBeat;
                h.nextCatchTime = h.lastThrowTime + kTEmpty;
                h.catchRecorded = false;
                h.throwRecorded = false;
                h.throwPlanned = false;
                h.releaseOpened = false;
                h.palmDetached = false;
                h.lastPalmDetachOffset = palmDetachOffset(h.turnCommitted);
                h.emptyStartPos = world.robot().sideFK(side).handPos;
                h.phase = HandScheduleState::Phase::EmptyPreCatch;

                const int otherSide = 1 - side;
                if (hands_[otherSide].incomingCube < 0) {
                    hands_[otherSide].incomingCube = thrownCube;
                    hands_[otherSide].incomingCatchPos = h.throwCatchPos;
                    hands_[otherSide].hasIncomingCatchPos = true;
                    bool alignedForTurn = false;
                    if (thrownCube >= 0 && thrownCube == activeCube_ && !cubes_[thrownCube].qtmQueue.empty()) {
                        const Move mNext = cubes_[thrownCube].qtmQueue.front();
                        if (moveDir(mNext) == naturalTurnDir(otherSide)) {
                            const Vec3 nCatch = h.targetCatchRot * faceNormalVec3(moveAxis(mNext));
                            alignedForTurn = (nCatch.y > 0.90);
                        }
                    }
                    hands_[otherSide].incomingTurnAligned = alignedForTurn;
                    hands_[otherSide].incomingFlightOffset = h.throwFlightTimeOffset;
                }
            }
        }
    }
}

void CascadePlanner::updateAfterStep(PhysicsWorld& world) {
    for (int side = 0; side < 2; ++side) {
        HandScheduleState& h = hands_[side];
        const int c = h.holdingCube;
        if (c < 0) continue;

        const auto& mech = world.cube(c).mechanics;
        if (mech.committedThisStep()) {
            const int cAxis = mech.lastCommitAxis();
            const int cDir = mech.lastCommitDir();
            CubeTaskState& task = cubes_[c];

            if (!task.qtmQueue.empty() &&
                moveAxis(task.qtmQueue.front()) == cAxis &&
                moveDir(task.qtmQueue.front()) == cDir) {
                task.qtmQueue.pop_front();
                task.consecutiveTurnFails = 0;
                if (h.turnActive && h.turnAxis == cAxis && h.turnDir == cDir) {
                    h.turnCommitted = true;
                    h.turnCommitDwellOffset = world.simTime() - h.dwellStartTime;
                }
            } else if (!mech.state().isSolved()) {
                const auto replan = CubeSolver::solve(mech.state(), 25);
                task.qtmQueue.clear();
                for (Move m : toQuarterTurns(replan)) {
                    task.qtmQueue.push_back(m);
                }
                task.consecutiveTurnFails = 0;
                if (h.turnActive) {
                    h.turnCommitted = true;
                    h.turnCommitDwellOffset = world.simTime() - h.dwellStartTime;
                }
            }
        }
    }

    refreshCubeSolveStatus(world);
}

bool CascadePlanner::isLikelyTurnCatch(int side) const {
    const HandScheduleState& h = hands_[side];
    if (h.phase == HandScheduleState::Phase::EmptyPreCatch) {
        if (h.incomingCube < 0 || h.incomingCube != activeCube_) return false;
        const auto& task = cubes_[h.incomingCube];
        if (task.qtmQueue.empty()) return false;
        return h.incomingTurnAligned && (moveDir(task.qtmQueue.front()) == naturalTurnDir(side));
    }
    const int c = h.holdingCube;
    if (c < 0 || c != activeCube_) return false;
    const auto& task = cubes_[c];
    if (task.qtmQueue.empty()) return false;
    if (moveDir(task.qtmQueue.front()) != naturalTurnDir(side)) return false;
    if (h.phase == HandScheduleState::Phase::CatchCushion) {
        return h.incomingTurnAligned;
    }
    return true;
}

} // namespace cube
