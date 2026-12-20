#include "physics/telemetry.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

TelemetryAuditor::TelemetryAuditor() {
    reset();
}

void TelemetryAuditor::reset() {
    snap_ = TelemetrySnapshot{};
    cubeInDrop_.fill(false);
}

void TelemetryAuditor::recordStep(double dt,
                                  double simTime,
                                  const CubeBody* prevCubes,
                                  const CubeBody* nextCubes,
                                  int numCubes,
                                  const Vec3& gravity,
                                  const std::array<Vec3, 3>& totalLinImp,
                                  const std::array<Vec3, 3>& totalAngImp,
                                  const std::vector<ContactPoint>& contacts,
                                  const RobotModel& robot,
                                  const std::array<std::array<double, RobotModel::kDofsPerSide>, 2>& prevQ,
                                  bool checkCascadeDrops) {
    if (dt <= 0.0) return;

    snap_.simTime = simTime;
    ++snap_.steps;

    std::array<int, 3> contactCounts{0, 0, 0};
    std::array<bool, 3> floorContact{false, false, false};
    std::array<std::array<bool, 3>, 2> handCubeMask{};

    // 3. Contact Geometric & Coulomb-Cone Validity + multiplex tracking
    for (const ContactPoint& cp : contacts) {
        if (cp.cubeId >= 0 && cp.cubeId < numCubes) {
            ++contactCounts[cp.cubeId];
            if (cp.hand == -1 && cp.otherCubeId == -1) {
                floorContact[cp.cubeId] = true;
            }
            if (cp.hand == 0 || cp.hand == 1) {
                const double jN = dot(cp.impulse, cp.normal);
                if (jN > 1e-9 || cp.penetration >= 0.0) {
                    handCubeMask[cp.hand][cp.cubeId] = true;
                }
            }
        }
        if (cp.otherCubeId >= 0 && cp.otherCubeId < numCubes) {
            ++contactCounts[cp.otherCubeId];
        }

        const double jN = dot(cp.impulse, cp.normal);
        const Vec3 jT = cp.impulse - cp.normal * jN;
        const double jTNorm = jT.norm();
        if (cp.penetration < -0.0005 || jN < -1e-9 || jTNorm > (cp.mu + 1e-6) * std::max(0.0, jN) + 1e-9) {
            ++snap_.integrity.coneViolations;
        }
    }

    // Multiplex check: >= 2 distinct cubes contacting same hand simultaneously
    for (int side = 0; side < 2; ++side) {
        int distinct = 0;
        for (int c = 0; c < numCubes; ++c) {
            if (handCubeMask[side][c]) ++distinct;
        }
        if (distinct >= 2) {
            ++snap_.multiplexes;
        }
    }

    int totalTurns = 0;
    int totalDirect = 0;
    int totalZeroContact = 0;
    bool allSolved = (numCubes > 0);

    for (int c = 0; c < numCubes; ++c) {
        const CubeBody& prev = prevCubes[c];
        const CubeBody& next = nextCubes[c];

        // 1. Free-Flight Newton-Euler Consistency (0 active contacts)
        if (contactCounts[c] == 0) {
            const Vec3 accel = (next.vel - prev.vel) / dt;
            const double accelErr = (accel - gravity).norm();
            snap_.integrity.maxFreeflightAccelErr =
                std::max(snap_.integrity.maxFreeflightAccelErr, accelErr);

            const double angDiff = (next.omega - prev.omega).norm() * CubeBody::kInertia;
            snap_.integrity.maxAngularMomentumResidual =
                std::max(snap_.integrity.maxAngularMomentumResidual, angDiff);
        }

        // 2. Linear & Angular Momentum Contact Accounting
        const Vec3 linRes = CubeBody::kMass * (next.vel - prev.vel)
                          - CubeBody::kMass * gravity * dt
                          - totalLinImp[c];
        snap_.integrity.maxMomentumResidual =
            std::max(snap_.integrity.maxMomentumResidual, linRes.norm());

        const Vec3 angRes = CubeBody::kInertia * (next.omega - prev.omega) - totalAngImp[c];
        snap_.integrity.maxAngularMomentumResidual =
            std::max(snap_.integrity.maxAngularMomentumResidual, angRes.norm());

        // 4. Zero Pose Snapping (t > 0)
        const Vec3 posErr = next.pos - prev.pos - next.vel * dt;
        const Quat qExpected = (expMap(next.omega * dt) * prev.quat).normalized();
        const double angErr = quatAngle(next.quat, qExpected);
        if (posErr.norm() >= 1e-7 || angErr >= 1e-7) {
            ++snap_.integrity.poseSnapViolations;
        }

        // 5. Hand-driven contact face turns & solve status
        totalTurns += next.mechanics.physicalTurnsCommitted();
        totalDirect += next.mechanics.directStateMutations();
        totalZeroContact += next.mechanics.zeroContactTurns();

        const int solvedFaces = next.mechanics.state().countSolvedFaces();
        const bool solved = (solvedFaces == 6);
        snap_.cubesSolvedFaces[c] = solvedFaces;
        snap_.cubesSolved[c] = solved;
        if (!solved) allSolved = false;

        // Drop detection (§4.4)
        if (checkCascadeDrops) {
            const bool dropped = (next.pos.y < kDropHeightThreshold) || floorContact[c];
            if (dropped && !cubeInDrop_[c]) {
                ++snap_.drops;
            }
            cubeInDrop_[c] = dropped;
        }
    }

    snap_.physicalTurnsCommitted = totalTurns;
    snap_.integrity.directStateMutations = totalDirect;
    snap_.integrity.zeroContactTurns = totalZeroContact;
    snap_.allSolved = allSolved;

    // 6. Robot Joint Continuity & FK-Collider Alignment
    const auto& qMin = RobotModel::jointMin();
    const auto& qMax = RobotModel::jointMax();
    const auto& vMax = RobotModel::jointVelMax();

    for (int side = 0; side < RobotModel::kNumSides; ++side) {
        const auto& qCur = robot.sideState(side).q;
        for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
            if (qCur[j] < qMin[j] - 1e-9 || qCur[j] > qMax[j] + 1e-9) {
                ++snap_.integrity.jointLimitViolations;
            }
            const double dq = std::abs(qCur[j] - prevQ[side][j]);
            if (dq > vMax[j] * dt + 1e-7) {
                ++snap_.integrity.jointLimitViolations;
            }
        }
    }

    if (!robot.verifyFKAlignment(1e-6, 1e-6)) {
        ++snap_.integrity.fkAlignmentViolations;
    }

    snap_.integrity.passed =
        (snap_.integrity.poseSnapViolations == 0) &&
        (snap_.integrity.directStateMutations == 0) &&
        (snap_.integrity.zeroContactTurns == 0) &&
        (snap_.integrity.coneViolations == 0) &&
        (snap_.integrity.fkAlignmentViolations == 0) &&
        (snap_.integrity.jointLimitViolations == 0) &&
        (snap_.integrity.maxFreeflightAccelErr < 1e-3) &&
        (snap_.integrity.maxMomentumResidual < 1e-5) &&
        (snap_.integrity.maxAngularMomentumResidual < 1e-6);
}

} // namespace cube
