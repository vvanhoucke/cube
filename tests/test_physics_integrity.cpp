#include "cube/cube_mechanics.hpp"
#include "cube/cube_state.hpp"
#include "math/vec_math.hpp"
#include "physics/physics_world.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>

namespace {

using cube::CubeBody;
using cube::CubeMechanics;
using cube::CubeState;
using cube::Mat3;
using cube::Move;
using cube::PhysicsWorld;
using cube::Quat;
using cube::RobotModel;
using cube::Vec3;

void testFreeFlightMomentumConservation() {
    PhysicsWorld world;
    world.reset(1);

    // Park arms safely away from flight path
    world.robot().reset(Vec3{+0.35, 0.70, 0.05}, Quat::identity(),
                        Vec3{-0.35, 0.70, 0.05}, Quat::identity());

    CubeBody& cb = world.cube(0);
    cb.pos = Vec3{0.0, 2.0, 0.30};
    cb.quat = cube::axisAngleToQuat(Vec3{1.0, 2.0, -1.5}.normalized(), 0.7);
    cb.vel = Vec3{0.35, 3.9729, -0.15};
    cb.omega = Vec3{1.5, -2.2, 0.9};

    const Vec3 p0 = cb.pos;
    const Vec3 v0 = cb.vel;
    const Vec3 L0 = cb.omega * CubeBody::kInertia;

    constexpr int kSteps = 810; // 0.81 s
    for (int i = 0; i < kSteps; ++i) {
        world.step(PhysicsWorld::kDt, false);
        assert(world.lastContacts().empty());
    }

    const double T = kSteps * PhysicsWorld::kDt;
    const Vec3 expectedPos = p0 + v0 * T + 0.5 * PhysicsWorld::kGravity * (T * T);
    const Vec3 L1 = cb.omega * CubeBody::kInertia;

    assert((cb.pos - expectedPos).norm() < 5e-3); // Symplectic Euler O(dt) offset ~ (0.5*g*T*dt) ~ 4e-3 m
    assert((L1 - L0).norm() < 1e-12);

    const auto& ig = world.telemetry().integrity;
    assert(ig.passed);
    assert(ig.maxFreeflightAccelErr < 1e-3);
    assert(ig.maxMomentumResidual < 1e-5);
    assert(ig.maxAngularMomentumResidual < 1e-6);
    assert(ig.poseSnapViolations == 0);
    assert(ig.fkAlignmentViolations == 0);
    assert(ig.jointLimitViolations == 0);

    std::cout << "[M2] 1. Free-flight momentum conservation passed (maxAccelErr="
              << ig.maxFreeflightAccelErr << ", maxMomRes=" << ig.maxMomentumResidual
              << ", maxAngRes=" << ig.maxAngularMomentumResidual << ")\n";
}

void testIsolatedDropAndFloorBounce() {
    PhysicsWorld world;
    world.reset(1);

    // Park robot clear of drop zone
    world.robot().reset(Vec3{+0.35, 0.70, 0.05}, Quat::identity(),
                        Vec3{-0.35, 0.70, 0.05}, Quat::identity());

    CubeBody& cb = world.cube(0);
    cb.pos = Vec3{0.0, 0.45, 0.80};
    cb.quat = cube::axisAngleToQuat(Vec3{1.0, 0.4, -0.3}.normalized(), 0.45);
    cb.vel = Vec3{0.10, -0.50, -0.05};
    cb.omega = Vec3{0.8, 0.2, -0.5};

    bool sawFloorContact = false;
    double minY = cb.pos.y;
    for (int i = 0; i < 1500; ++i) {
        world.step(PhysicsWorld::kDt, false);
        minY = std::min(minY, cb.pos.y);
        for (const auto& cp : world.lastContacts()) {
            if (cp.cubeId == 0 && cp.hand == -1 && cp.otherCubeId == -1) {
                sawFloorContact = true;
            }
        }
    }

    assert(sawFloorContact);
    assert(minY > 0.0);
    assert(cb.pos.y < 0.15);

    const auto& ig = world.telemetry().integrity;
    assert(ig.passed);
    assert(ig.coneViolations == 0);
    assert(ig.poseSnapViolations == 0);
    assert(ig.maxMomentumResidual < 1e-5);
    assert(ig.maxAngularMomentumResidual < 1e-6);
    assert(ig.fkAlignmentViolations == 0);
    assert(ig.jointLimitViolations == 0);

    std::cout << "[M2] 2. Isolated drop & floor bounce passed (minY=" << minY
              << ", finalY=" << cb.pos.y << ", maxMomRes=" << ig.maxMomentumResidual << ")\n";
}

void runSingleHandedTurnTest(int side, Move expectedMove) {
    PhysicsWorld world;
    world.reset(1);

    const Vec3 leftPos{+0.20, 0.90, 0.30};
    const Vec3 rightPos{-0.20, 0.90, 0.30};
    const Vec3 handPos = (side == 0) ? leftPos : rightPos;
    const Vec3 idlePos = (side == 0) ? Vec3{-0.35, 0.85, 0.10} : Vec3{+0.35, 0.85, 0.10};

    if (side == 0) {
        world.robot().reset(handPos, Quat::identity(), idlePos, Quat::identity());
    } else {
        world.robot().reset(idlePos, Quat::identity(), handPos, Quat::identity());
    }
    world.robot().setPalmTarget(0, side == 0 ? handPos : idlePos, Quat::identity());
    world.robot().setPalmTarget(1, side == 1 ? handPos : idlePos, Quat::identity());
    world.robot().openHand(1 - side);

    CubeBody& cb = world.cube(0);
    cb.pos = handPos;
    cb.quat = Quat::identity();
    cb.vel = Vec3{0.0, 0.0, 0.0};
    cb.omega = Vec3{0.0, 0.0, 0.0};
    cb.mechanics.reset(CubeState{});

    // 1. Settle base grip (Thumb + Middle + Ring + Palm on bottom 2 layers)
    auto grip = RobotModel::gripBaseAngles(0.89);
    grip[1] = 0.04; // thumb cmc_flex at middle-layer height (y ~ 0)
    world.robot().setFingerTargets(side, grip);
    for (int i = 0; i < 100; ++i) {
        world.step(PhysicsWorld::kDt, true);
    }

    // 2. Stage Index finger in front of (-s*X, +Z) top cubie and sweep into Thumb
    const double s = (side == 0) ? 1.0 : -1.0;

    // 2a. Keep finger clear in front of +Z while moving to x = -0.020*s
    for (int i = 0; i < 40; ++i) {
        world.robot().setIndexTipTarget(side, Vec3{-0.020 * s, 0.0195, 0.052});
        world.step(PhysicsWorld::kDt, true);
    }
    // 2b. Press onto +Z face at (-0.020*s, 0.0195, 0.0355)
    for (int i = 0; i < 20; ++i) {
        const double alpha = static_cast<double>(i + 1) / 20.0;
        world.robot().setIndexTipTarget(side, Vec3{-0.020 * s, 0.0195, 0.046 - 0.0105 * alpha});
        world.step(PhysicsWorld::kDt, true);
    }

    // 2c. Sweep in cube-local frame across +Z face into Thumb (+s*X), gently cupping palm
    //     toward (-s*X, +Z) with slight wrist yaw to counter base slip and keep Index in workspace.
    const Quat cupQuat = (cube::axisAngleToQuat(Vec3{0.0, s, 0.0}, 0.14) *
                          cube::axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, 0.14) *
                          cube::axisAngleToQuat(Vec3{0.0, 0.0, s}, 0.16)).normalized();
    constexpr int kSweepSteps = 640;
    int stageBStart = -1;
    for (int i = 0; i < kSweepSteps && world.telemetry().physicalTurnsCommitted == 0; ++i) {
        const double curTheta = (cb.mechanics.activeAxis() == 0) ? std::abs(cb.mechanics.theta()) : 0.0;
        if (stageBStart < 0 && i >= 380 && curTheta >= 0.72) {
            stageBStart = i;
        }
        Vec3 tipCube;
        Vec3 velCube;
        Quat targetPalmQuat = (stageBStart < 0)
            ? cube::slerp(Quat::identity(), cupQuat, std::min(1.0, (i + 1) / 140.0))
            : cube::slerp(cupQuat, Quat::identity(), std::min(1.0, (i - stageBStart) / 160.0));
        if (stageBStart < 0) {
            if (i < 62) {
                const double u = static_cast<double>(i + 1) / 62.0;
                tipCube = Vec3{(-0.020 + 0.014 * u) * s, 0.0195, 0.0350 - 0.0015 * u};
                velCube = Vec3{0.26 * s, -0.05, -0.02};
            } else {
                const double u = static_cast<double>(i - 61) / 360.0;
                const double ang = std::min(cube::kHalfPi + 0.55,
                                            std::max(0.18 + u * 1.45, curTheta + 0.25));
                const double c = std::cos(ang);
                const double sn = std::sin(ang);
                const double rx = -0.015 * c + 0.0315 * sn;
                const double rz =  0.015 * sn + 0.0315 * c;
                const double y = 0.0195 + 0.004 * std::min(1.0, ang / cube::kHalfPi);
                tipCube = Vec3{rx * s, y, rz};
                velCube = Vec3{0.28 * s, -0.05, -0.02};
            }
        } else {
            const int dtB = i - stageBStart;
            if (dtB < 25) {
                // Stage B0: lift straight up above cube
                tipCube = Vec3{0.020 * s, 0.050, 0.024};
                velCube = Vec3{0.0, 0.0, 0.0};
            } else if (dtB < 55) {
                // Stage B1: swing well forward & high above cube (z=0.058, y=0.048)
                tipCube = Vec3{-0.010 * s, 0.048, 0.058};
                velCube = Vec3{0.0, 0.0, 0.0};
            } else if (dtB < 85) {
                // Stage B2: move left while staying well in front (z=0.058 > 0.0486)
                tipCube = Vec3{-0.028 * s, 0.023, 0.058};
                velCube = Vec3{0.0, 0.0, 0.0};
            } else if (dtB < 105) {
                // Stage B3: step back onto -s*X side of protruding corner
                tipCube = Vec3{-0.026 * s, 0.021, 0.040};
                velCube = Vec3{0.0, 0.0, -0.25};
            } else {
                // Stage B4: push protruding corner in +s*X from ~50 deg -> 90 deg commit
                const double u = std::min(1.0, static_cast<double>(dtB - 105) / 90.0);
                tipCube = Vec3{(-0.026 + 0.050 * u) * s, 0.022, 0.038 - 0.004 * u};
                velCube = Vec3{0.42 * s, -0.04, -0.02};
            }
        }
        const auto& fk = world.robot().sideFK(side);
        const Vec3 tipWorld = cb.pos + cb.quat.rotate(tipCube);
        const Vec3 velWorld = cb.quat.rotate(velCube);
        const Vec3 tipHand = fk.handRot.transpose() * (tipWorld - fk.handPos);
        const Vec3 velHand = fk.handRot.transpose() * velWorld;
        world.robot().setIndexTipTarget(side, tipHand, velHand);
        world.robot().setPalmTarget(side, handPos, targetPalmQuat);
        world.step(PhysicsWorld::kDt, true);
    }

    // Retract index to parked grip pose and let magnetic detent settle
    world.robot().setPalmTarget(side, handPos, Quat::identity());
    world.robot().gripBasePose(side, 1.0);
    for (int i = 0; i < 80; ++i) {
        world.step(PhysicsWorld::kDt, true);
    }

    CubeState expectedState;
    expectedState.applyMove(expectedMove);

    const auto& t = world.telemetry();
    const auto& ig = t.integrity;
    assert(t.physicalTurnsCommitted == 1);
    assert(cb.mechanics.state() == expectedState);
    assert(std::abs(cb.mechanics.theta()) <= CubeMechanics::kEpsLock);
    assert(ig.zeroContactTurns == 0);
    assert(ig.directStateMutations == 0);
    assert(ig.fkAlignmentViolations == 0);
    assert(ig.jointLimitViolations == 0);
    assert(ig.coneViolations == 0);
    assert(ig.poseSnapViolations == 0);
    assert(ig.passed);

    std::cout << "[M2] 3. Physical single-handed turn (side=" << side
              << ", move=" << cube::moveToString(expectedMove)
              << ") passed (theta=" << cb.mechanics.theta()
              << ", turns=" << t.physicalTurnsCommitted << ")\n";
}

void testSub45DetentSnapBack() {
    PhysicsWorld world;
    world.reset(1);

    const Vec3 leftPos{+0.20, 0.90, 0.30};
    const Vec3 idlePos{-0.35, 0.85, 0.10};
    world.robot().reset(leftPos, Quat::identity(), idlePos, Quat::identity());
    world.robot().setPalmTarget(0, leftPos, Quat::identity());
    world.robot().setPalmTarget(1, idlePos, Quat::identity());
    world.robot().openHand(1);

    CubeBody& cb = world.cube(0);
    cb.pos = leftPos;
    cb.quat = Quat::identity();
    cb.vel = Vec3{0.0, 0.0, 0.0};
    cb.omega = Vec3{0.0, 0.0, 0.0};
    cb.mechanics.reset(CubeState{});

    auto grip = RobotModel::gripBaseAngles(0.89);
    grip[1] = 0.04;
    world.robot().setFingerTargets(0, grip);
    for (int i = 0; i < 100; ++i) {
        world.step(PhysicsWorld::kDt, true);
    }

    // Approach and nudge U layer partially (< 45 deg), then open hand
    for (int i = 0; i < 40; ++i) {
        world.robot().setIndexTipTarget(0, Vec3{-0.020, 0.0195, 0.052});
        world.step(PhysicsWorld::kDt, true);
    }
    for (int i = 0; i < 20; ++i) {
        const double alpha = static_cast<double>(i + 1) / 20.0;
        world.robot().setIndexTipTarget(0, Vec3{-0.020, 0.0195, 0.046 - 0.0105 * alpha});
        world.step(PhysicsWorld::kDt, true);
    }

    const Quat cupQuat = (cube::axisAngleToQuat(Vec3{0.0, 1.0, 0.0}, 0.14) *
                          cube::axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, 0.14) *
                          cube::axisAngleToQuat(Vec3{0.0, 0.0, 1.0}, 0.16)).normalized();

    double maxTheta = 0.0;
    for (int i = 0; i < 320; ++i) {
        const double curTheta = (cb.mechanics.activeAxis() == 0) ? std::abs(cb.mechanics.theta()) : 0.0;
        Vec3 tipCube;
        Vec3 velCube;
        if (i < 62) {
            const double u = static_cast<double>(i + 1) / 62.0;
            tipCube = Vec3{-0.020 + 0.014 * u, 0.0195, 0.0350 - 0.0015 * u};
            velCube = Vec3{0.26, -0.05, -0.02};
        } else {
            const double u = static_cast<double>(i - 61) / 360.0;
            const double ang = std::min(cube::kHalfPi + 0.55,
                                        std::max(0.18 + u * 1.45, curTheta + 0.25));
            const double c = std::cos(ang);
            const double sn = std::sin(ang);
            tipCube = Vec3{-0.015 * c + 0.0315 * sn,
                           0.0195 + 0.004 * std::min(1.0, ang / cube::kHalfPi),
                           0.015 * sn + 0.0315 * c};
            velCube = Vec3{0.28, -0.05, -0.02};
        }
        const auto& fk = world.robot().sideFK(0);
        const Vec3 tipWorld = cb.pos + cb.quat.rotate(tipCube);
        const Vec3 velWorld = cb.quat.rotate(velCube);
        const Vec3 tipHand = fk.handRot.transpose() * (tipWorld - fk.handPos);
        const Vec3 velHand = fk.handRot.transpose() * velWorld;
        world.robot().setIndexTipTarget(0, tipHand, velHand);
        world.robot().setPalmTarget(0, leftPos, cube::slerp(Quat::identity(), cupQuat, std::min(1.0, (i + 1) / 140.0)));
        world.step(PhysicsWorld::kDt, true);
        if (cb.mechanics.activeAxis() == 0) {
            maxTheta = std::max(maxTheta, std::abs(cb.mechanics.theta()));
        }
        if (maxTheta >= 0.22) break; // Clearly displaced, well below pi/4 (~0.785)
    }
    assert(maxTheta > 0.10);
    assert(maxTheta < CubeMechanics::kArmAngle);

    // Release fingers & let magnetic detent pull theta back inside +/-eps_lock (< 0.025 rad)
    world.robot().setPalmTarget(0, leftPos, Quat::identity());
    world.robot().openHand(0);
    for (int i = 0; i < 150; ++i) {
        world.step(PhysicsWorld::kDt, false);
    }

    assert(std::abs(cb.mechanics.theta()) <= CubeMechanics::kEpsLock);
    assert(std::abs(cb.mechanics.theta()) < 0.025);
    assert(world.telemetry().physicalTurnsCommitted == 0);
    assert(cb.mechanics.state() == CubeState{});
    assert(world.telemetry().integrity.passed);

    std::cout << "[M2] 4. Sub-45 detent snap-back passed (maxTheta=" << maxTheta
              << ", finalTheta=" << cb.mechanics.theta() << ")\n";

    // F2 Regression: quasi-static release from 0.65..0.72 rad (37..41 deg, < pi/4) snaps cleanly back
    struct Sub45Case { int axis; double target; };
    for (const Sub45Case& c : {Sub45Case{0, +0.69}, Sub45Case{0, -0.69}, Sub45Case{3, +0.69}, Sub45Case{3, -0.69}}) {
        CubeMechanics mech;
        mech.reset(CubeState{});
        for (int i = 0; i < 300; ++i) {
            const double ref = c.target * std::min(1.0, static_cast<double>(i + 1) / 180.0);
            const double err = ref - mech.theta();
            const double tau = std::clamp(0.25 * err - 0.006 * mech.thetaDot(), -0.025, 0.025);
            std::array<double, 6> tl{}, tt{}, th{};
            tl[c.axis] = tau;
            th[c.axis] = tau;
            mech.step(PhysicsWorld::kDt, tl, tt, th);
            if (i >= 220 && std::abs(c.target - mech.theta()) < 0.02 && std::abs(mech.thetaDot()) < 0.05) break;
        }
        assert(mech.activeAxis() == c.axis);
        assert(std::abs(mech.theta()) >= 0.65 && std::abs(mech.theta()) <= 0.72);
        assert(std::abs(mech.theta()) < CubeMechanics::kArmAngle);

        const std::array<double, 6> zero{};
        for (int i = 0; i < 200; ++i) { // 0.20 s zero-torque release
            mech.step(PhysicsWorld::kDt, zero, zero, zero);
        }
        assert(mech.physicalTurnsCommitted() == 0);
        assert(std::abs(mech.theta()) <= CubeMechanics::kEpsLock);
        assert(!mech.isOrthogonallyLocked());
        assert(mech.state() == CubeState{});
    }
    std::cout << "[M2] 4b. Sub-45 quasi-static 0.69 rad detent snap-back regression passed\n";
}

void testOrthogonalInterlockAndRecovery() {
    CubeMechanics mech;
    mech.reset(CubeState{});

    // 1. Displace axis 0 (U) past kEpsLock
    std::array<double, 6> tl{}, tt{}, th{};
    tl[0] = 0.08;
    th[0] = 0.08;
    for (int i = 0; i < 40 && std::abs(mech.theta()) <= 0.15; ++i) {
        mech.step(0.001, tl, tt, th);
    }
    assert(mech.activeAxis() == 0);
    assert(std::abs(mech.theta()) > CubeMechanics::kEpsLock);
    assert(mech.isOrthogonallyLocked());

    // 2. Attempt torque on orthogonal axis 3 (R) while axis 0 is locked
    std::array<double, 6> orthoTl{}, orthoTt{}, orthoTh{};
    orthoTl[3] = 0.15;
    orthoTh[3] = 0.15;
    mech.step(0.001, orthoTl, orthoTt, orthoTh);
    assert(mech.interlockBlockedThisStep());
    assert(mech.activeAxis() == 0);

    // 3. Complete the +90 deg commit on axis 0
    bool committed = false;
    for (int i = 0; i < 200; ++i) {
        mech.step(0.001, tl, tt, th);
        if (mech.committedThisStep()) {
            committed = true;
            break;
        }
    }
    assert(committed);

    // 4. Release torque and verify post-commit recovery inside +/- kEpsLock in < 0.08 s
    const std::array<double, 6> zero{};
    int settleSteps = -1;
    for (int i = 1; i <= 80; ++i) {
        mech.step(0.001, zero, zero, zero);
        if (!mech.isOrthogonallyLocked()) {
            settleSteps = i;
            break;
        }
    }
    assert(settleSteps > 0);
    assert(settleSteps * 0.001 < 0.08);
    assert(!mech.isOrthogonallyLocked());
    assert(std::abs(mech.theta()) <= CubeMechanics::kEpsLock);

    std::cout << "[M2] 5. Orthogonal interlock & post-commit recovery passed (settleTime="
              << (settleSteps * 0.001) << " s)\n";
}

void testControlledSpinFlightArrivalAccuracy() {
    PhysicsWorld world;
    world.reset(1);

    // Park hands well away from flight corridor
    world.robot().reset(Vec3{+0.40, 0.70, 0.0}, Quat::identity(),
                        Vec3{-0.40, 0.70, 0.0}, Quat::identity());

    constexpr double kTFlight = 0.81;
    constexpr int kSteps = 810;
    const Vec3 p0{+0.16, 1.16, 0.30};
    const Vec3 pTarget{-0.20, 1.12, 0.30};

    // Exact symplectic Euler ballistic launch velocity accounting for discrete half-step gravity:
    // After N steps of v += g*dt; x += v*dt:
    // x_N = p0 + N*dt*v0 + 0.5*N*(N+1)*dt^2*g
    const double dt = PhysicsWorld::kDt;
    const Vec3 gravSum = PhysicsWorld::kGravity * (0.5 * kSteps * (kSteps + 1) * dt * dt);
    const Vec3 v0 = (pTarget - p0 - gravSum) / kTFlight;

    const Mat3 RStart = cube::quatToMat3(cube::axisAngleToQuat(Vec3{1.0, -1.0, 2.0}.normalized(), 0.5));
    const Mat3 RTarget =
        cube::quatToMat3(cube::axisAngleToQuat(Vec3{0.0, 1.0, 0.0}, cube::kHalfPi)) *
        cube::quatToMat3(cube::axisAngleToQuat(Vec3{1.0, 0.0, 0.0}, cube::kHalfPi));

    const Mat3 dR = RTarget * RStart.transpose();
    Vec3 rotAxis{1.0, 0.0, 0.0};
    double phi = 0.0;
    cube::quatToAxisAngle(cube::mat3ToQuat(dR), rotAxis, phi);
    const Vec3 omega0 = rotAxis * (phi / kTFlight);

    CubeBody& cb = world.cube(0);
    cb.pos = p0;
    cb.quat = cube::mat3ToQuat(RStart);
    cb.vel = v0;
    cb.omega = omega0;

    for (int i = 0; i < kSteps; ++i) {
        world.step(dt, false);
        assert(world.lastContacts().empty());
    }

    const double posErr = (cb.pos - pTarget).norm();
    const double angErr = cube::quatAngle(cb.quat, cube::mat3ToQuat(RTarget));
    assert(posErr < 1e-3);
    assert(angErr < 1e-3);
    assert(world.telemetry().integrity.passed);

    std::cout << "[M2] 6. Controlled-spin flight arrival accuracy passed (posErr="
              << posErr << " m, angErr=" << angErr << " rad)\n";
}

} // namespace

int main() {
    testFreeFlightMomentumConservation();
    testIsolatedDropAndFloorBounce();
    runSingleHandedTurnTest(0, Move::Up); // Left hand +90 deg (U')
    runSingleHandedTurnTest(1, Move::U);  // Right hand -90 deg (U)
    testSub45DetentSnapBack();
    testOrthogonalInterlockAndRecovery();
    testControlledSpinFlightArrivalAccuracy();
    std::cout << "All M2 physics integrity tests passed!\n";
    return 0;
}
