#include "physics/physics_world.hpp"
#include <algorithm>

namespace cube {

PhysicsWorld::PhysicsWorld() {
    reset(3);
}

void PhysicsWorld::setActiveCubeCount(int count) {
    activeCubeCount_ = std::clamp(count, 1, 3);
}

void PhysicsWorld::reset(int activeCubeCount) {
    activeCubeCount_ = std::clamp(activeCubeCount, 1, 3);
    for (int i = 0; i < 3; ++i) {
        cubes_[i] = CubeBody{};
        cubes_[i].id = i;
        cubes_[i].mechanics.reset(CubeState{});
    }
    robot_.reset();
    lastContacts_.clear();
    auditor_.reset();
    simTime_ = 0.0;
    stepCount_ = 0;
}

void PhysicsWorld::step(double dt, bool checkCascadeDrops) {
    if (dt <= 0.0) return;

    // 1. Snapshot pre-step state for exact integrity accounting
    std::array<CubeBody, 3> prevCubes = cubes_;
    std::array<std::array<double, RobotModel::kDofsPerSide>, 2> prevQ{
        robot_.sideState(0).q,
        robot_.sideState(1).q
    };

    // 2. Robot PD torques -> pre-contact joint velocities
    robot_.stepPDAndPredict(dt);

    // 3. Apply external gravity to cubes (velocity prediction)
    for (int c = 0; c < activeCubeCount_; ++c) {
        cubes_[c].vel += kGravity * dt;
    }

    // 4. Contact detection + coupled 14-iteration PGS Coulomb friction solver
    std::array<Vec3, 3> totalLinImp{};
    std::array<Vec3, 3> totalAngImp{};
    solver_.detectAndSolve(dt, cubes_.data(), activeCubeCount_, robot_,
                           lastContacts_, totalLinImp, totalAngImp);

    // 5. Symplectic Euler pose integration + exact exponential map + robot FK sync
    for (int c = 0; c < activeCubeCount_; ++c) {
        CubeBody& cb = cubes_[c];
        cb.pos += cb.vel * dt;
        cb.quat = (expMap(cb.omega * dt) * cb.quat).normalized();
    }
    robot_.integratePositions(dt);

    // 6. Accumulate per-contact axial impulses in cube-local frame & step layer mechanics
    std::array<std::array<double, 6>, 3> layerAngImp{};
    std::array<std::array<double, 6>, 3> totalAxisAngImp{};
    std::array<std::array<double, 6>, 3> handLayerAngImp{};

    std::array<Vec3, 6> localNormals{};
    for (int a = 0; a < 6; ++a) {
        localNormals[a] = faceNormalVec3(a);
    }

    for (const ContactPoint& cp : lastContacts_) {
        auto accumForCube = [&](int cubeIdx, const Vec3& impOnCube) {
            if (cubeIdx < 0 || cubeIdx >= activeCubeCount_) return;
            const Vec3 r = cp.pos - prevCubes[cubeIdx].pos;
            const Vec3 tauWorld = cross(r, impOnCube);
            const Vec3 tauLocal = prevCubes[cubeIdx].quat.conjugate().rotate(tauWorld);
            const bool isHand = (cp.hand == 0 || cp.hand == 1);

            for (int a = 0; a < 6; ++a) {
                const double axialImp = dot(tauLocal, localNormals[a]);
                totalAxisAngImp[cubeIdx][a] += axialImp;
                if (cp.cubieIdx >= 0 && cubes_[cubeIdx].mechanics.isCubieInLayer(cp.cubieIdx, a)) {
                    layerAngImp[cubeIdx][a] += axialImp;
                    if (isHand) {
                        handLayerAngImp[cubeIdx][a] += axialImp;
                    }
                }
            }
        };

        accumForCube(cp.cubeId, cp.impulse);
        if (cp.otherCubeId >= 0) {
            accumForCube(cp.otherCubeId, -cp.impulse);
        }
    }

    for (int c = 0; c < activeCubeCount_; ++c) {
        cubes_[c].mechanics.stepWithImpulses(
            dt, layerAngImp[c], totalAxisAngImp[c], handLayerAngImp[c]);
    }

    // 7. Advance simulation clock and record strict physics integrity telemetry
    simTime_ += dt;
    ++stepCount_;

    auditor_.recordStep(dt, simTime_, prevCubes.data(), cubes_.data(), activeCubeCount_,
                        kGravity, totalLinImp, totalAngImp, lastContacts_,
                        robot_, prevQ, checkCascadeDrops);
}

} // namespace cube
