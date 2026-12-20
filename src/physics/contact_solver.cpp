#include "physics/contact_solver.hpp"
#include <algorithm>
#include <cmath>

namespace cube {

namespace {

struct ContactWork {
    Vec3 rA{};
    Vec3 rB{};
    Vec3 t1{};
    Vec3 t2{};
    std::array<Vec3, RobotModel::kDofsPerSide> JCols{};
    double kNN = 1.0;
    double kT1 = 1.0;
    double kT2 = 1.0;
    double vNTarget = 0.0;
    double jN = 0.0;
    double jT1 = 0.0;
    double jT2 = 0.0;
    bool inActiveLayer = false;
    Vec3 layerAxisWorld{0.0, 1.0, 0.0};
    double layerThetaDot = 0.0;
};

inline Mat3 cubePointCompliance(const Vec3& r, double invMass, double invInertia) {
    // (1/m)*I - (1/I_0) * skew(r)^2
    // Notice (-skew(r)^2) * d = r x (d x r) = |r|^2 d - (r . d) r
    const double r2 = r.normSq();
    return Mat3(
        invMass + invInertia * (r2 - r.x * r.x), -invInertia * r.x * r.y, -invInertia * r.x * r.z,
        -invInertia * r.y * r.x, invMass + invInertia * (r2 - r.y * r.y), -invInertia * r.y * r.z,
        -invInertia * r.z * r.x, -invInertia * r.z * r.y, invMass + invInertia * (r2 - r.z * r.z)
    );
}

} // namespace

void ContactSolver::detectAndSolve(double dt,
                                   std::array<CubeBody, 3>& cubes,
                                   RobotModel& robot,
                                   std::vector<ContactPoint>& outContacts,
                                   std::array<Vec3, 3>& outTotalLinearImpulse,
                                   std::array<Vec3, 3>& outTotalAngularImpulse) {
    detectAndSolve(dt, cubes.data(), 3, robot, outContacts,
                   outTotalLinearImpulse, outTotalAngularImpulse);
}

void ContactSolver::detectAndSolve(double dt,
                                   CubeBody* cubes,
                                   int numCubes,
                                   RobotModel& robot,
                                   std::vector<ContactPoint>& outContacts,
                                   std::array<Vec3, 3>& outTotalLinearImpulse,
                                   std::array<Vec3, 3>& outTotalAngularImpulse) {
    outContacts.clear();
    for (int i = 0; i < 3; ++i) {
        outTotalLinearImpulse[i] = Vec3{0.0, 0.0, 0.0};
        outTotalAngularImpulse[i] = Vec3{0.0, 0.0, 0.0};
    }
    if (dt <= 0.0 || !cubes || numCubes <= 0) return;

    // 1. Collision Detection
    const Vec3 cubieHalf{
        CubeMechanics::kCubieHalfExtent,
        CubeMechanics::kCubieHalfExtent,
        CubeMechanics::kCubieHalfExtent
    };
    const Vec3 cubeOuterHalf{
        CubeMechanics::kHalfExtent,
        CubeMechanics::kHalfExtent,
        CubeMechanics::kHalfExtent
    };

    std::array<OBB, CubeState::kNumCubies> cubieOBBs{};

    for (int c = 0; c < numCubes; ++c) {
        const CubeBody& cb = cubes[c];
        bool cubiesBuilt = false;

        auto ensureCubies = [&]() {
            if (cubiesBuilt) return;
            for (int k = 0; k < CubeState::kNumCubies; ++k) {
                Vec3 pCubie;
                Quat qCubie;
                cb.mechanics.getCubieWorldPose(k, cb.pos, cb.quat, pCubie, qCubie);
                cubieOBBs[k] = OBB::fromPose(pCubie, qCubie, cubieHalf);
            }
            cubiesBuilt = true;
        };

        // 1a. Hand (palm + 8 finger capsules) vs 26 cubies
        for (int side = 0; side < RobotModel::kNumSides; ++side) {
            const SideKinematics& fk = robot.sideFK(side);
            if ((cb.pos - fk.handPos).normSq() > 0.16 * 0.16) continue;

            ensureCubies();

            // Palm OBB vs 26 cubies
            for (int k = 0; k < CubeState::kNumCubies; ++k) {
                if ((fk.palmOBB.center - cubieOBBs[k].center).normSq() > 0.068 * 0.068) continue;
                Vec3 normal, contactPt;
                double pen = 0.0;
                if (obbVsOBB(fk.palmOBB, cubieOBBs[k], kDetectMargin, normal, pen, contactPt)) {
                    ContactPoint cp{};
                    cp.pos = contactPt;
                    cp.normal = normal; // From palm into cubie
                    cp.penetration = pen;
                    cp.mu = RobotModel::kSiliconeMuS;
                    cp.restitution = RobotModel::kSiliconeRestitution;
                    cp.cubeId = c;
                    cp.otherCubeId = -1;
                    cp.cubieIdx = k;
                    cp.hand = side;
                    cp.linkBodyId = -1;
                    outContacts.push_back(cp);
                }
            }

            // Finger capsules (+ tip spheres) vs 26 cubies
            for (int f = 0; f < SideKinematics::kNumFingerCapsules; ++f) {
                const FingerCapsule& cap = fk.fingerCapsules[f];
                const double cullRad = 0.5 * cap.len + cap.radius + 0.018;
                for (int k = 0; k < CubeState::kNumCubies; ++k) {
                    if ((cap.center - cubieOBBs[k].center).normSq() > cullRad * cullRad) continue;
                    Vec3 normal, contactPt;
                    double pen = 0.0;
                    if (capsuleVsOBB(cap.segA, cap.segB, cap.radius, cubieOBBs[k],
                                     kDetectMargin, normal, pen, contactPt)) {
                        ContactPoint cp{};
                        cp.pos = contactPt;
                        cp.normal = normal; // From capsule into cubie
                        cp.penetration = pen;
                        cp.mu = RobotModel::kSiliconeMuS;
                        cp.restitution = RobotModel::kSiliconeRestitution;
                        cp.cubeId = c;
                        cp.otherCubeId = -1;
                        cp.cubieIdx = k;
                        cp.hand = side;
                        cp.linkBodyId = cap.bodyId;
                        outContacts.push_back(cp);
                    }
                }
            }
        }

        // 1b. Cube vs Floor (y = 0.0) outer 8 OBB corners
        if (cb.pos.y <= 0.065) {
            const OBB outerOBB = OBB::fromPose(cb.pos, cb.quat, cubeOuterHalf);
            const auto corners = obbCorners(outerOBB);
            for (const Vec3& corner : corners) {
                if (corner.y <= kDetectMargin) {
                    ContactPoint cp{};
                    cp.pos = corner;
                    cp.normal = Vec3{0.0, 1.0, 0.0};
                    cp.penetration = -corner.y;
                    cp.mu = kFloorMu;
                    cp.restitution = kFloorRestitution;
                    cp.cubeId = c;
                    cp.otherCubeId = -1;
                    cp.cubieIdx = -1;
                    cp.hand = -1;
                    cp.linkBodyId = -1;
                    outContacts.push_back(cp);
                }
            }
        }
    }

    // 1c. Cube vs Cube OBB pairs
    for (int a = 0; a < numCubes; ++a) {
        for (int b = a + 1; b < numCubes; ++b) {
            if ((cubes[a].pos - cubes[b].pos).normSq() > 0.11 * 0.11) continue;
            const OBB obbA = OBB::fromPose(cubes[a].pos, cubes[a].quat, cubeOuterHalf);
            const OBB obbB = OBB::fromPose(cubes[b].pos, cubes[b].quat, cubeOuterHalf);
            Vec3 normal, contactPt;
            double pen = 0.0;
            if (obbVsOBB(obbA, obbB, kDetectMargin, normal, pen, contactPt)) {
                ContactPoint cp{};
                cp.pos = contactPt;
                cp.normal = normal; // From A into B (cubeId = b receives +j_c, otherCubeId = a receives -j_c)
                cp.penetration = pen;
                cp.mu = kCubeCubeMu;
                cp.restitution = kCubeCubeRestitution;
                cp.cubeId = b;
                cp.otherCubeId = a;
                cp.cubieIdx = -1;
                cp.hand = -1;
                cp.linkBodyId = -1;
                outContacts.push_back(cp);
            }
        }
    }

    if (outContacts.empty()) return;

    // 2. Prepare PGS solver work structures
    const int nContacts = static_cast<int>(outContacts.size());
    std::vector<ContactWork> work(nContacts);

    const double invM = 1.0 / CubeBody::kMass;
    const double invI = 1.0 / CubeBody::kInertia;
    const double invIEffLayer = 1.0 / CubeMechanics::kIEffLayer;
    const auto& jInertias = RobotModel::jointInertia();

    for (int i = 0; i < nContacts; ++i) {
        const ContactPoint& cp = outContacts[i];
        ContactWork& w = work[i];
        const CubeBody& cbA = cubes[cp.cubeId];

        w.rA = cp.pos - cbA.pos;
        orthonormalBasis(cp.normal, w.t1, w.t2);

        Mat3 K = cubePointCompliance(w.rA, invM, invI);

        if (cp.otherCubeId >= 0) {
            w.rB = cp.pos - cubes[cp.otherCubeId].pos;
            K = K + cubePointCompliance(w.rB, invM, invI);
        }

        if (cp.hand >= 0) {
            robot.computeContactJacobian(cp.hand, cp.linkBodyId, cp.pos, w.JCols);
            // Add articulated hand joint compliance W_hand = J * M_joint^{-1} * J^T
            for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
                const Vec3& cJ = w.JCols[j];
                if (cJ.normSq() <= 0.0) continue;
                const double invMj = 1.0 / jInertias[j];
                K(0, 0) += invMj * cJ.x * cJ.x;
                K(0, 1) += invMj * cJ.x * cJ.y;
                K(0, 2) += invMj * cJ.x * cJ.z;
                K(1, 0) += invMj * cJ.y * cJ.x;
                K(1, 1) += invMj * cJ.y * cJ.y;
                K(1, 2) += invMj * cJ.y * cJ.z;
                K(2, 0) += invMj * cJ.z * cJ.x;
                K(2, 1) += invMj * cJ.z * cJ.y;
                K(2, 2) += invMj * cJ.z * cJ.z;
            }
        }

        // Active rotating layer coupling (surface velocity + effective layer compliance)
        const int actAxis = cbA.mechanics.activeAxis();
        if (actAxis >= 0 && cp.cubieIdx >= 0 && cbA.mechanics.isCubieInLayer(cp.cubieIdx, actAxis)) {
            w.inActiveLayer = true;
            w.layerAxisWorld = cbA.quat.rotate(faceNormalVec3(actAxis)).normalized();
            w.layerThetaDot = cbA.mechanics.thetaDot();
            const Vec3 lever = cross(w.layerAxisWorld, w.rA);
            K(0, 0) += invIEffLayer * lever.x * lever.x;
            K(0, 1) += invIEffLayer * lever.x * lever.y;
            K(0, 2) += invIEffLayer * lever.x * lever.z;
            K(1, 0) += invIEffLayer * lever.y * lever.x;
            K(1, 1) += invIEffLayer * lever.y * lever.y;
            K(1, 2) += invIEffLayer * lever.y * lever.z;
            K(2, 0) += invIEffLayer * lever.z * lever.x;
            K(2, 1) += invIEffLayer * lever.z * lever.y;
            K(2, 2) += invIEffLayer * lever.z * lever.z;
        }

        w.kNN = std::max(1e-12, dot(cp.normal, K * cp.normal));
        w.kT1 = std::max(1e-12, dot(w.t1, K * w.t1));
        w.kT2 = std::max(1e-12, dot(w.t2, K * w.t2));

        // Initial pre-solve relative velocity for restitution & Baumgarte bias
        Vec3 vA = cbA.vel + cross(cbA.omega, w.rA);
        if (w.inActiveLayer) {
            vA += cross(w.layerAxisWorld * w.layerThetaDot, w.rA);
        }
        Vec3 vB{0.0, 0.0, 0.0};
        if (cp.hand >= 0) {
            const auto& qDot = robot.sideState(cp.hand).qDot;
            for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
                vB += w.JCols[j] * qDot[j];
            }
        } else if (cp.otherCubeId >= 0) {
            const CubeBody& cbB = cubes[cp.otherCubeId];
            vB = cbB.vel + cross(cbB.omega, w.rB);
        }

        const double vN0 = dot(vA - vB, cp.normal);
        if (cp.penetration >= 0.0) {
            const double vRest = (vN0 < -0.15) ? (-cp.restitution * vN0) : 0.0;
            const double vBias = (kBaumgarteBeta / dt) * std::max(0.0, cp.penetration - kPenSlop);
            w.vNTarget = std::max(vRest, vBias);
        } else {
            // Speculative contact inside margin [-kDetectMargin, 0)
            const double vToContact = cp.penetration / dt;
            if (vN0 < vToContact - 0.15) {
                w.vNTarget = -cp.restitution * (vN0 - vToContact);
            } else {
                w.vNTarget = vToContact;
            }
        }
    }

    // 3. Projected Gauss-Seidel (14 iterations)
    for (int iter = 0; iter < kPgsIterations; ++iter) {
        for (int i = 0; i < nContacts; ++i) {
            const ContactPoint& cp = outContacts[i];
            ContactWork& w = work[i];
            CubeBody& cbA = cubes[cp.cubeId];

            auto computeVRel = [&]() -> Vec3 {
                Vec3 vA = cbA.vel + cross(cbA.omega, w.rA);
                if (w.inActiveLayer) {
                    vA += cross(w.layerAxisWorld * w.layerThetaDot, w.rA);
                }
                Vec3 vB{0.0, 0.0, 0.0};
                if (cp.hand >= 0) {
                    const auto& qDot = robot.sideState(cp.hand).qDot;
                    for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
                        vB += w.JCols[j] * qDot[j];
                    }
                } else if (cp.otherCubeId >= 0) {
                    const CubeBody& cbB = cubes[cp.otherCubeId];
                    vB = cbB.vel + cross(cbB.omega, w.rB);
                }
                return vA - vB;
            };

            auto applyDeltaImpulse = [&](const Vec3& dj) {
                if (dj.normSq() == 0.0) return;
                cbA.vel += dj * invM;
                cbA.omega += cross(w.rA, dj) * invI;
                if (w.inActiveLayer) {
                    const double dThetaDot = dot(cross(w.rA, dj), w.layerAxisWorld) * invIEffLayer;
                    w.layerThetaDot += dThetaDot;
                }
                if (cp.hand >= 0) {
                    auto& qDot = robot.sideStateMut(cp.hand).qDot;
                    for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
                        const double tauImp = dot(w.JCols[j], dj);
                        if (tauImp != 0.0) {
                            qDot[j] -= tauImp / jInertias[j];
                        }
                    }
                } else if (cp.otherCubeId >= 0) {
                    CubeBody& cbB = cubes[cp.otherCubeId];
                    cbB.vel -= dj * invM;
                    cbB.omega -= cross(w.rB, dj) * invI;
                }
            };

            // Normal impulse update
            {
                const Vec3 vRel = computeVRel();
                const double djN_raw = (w.vNTarget - dot(vRel, cp.normal)) / w.kNN;
                const double jN_new = std::max(0.0, w.jN + djN_raw);
                const double djN = jN_new - w.jN;
                w.jN = jN_new;
                applyDeltaImpulse(cp.normal * djN);
            }

            // Coupled 2D tangential Coulomb friction cone update
            {
                const Vec3 vRel = computeVRel();
                const double djT1 = -dot(vRel, w.t1) / w.kT1;
                const double djT2 = -dot(vRel, w.t2) / w.kT2;
                double candT1 = w.jT1 + djT1;
                double candT2 = w.jT2 + djT2;

                const double maxJT = cp.mu * w.jN;
                const double normJT = std::hypot(candT1, candT2);
                if (normJT > maxJT) {
                    if (maxJT <= 0.0) {
                        candT1 = 0.0;
                        candT2 = 0.0;
                    } else {
                        const double scale = maxJT / normJT;
                        candT1 *= scale;
                        candT2 *= scale;
                    }
                }

                const double d1 = candT1 - w.jT1;
                const double d2 = candT2 - w.jT2;
                w.jT1 = candT1;
                w.jT2 = candT2;
                applyDeltaImpulse(w.t1 * d1 + w.t2 * d2);
            }
        }
    }

    // Clamp robot joint velocities to bounds after PGS reaction impulses
    const auto& vMax = RobotModel::jointVelMax();
    for (int side = 0; side < RobotModel::kNumSides; ++side) {
        auto& qDot = robot.sideStateMut(side).qDot;
        for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
            qDot[j] = std::clamp(qDot[j], -vMax[j], vMax[j]);
        }
    }

    // 4. Write final impulses, forces, and per-cube totals
    const double invDt = 1.0 / dt;
    for (int i = 0; i < nContacts; ++i) {
        ContactPoint& cp = outContacts[i];
        const ContactWork& w = work[i];
        const Vec3 imp = cp.normal * w.jN + w.t1 * w.jT1 + w.t2 * w.jT2;
        cp.impulse = imp;
        cp.force = imp * invDt;

        outTotalLinearImpulse[cp.cubeId] += imp;
        outTotalAngularImpulse[cp.cubeId] += cross(w.rA, imp);

        if (cp.otherCubeId >= 0) {
            outTotalLinearImpulse[cp.otherCubeId] -= imp;
            outTotalAngularImpulse[cp.otherCubeId] -= cross(w.rB, imp);
        }
    }
}

} // namespace cube
