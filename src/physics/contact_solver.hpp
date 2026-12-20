#pragma once

#include "cube/cube_mechanics.hpp"
#include "math/vec_math.hpp"
#include "robot/robot_model.hpp"
#include <array>
#include <vector>

namespace cube {

struct CubeBody {
    int id = 0;
    Vec3 pos{0.0, 0.0, 0.0};
    Quat quat = Quat::identity();
    Vec3 vel{0.0, 0.0, 0.0};
    Vec3 omega{0.0, 0.0, 0.0};
    CubeMechanics mechanics{};

    static constexpr double kMass = CubeMechanics::kMass;
    static constexpr double kInertia = CubeMechanics::kI0;
};

struct ContactPoint {
    Vec3 pos{0.0, 0.0, 0.0};
    Vec3 normal{0.0, 1.0, 0.0};  // Points into cubeId
    Vec3 impulse{0.0, 0.0, 0.0}; // Applied to cubeId (and -impulse to otherCubeId / robot)
    Vec3 force{0.0, 0.0, 0.0};   // impulse / dt
    double penetration = 0.0;
    double mu = 1.0;
    double restitution = 0.04;
    int cubeId = -1;
    int otherCubeId = -1; // >= 0 for cube-cube contact
    int cubieIdx = -1;    // 0..25 for hand-cubie contact
    int hand = -1;        // 0 = Left, 1 = Right, -1 = Floor or Cube-Cube
    int linkBodyId = -1;  // -1 = Palm, 0..7 = Finger capsule
};

class ContactSolver {
public:
    static constexpr int kPgsIterations = 14;
    static constexpr double kBaumgarteBeta = 0.15;
    static constexpr double kPenSlop = 0.0002;
    static constexpr double kDetectMargin = 0.0002;
    static constexpr double kFloorMu = 0.6;
    static constexpr double kFloorRestitution = 0.25;
    static constexpr double kCubeCubeMu = 0.5;
    static constexpr double kCubeCubeRestitution = 0.15;

    void detectAndSolve(double dt,
                        CubeBody* cubes,
                        int numCubes,
                        RobotModel& robot,
                        std::vector<ContactPoint>& outContacts,
                        std::array<Vec3, 3>& outTotalLinearImpulse,
                        std::array<Vec3, 3>& outTotalAngularImpulse);

    void detectAndSolve(double dt,
                        std::array<CubeBody, 3>& cubes,
                        RobotModel& robot,
                        std::vector<ContactPoint>& outContacts,
                        std::array<Vec3, 3>& outTotalLinearImpulse,
                        std::array<Vec3, 3>& outTotalAngularImpulse);
};

} // namespace cube
