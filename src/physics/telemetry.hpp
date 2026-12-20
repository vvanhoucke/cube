#pragma once

#include "physics/contact_solver.hpp"
#include "robot/robot_model.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace cube {

struct IntegrityMetrics {
    bool passed = true;
    int poseSnapViolations = 0;
    int directStateMutations = 0;
    int zeroContactTurns = 0;
    int coneViolations = 0;
    int fkAlignmentViolations = 0;
    double maxFreeflightAccelErr = 0.0;
    double maxMomentumResidual = 0.0;
    double maxAngularMomentumResidual = 0.0;
    int jointLimitViolations = 0;
};

struct TelemetrySnapshot {
    double simTime = 0.0;
    uint64_t steps = 0;
    int drops = 0;
    int multiplexes = 0;
    int catches = 0;
    int throws = 0;
    int physicalTurnsCommitted = 0;
    bool allSolved = false;
    std::array<bool, 3> cubesSolved{false, false, false};
    std::array<int, 3> cubesSolvedFaces{0, 0, 0};
    IntegrityMetrics integrity{};
};

class TelemetryAuditor {
public:
    static constexpr double kDropHeightThreshold = 0.35;

    TelemetryAuditor();

    void reset();

    void recordStep(double dt,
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
                    bool checkCascadeDrops = true);

    void addCatch() { ++snap_.catches; }
    void addThrow() { ++snap_.throws; }
    void addMissedCatchDrop() { ++snap_.drops; }
    void setCascadeCounters(int catches, int throws) {
        snap_.catches = catches;
        snap_.throws = throws;
    }

    const TelemetrySnapshot& snapshot() const { return snap_; }

private:
    TelemetrySnapshot snap_{};
    std::array<bool, 3> cubeInDrop_{false, false, false};
};

} // namespace cube
