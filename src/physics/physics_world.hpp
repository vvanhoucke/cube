#pragma once

#include "physics/contact_solver.hpp"
#include "physics/telemetry.hpp"
#include "robot/robot_model.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace cube {

class PhysicsWorld {
public:
    static constexpr double kDt = 0.001; // 1000 Hz fixed timestep
    static constexpr Vec3 kGravity{0.0, -9.81, 0.0};

    PhysicsWorld();

    void reset(int activeCubeCount = 3);

    void step(double dt = kDt, bool checkCascadeDrops = true);

    int activeCubeCount() const { return activeCubeCount_; }
    void setActiveCubeCount(int count);

    double simTime() const { return simTime_; }
    uint64_t stepCount() const { return stepCount_; }

    CubeBody& cube(int idx) { return cubes_[idx]; }
    const CubeBody& cube(int idx) const { return cubes_[idx]; }
    std::array<CubeBody, 3>& cubes() { return cubes_; }
    const std::array<CubeBody, 3>& cubes() const { return cubes_; }

    RobotModel& robot() { return robot_; }
    const RobotModel& robot() const { return robot_; }

    TelemetryAuditor& auditor() { return auditor_; }
    const TelemetryAuditor& auditor() const { return auditor_; }
    const TelemetrySnapshot& telemetry() const { return auditor_.snapshot(); }

    const std::vector<ContactPoint>& lastContacts() const { return lastContacts_; }

private:
    std::array<CubeBody, 3> cubes_{};
    int activeCubeCount_ = 3;
    RobotModel robot_{};
    ContactSolver solver_{};
    TelemetryAuditor auditor_{};
    std::vector<ContactPoint> lastContacts_{};
    double simTime_ = 0.0;
    uint64_t stepCount_ = 0;
};

} // namespace cube
