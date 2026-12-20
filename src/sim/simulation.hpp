#pragma once

#include "controller/cascade_planner.hpp"
#include "controller/hand_controller.hpp"
#include "physics/physics_world.hpp"
#include <array>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace cube {

struct FingerSnapshot {
    std::string name{};
    std::vector<double> joints{};
    std::array<FingerCapsule, 2> links{};
    Vec3 tip{0.0, 0.0, 0.0};
};

struct RobotSideSnapshot {
    std::array<double, RobotModel::kDofsPerSide> joints{};
    std::array<ArmLinkTransform, SideKinematics::kNumArmLinks> links{};
    std::array<FingerSnapshot, RobotModel::kNumFingers> fingers{};
};

struct CubieSnapshot {
    Vec3 pos{0.0, 0.0, 0.0};
    Quat quat = Quat::identity();
    std::array<int, 6> stickers{-1, -1, -1, -1, -1, -1};
};

struct CubeSnapshot {
    int id = 0;
    Vec3 pos{0.0, 0.0, 0.0};
    Quat quat = Quat::identity();
    Vec3 vel{0.0, 0.0, 0.0};
    Vec3 omega{0.0, 0.0, 0.0};
    int activeAxis = -1;
    double layerAngle = 0.0;
    bool solved = false;
    int solvedFaces = 0;
    int movesRemaining = 0;
    std::string nextMove{};
    std::array<CubieSnapshot, CubeState::kNumCubies> cubies{};
};

struct StateSnapshot {
    double simTime = 0.0;
    bool paused = false;
    double speed = 1.0;
    uint64_t seed = 42;
    int activeCube = 0;
    bool allSolved = false;
    std::array<RobotSideSnapshot, 2> robot{};
    std::array<CubeSnapshot, 3> cubes{};
    std::vector<ContactPoint> contacts{};
};

struct ControlCommand {
    enum class Action {
        Play,
        Pause,
        Step,
        Reset,
        SetSpeed,
        Scramble
    };

    Action action = Action::Play;
    double speed = 1.0;
    uint64_t seed = 42;
    bool hasSeed = false;
    bool hasScrambleMoves = false;
    int scrambleMoves = 20;
};

class Simulation {
public:
    explicit Simulation(uint64_t seed = 42, int scrambleMoves = 20);

    void reset(uint64_t seed, int scrambleMoves = 20);
    void stepOneMs();
    void stepFrame(int numSubsteps = 16);

    void enqueueControl(const ControlCommand& cmd);
    void processPendingControls();

    TelemetrySnapshot runHeadless(uint64_t seed,
                                  double maxTime = 300.0,
                                  int scrambleMoves = 20,
                                  double postSolveDuration = 8.0);

    StateSnapshot getStateSnapshot() const;
    TelemetrySnapshot getTelemetrySnapshot() const;

    std::string toStateJson() const;
    std::string toTelemetryJson() const;

    static std::string serializeStateJson(const StateSnapshot& snap);
    static std::string serializeTelemetryJson(const TelemetrySnapshot& tel);

    bool isPaused() const;
    double speed() const;
    uint64_t seed() const;

    const PhysicsWorld& world() const { return world_; }
    const CascadePlanner& planner() const { return planner_; }

private:
    void stepOneMsUnlocked();
    void publishSnapshots();
    StateSnapshot buildStateSnapshotUnlocked() const;

    PhysicsWorld world_{};
    CascadePlanner planner_{};
    HandController handController_{};

    uint64_t seed_ = 42;
    int scrambleMoves_ = 20;
    bool paused_ = false;
    double speed_ = 1.0;
    int pendingSingleSteps_ = 0;

    mutable std::mutex controlMutex_{};
    std::deque<ControlCommand> controlQueue_{};

    mutable std::mutex snapshotMutex_{};
    StateSnapshot stateSnap_{};
    TelemetrySnapshot telemetrySnap_{};
};

} // namespace cube
