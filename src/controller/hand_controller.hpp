#pragma once

#include "controller/cascade_planner.hpp"
#include "physics/physics_world.hpp"

namespace cube {

class HandController {
public:
    HandController() = default;

    void reset();
    void update(const CascadePlanner& planner, PhysicsWorld& world);

private:
    double stageBStartDwell_[2] = {-1.0, -1.0};
    HandScheduleState::Phase prevPhase_[2] = {
        HandScheduleState::Phase::EmptyPreCatch,
        HandScheduleState::Phase::EmptyPreCatch
    };
    Vec3 lastCmdPalmPos_[2]{};
    Vec3 lastCmdPalmVel_[2]{};
    Vec3 cushionP0_[2]{};
    Vec3 cushionV0_[2]{};
    double cushionTouchTime_[2] = {-1.0, -1.0};
    double cushionDurY_[2] = {0.11, 0.11};
    double cushionEndZ_[2] = {0.37, 0.37};
    Vec3 throwCenterOffset_[2]{};
    Vec3 throwVelInt_[2]{};
    double throwYDelay_[2] = {0.0, 0.0};
    bool prevTurnCommitted_[2] = {false, false};
    bool postTurnClearMR_[2] = {false, false};
    double postTurnZShift_[2] = {0.0, 0.0};
    bool slipBailLatched_[2] = {false, false};
    Quat commitPalmQuat_[2] = {Quat::identity(), Quat::identity()};
    bool holdOpenMR_[2] = {false, false};
    double settleStartDwell_[2] = {-1.0, -1.0};
    double settleStartX_[2] = {0.0, 0.0};
    double slipBailStartDwell_[2] = {-1.0, -1.0};
    double slipBailStartX_[2] = {0.0, 0.0};
    double lastThumbContactTime_[2] = {-1.0, -1.0};

    void driveEmptyPreCatch(int side, const CascadePlanner& planner, PhysicsWorld& world);
    void driveCatchCushion(int side, const CascadePlanner& planner, PhysicsWorld& world);
    void driveFingerTurn(int side, const CascadePlanner& planner, PhysicsWorld& world);
    void driveThrow(int side, const CascadePlanner& planner, PhysicsWorld& world);
};

} // namespace cube
