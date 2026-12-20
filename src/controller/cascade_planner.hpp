#pragma once

#include "cube/cube_solver.hpp"
#include "cube/cube_state.hpp"
#include "math/vec_math.hpp"
#include "physics/physics_world.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace cube {

struct CubeTaskState {
    uint64_t seed = 0;
    std::vector<Move> scrambleMoves{};
    std::vector<Move> initialSolutionHtm{};
    std::deque<Move> qtmQueue{};
    std::size_t initialQtmCount = 0;
    bool solved = false;
    int solvedFaces = 0;
    int consecutiveTurnFails = 0;

    std::string nextMoveString() const {
        if (qtmQueue.empty()) return "";
        return moveToString(qtmQueue.front());
    }
};

struct HandScheduleState {
    enum class Phase {
        EmptyPreCatch = 0,
        CatchCushion  = 1,
        FingerTurn    = 2,
        Throw         = 3
    };

    Phase phase = Phase::EmptyPreCatch;
    int holdingCube = -1;
    int incomingCube = -1;

    double dwellStartTime = 0.0;
    double nextCatchTime = 0.0;
    double nextThrowTime = 0.0;
    double lastThrowTime = -1.0;

    bool catchRecorded = false;
    bool throwRecorded = false;
    bool missedCatchRecorded = false;
    Vec3 emptyStartPos{0.0, 0.0, 0.0};

    // Settled cube pose captured at end of cushion (t_dwell = 0.12 s)
    bool cushionStarted = false;
    double catchActualTime = 0.0;
    Vec3 cushionStartPos{0.0, 0.0, 0.0};
    Vec3 cushionStartVel{0.0, 0.0, 0.0};
    bool cushionCaptured = false;
    Vec3 cushionEndHandPos{0.0, 0.0, 0.0};
    Vec3 settledCubePosLocal{0.0, 0.0, 0.0};
    Quat settledCubeQuatLocal = Quat::identity();

    // Physical finger turn state during dwell [0.115, 0.36..0.43)
    bool turnActive = false;
    int turnAxis = -1;
    int turnDir = 0;
    double turnStartDwellOffset = 0.12;
    bool turnCommitted = false;
    double turnCommitDwellOffset = 0.36;

    // Throw planning state during dwell [throwStart, 0.74)
    bool throwPlanned = false;
    double throwStartDwellOffset = 0.56;
    Vec3 throwReleasePos{0.0, 0.0, 0.0};
    Vec3 throwCatchPos{0.0, 0.0, 0.0};
    Vec3 incomingCatchPos{0.0, 0.0, 0.0};
    bool hasIncomingCatchPos = false;
    bool incomingTurnAligned = false;
    double incomingFlightOffset = 0.0;
    Vec3 throwStartCubePos{0.0, 0.0, 0.0};
    Quat throwStartCubeQuat = Quat::identity();
    Vec3 throwStartHandPos{0.0, 0.0, 0.0};
    Quat throwStartHandQuat = Quat::identity();
    Mat3 targetCatchRot = Mat3::identity();
    Vec3 omegaTarget{0.0, 0.0, 0.0};
    Vec3 vReleaseTarget{0.0, 0.0, 0.0};
    double throwFlightTimeOffset = 0.0;

    bool releaseOpened = false;
    bool palmDetached = false;
    double palmAtDetachTime = 0.0;
    double lastPalmDetachOffset = 0.732;
    Vec3 palmAtDetachPos{0.0, 0.0, 0.0};
    Quat palmAtDetachQuat = Quat::identity();
    Vec3 velAtDetach{0.0, 0.0, 0.0};
};

class CascadePlanner {
public:
    // Siteswap 3 cascade timing constants (SPEC.md §4.1)
    static constexpr double kTBeat   = 0.60;
    static constexpr double kTDwell  = 0.74;
    static constexpr double kTEmpty  = 2.0 * kTBeat - kTDwell; // 0.46 s
    static constexpr double kTFlight = 3.0 * kTBeat - kTDwell; // 1.06 s

    // Dwell subphase boundaries (s)
    static constexpr double kCushionEnd       = 0.12;
    static constexpr double kTurnEnd          = 0.46;  // End of finger turn; [0.46, 0.58] is PostTurnSettle (120 ms)
    static constexpr double kThrowStart       = 0.586; // Start of 148 ms C^2 smoothstep throw stroke
    static constexpr double kFingerOpenOffset = 0.690; // All fingers open 43 ms before palm detaches
    static constexpr double kPalmDetachOffset = 0.734; // Clean release ~6 ms before nominal 0.74 s

    static double fingerOpenOffset(bool /*turnCommitted*/) {
        return kFingerOpenOffset;
    }
    static double palmDetachOffset(bool /*turnCommitted*/) {
        return kPalmDetachOffset;
    }

    CascadePlanner();

    void reset(uint64_t seed, int scrambleMoves, PhysicsWorld& world);

    // Called before and after each 1 ms PhysicsWorld::step
    void updateBeforeStep(PhysicsWorld& world);
    void updateAfterStep(PhysicsWorld& world);

    // Canonical workspace positions
    static Vec3 nominalCatchPos(int side);
    static Vec3 nominalCushionPos(int side);
    static Vec3 nominalReleasePos(int side);
    static int naturalTurnDir(int side) { return (side == 0) ? +1 : -1; }

    // Ballistic & controlled-spin helpers
    static Vec3 computeBallisticReleaseVelocity(const Vec3& pRelease,
                                                const Vec3& pCatch,
                                                double tFlight);
    Mat3 chooseTargetCatchOrientation(int cubeId, int toSide, const Mat3& rRelease) const;

    // Accessors
    uint64_t seed() const { return seed_; }
    int activeCube() const { return activeCube_; }
    bool allSolved() const { return allSolved_; }
    std::size_t sumInitialQtm() const { return sumInitialQtm_; }

    const CubeTaskState& cubeTask(int idx) const { return cubes_[idx]; }
    const HandScheduleState& handState(int side) const { return hands_[side]; }
    HandScheduleState& handStateMut(int side) { return hands_[side]; }
    bool isLikelyTurnCatch(int side) const;

    static const std::array<Mat3, 24>& axisAlignedRotations();

private:
    void refreshCubeSolveStatus(PhysicsWorld& world);
    void planFingerTurnIfEligible(int side, PhysicsWorld& world);
    void planThrow(int side, PhysicsWorld& world);

    uint64_t seed_ = 42;
    int activeCube_ = 0;
    bool allSolved_ = false;
    std::size_t sumInitialQtm_ = 0;

    std::array<CubeTaskState, 3> cubes_{};
    std::array<HandScheduleState, 2> hands_{};
};

} // namespace cube
