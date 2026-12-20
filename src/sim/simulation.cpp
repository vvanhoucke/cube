#include "sim/simulation.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace cube {

namespace {

void appendVec3(std::ostringstream& os, const Vec3& v) {
    os << '[' << v.x << ',' << v.y << ',' << v.z << ']';
}

void appendQuat(std::ostringstream& os, const Quat& q) {
    os << '[' << q.w << ',' << q.x << ',' << q.y << ',' << q.z << ']';
}

} // namespace

Simulation::Simulation(uint64_t seed, int scrambleMoves)
    : seed_(seed), scrambleMoves_(scrambleMoves) {
    reset(seed_, scrambleMoves_);
}

void Simulation::reset(uint64_t seed, int scrambleMoves) {
    seed_ = seed;
    scrambleMoves_ = std::max(0, scrambleMoves);
    pendingSingleSteps_ = 0;

    handController_.reset();
    planner_.reset(seed_, scrambleMoves_, world_);
    publishSnapshots();
}

void Simulation::stepOneMsUnlocked() {
    planner_.updateBeforeStep(world_);
    handController_.update(planner_, world_);
    world_.step(PhysicsWorld::kDt, true);
    planner_.updateAfterStep(world_);
}

void Simulation::stepOneMs() {
    stepOneMsUnlocked();
    publishSnapshots();
}

void Simulation::processPendingControls() {
    std::deque<ControlCommand> local;
    {
        std::lock_guard<std::mutex> lock(controlMutex_);
        local.swap(controlQueue_);
    }

    bool stateChanged = false;
    for (const ControlCommand& cmd : local) {
        switch (cmd.action) {
            case ControlCommand::Action::Play:
                paused_ = false;
                stateChanged = true;
                break;
            case ControlCommand::Action::Pause:
                paused_ = true;
                stateChanged = true;
                break;
            case ControlCommand::Action::Step:
                paused_ = true;
                ++pendingSingleSteps_;
                break;
            case ControlCommand::Action::SetSpeed:
                speed_ = std::clamp(cmd.speed, 0.05, 16.0);
                stateChanged = true;
                break;
            case ControlCommand::Action::Reset:
            case ControlCommand::Action::Scramble: {
                const uint64_t newSeed = cmd.hasSeed ? cmd.seed : seed_;
                const int newMoves = cmd.hasScrambleMoves ? cmd.scrambleMoves : scrambleMoves_;
                reset(newSeed, newMoves);
                stateChanged = false; // reset() already published snapshots
                break;
            }
        }
    }

    if (stateChanged) {
        publishSnapshots();
    }
}

void Simulation::stepFrame(int numSubsteps) {
    processPendingControls();

    const int n = std::max(1, numSubsteps);
    if (!paused_) {
        for (int i = 0; i < n; ++i) {
            stepOneMsUnlocked();
        }
        publishSnapshots();
    } else if (pendingSingleSteps_ > 0) {
        while (pendingSingleSteps_ > 0) {
            stepOneMsUnlocked();
            --pendingSingleSteps_;
        }
        publishSnapshots();
    }
}

void Simulation::enqueueControl(const ControlCommand& cmd) {
    std::lock_guard<std::mutex> lock(controlMutex_);
    controlQueue_.push_back(cmd);
}

TelemetrySnapshot Simulation::runHeadless(uint64_t seed,
                                          double maxTime,
                                          int scrambleMoves,
                                          double postSolveDuration) {
    paused_ = false;
    reset(seed, scrambleMoves);

    double solvedAtTime = -1.0;
    const uint64_t maxSteps = static_cast<uint64_t>(std::max(1.0, maxTime / PhysicsWorld::kDt));

    for (uint64_t step = 0; step < maxSteps; ++step) {
        stepOneMsUnlocked();

        if (planner_.allSolved()) {
            if (solvedAtTime < 0.0) {
                solvedAtTime = world_.simTime();
            }
            if (world_.simTime() - solvedAtTime >= postSolveDuration) {
                break;
            }
        }
    }

    publishSnapshots();
    return getTelemetrySnapshot();
}

StateSnapshot Simulation::buildStateSnapshotUnlocked() const {
    StateSnapshot snap{};
    snap.simTime = world_.simTime();
    snap.paused = paused_;
    snap.speed = speed_;
    snap.seed = seed_;
    snap.activeCube = planner_.activeCube();
    snap.allSolved = planner_.allSolved();

    static constexpr int kFingerJointStart[4] = {7, 10, 13, 16};
    static constexpr int kFingerJointCount[4] = {3, 3, 3, 2};

    for (int side = 0; side < 2; ++side) {
        const ArmHandState& st = world_.robot().sideState(side);
        RobotSideSnapshot& rs = snap.robot[side];
        rs.joints = st.q;
        rs.links = st.fk.armLinks;

        for (int f = 0; f < 4; ++f) {
            FingerSnapshot& fs = rs.fingers[f];
            fs.name = RobotModel::fingerName(f);
            fs.joints.resize(kFingerJointCount[f]);
            for (int k = 0; k < kFingerJointCount[f]; ++k) {
                fs.joints[k] = st.q[kFingerJointStart[f] + k];
            }
            fs.links[0] = st.fk.fingerCapsules[f * 2 + 0];
            fs.links[1] = st.fk.fingerCapsules[f * 2 + 1];
            fs.tip = st.fk.fingerTips[f];
        }
    }

    for (int c = 0; c < 3; ++c) {
        const CubeBody& cb = world_.cube(c);
        const CubeTaskState& task = planner_.cubeTask(c);
        CubeSnapshot& cs = snap.cubes[c];
        cs.id = c;
        cs.pos = cb.pos;
        cs.quat = cb.quat;
        cs.vel = cb.vel;
        cs.omega = cb.omega;
        cs.activeAxis = cb.mechanics.activeAxis();
        cs.layerAngle = cb.mechanics.theta();
        cs.solved = task.solved;
        cs.solvedFaces = task.solvedFaces;
        cs.movesRemaining = static_cast<int>(task.qtmQueue.size());
        cs.nextMove = task.nextMoveString();

        for (int k = 0; k < CubeState::kNumCubies; ++k) {
            CubieSnapshot& cubieSnap = cs.cubies[k];
            cb.mechanics.getCubieWorldPose(k, cb.pos, cb.quat, cubieSnap.pos, cubieSnap.quat);
            cubieSnap.stickers = cb.mechanics.state().cubie(k).localStickers;
        }
    }

    snap.contacts = world_.lastContacts();
    return snap;
}

void Simulation::publishSnapshots() {
    StateSnapshot nextState = buildStateSnapshotUnlocked();
    TelemetrySnapshot nextTel = world_.telemetry();

    std::lock_guard<std::mutex> lock(snapshotMutex_);
    stateSnap_ = std::move(nextState);
    telemetrySnap_ = nextTel;
}

StateSnapshot Simulation::getStateSnapshot() const {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    return stateSnap_;
}

TelemetrySnapshot Simulation::getTelemetrySnapshot() const {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    return telemetrySnap_;
}

bool Simulation::isPaused() const {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    return stateSnap_.paused;
}

double Simulation::speed() const {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    return stateSnap_.speed;
}

uint64_t Simulation::seed() const {
    std::lock_guard<std::mutex> lock(snapshotMutex_);
    return stateSnap_.seed;
}

std::string Simulation::toStateJson() const {
    return serializeStateJson(getStateSnapshot());
}

std::string Simulation::toTelemetryJson() const {
    return serializeTelemetryJson(getTelemetrySnapshot());
}

std::string Simulation::serializeStateJson(const StateSnapshot& snap) {
    std::ostringstream os;
    os.precision(6);

    os << "{\"sim_time\":" << snap.simTime
       << ",\"paused\":" << (snap.paused ? "true" : "false")
       << ",\"speed\":" << snap.speed
       << ",\"seed\":" << snap.seed
       << ",\"active_cube\":" << snap.activeCube
       << ",\"all_solved\":" << (snap.allSolved ? "true" : "false");

    os << ",\"robot\":{";
    const char* sideNames[2] = {"left", "right"};
    for (int side = 0; side < 2; ++side) {
        if (side > 0) os << ',';
        const RobotSideSnapshot& rs = snap.robot[side];
        os << "\"" << sideNames[side] << "\":{\"joints\":[";
        for (int j = 0; j < RobotModel::kDofsPerSide; ++j) {
            if (j > 0) os << ',';
            os << rs.joints[j];
        }
        os << "],\"links\":[";
        for (int l = 0; l < SideKinematics::kNumArmLinks; ++l) {
            if (l > 0) os << ',';
            os << "{\"pos\":";
            appendVec3(os, rs.links[l].pos);
            os << ",\"quat\":";
            appendQuat(os, rs.links[l].quat);
            os << ",\"len\":" << rs.links[l].len
               << ",\"rad\":" << rs.links[l].rad << '}';
        }
        os << "],\"fingers\":[";
        for (int f = 0; f < 4; ++f) {
            if (f > 0) os << ',';
            const FingerSnapshot& fs = rs.fingers[f];
            os << "{\"name\":\"" << fs.name << "\",\"joints\":[";
            for (std::size_t k = 0; k < fs.joints.size(); ++k) {
                if (k > 0) os << ',';
                os << fs.joints[k];
            }
            os << "],\"links\":[";
            for (int l = 0; l < 2; ++l) {
                if (l > 0) os << ',';
                os << "{\"pos\":";
                appendVec3(os, fs.links[l].center);
                os << ",\"quat\":";
                appendQuat(os, fs.links[l].quat);
                os << ",\"len\":" << fs.links[l].len
                   << ",\"rad\":" << fs.links[l].radius << '}';
            }
            os << "],\"tip\":";
            appendVec3(os, fs.tip);
            os << '}';
        }
        os << "]}";
    }
    os << '}';

    os << ",\"cubes\":[";
    for (int c = 0; c < 3; ++c) {
        if (c > 0) os << ',';
        const CubeSnapshot& cs = snap.cubes[c];
        os << "{\"id\":" << cs.id
           << ",\"pos\":";
        appendVec3(os, cs.pos);
        os << ",\"quat\":";
        appendQuat(os, cs.quat);
        os << ",\"vel\":";
        appendVec3(os, cs.vel);
        os << ",\"omega\":";
        appendVec3(os, cs.omega);
        os << ",\"active_axis\":" << cs.activeAxis
           << ",\"layer_angle\":" << cs.layerAngle
           << ",\"solved\":" << (cs.solved ? "true" : "false")
           << ",\"solved_faces\":" << cs.solvedFaces
           << ",\"moves_remaining\":" << cs.movesRemaining
           << ",\"next_move\":\"" << cs.nextMove << "\""
           << ",\"cubies\":[";
        for (int k = 0; k < CubeState::kNumCubies; ++k) {
            if (k > 0) os << ',';
            const CubieSnapshot& cu = cs.cubies[k];
            os << "{\"pos\":";
            appendVec3(os, cu.pos);
            os << ",\"quat\":";
            appendQuat(os, cu.quat);
            os << ",\"stickers\":[";
            for (int s = 0; s < 6; ++s) {
                if (s > 0) os << ',';
                os << cu.stickers[s];
            }
            os << "]}";
        }
        os << "]}";
    }
    os << ']';

    os << ",\"contacts\":[";
    for (std::size_t i = 0; i < snap.contacts.size(); ++i) {
        if (i > 0) os << ',';
        const ContactPoint& cp = snap.contacts[i];
        os << "{\"pos\":";
        appendVec3(os, cp.pos);
        os << ",\"normal\":";
        appendVec3(os, cp.normal);
        os << ",\"force\":";
        appendVec3(os, cp.force);
        os << ",\"cube_id\":" << cp.cubeId
           << ",\"hand\":" << cp.hand << '}';
    }
    os << "]}";

    return os.str();
}

std::string Simulation::serializeTelemetryJson(const TelemetrySnapshot& tel) {
    std::ostringstream os;
    os.precision(9);

    os << "{\"sim_time\":" << tel.simTime
       << ",\"steps\":" << tel.steps
       << ",\"drops\":" << tel.drops
       << ",\"multiplexes\":" << tel.multiplexes
       << ",\"catches\":" << tel.catches
       << ",\"throws\":" << tel.throws
       << ",\"physical_turns_committed\":" << tel.physicalTurnsCommitted
       << ",\"all_solved\":" << (tel.allSolved ? "true" : "false")
       << ",\"cubes_solved\":["
       << (tel.cubesSolved[0] ? "true" : "false") << ','
       << (tel.cubesSolved[1] ? "true" : "false") << ','
       << (tel.cubesSolved[2] ? "true" : "false") << ']'
       << ",\"cubes_solved_faces\":["
       << tel.cubesSolvedFaces[0] << ','
       << tel.cubesSolvedFaces[1] << ','
       << tel.cubesSolvedFaces[2] << ']'
       << ",\"integrity\":{"
       << "\"passed\":" << (tel.integrity.passed ? "true" : "false")
       << ",\"pose_snap_violations\":" << tel.integrity.poseSnapViolations
       << ",\"direct_state_mutations\":" << tel.integrity.directStateMutations
       << ",\"zero_contact_turns\":" << tel.integrity.zeroContactTurns
       << ",\"cone_violations\":" << tel.integrity.coneViolations
       << ",\"fk_alignment_violations\":" << tel.integrity.fkAlignmentViolations
       << ",\"max_freeflight_accel_err\":" << tel.integrity.maxFreeflightAccelErr
       << ",\"max_momentum_residual\":" << tel.integrity.maxMomentumResidual
       << ",\"max_angular_momentum_residual\":" << tel.integrity.maxAngularMomentumResidual
       << ",\"joint_limit_violations\":" << tel.integrity.jointLimitViolations
       << "}}";

    return os.str();
}

} // namespace cube
