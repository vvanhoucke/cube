#include "sim/simulation.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>

using cube::CubeState;
using cube::Simulation;
using cube::TelemetrySnapshot;

namespace {

void verifyTelemetryIntegrity(const TelemetrySnapshot& tel) {
    assert(tel.drops == 0);
    assert(tel.multiplexes == 0);
    assert(tel.integrity.passed);
    assert(tel.integrity.poseSnapViolations == 0);
    assert(tel.integrity.directStateMutations == 0);
    assert(tel.integrity.zeroContactTurns == 0);
    assert(tel.integrity.coneViolations == 0);
    assert(tel.integrity.fkAlignmentViolations == 0);
    assert(tel.integrity.jointLimitViolations == 0);
    assert(tel.integrity.maxMomentumResidual < 1e-5);
    assert(tel.integrity.maxAngularMomentumResidual < 1e-6);
}

void testSeedE2EJuggleSolve(uint64_t seed) {
    constexpr int kScrambleMoves = 20;
    constexpr double kMaxTime = 480.0;
    constexpr double kPostSolveDuration = 8.0;

    Simulation sim(seed, kScrambleMoves);

    // 1. Verify all 3 cubes start scrambled & unsolved with valid initial QTM plan
    const std::size_t sumInitialQtm = sim.planner().sumInitialQtm();
    assert(sumInitialQtm > 0);
    for (int i = 0; i < 3; ++i) {
        const CubeState& st = sim.world().cube(i).mechanics.state();
        assert(!st.isSolved());
        assert(st.countSolvedFaces() < 6);
    }

    // 2. Run unthrottled headless solve + >= 8.0 s post-solve cascade
    const auto t0 = std::chrono::steady_clock::now();
    const TelemetrySnapshot tel = sim.runHeadless(seed, kMaxTime, kScrambleMoves, kPostSolveDuration);
    const auto t1 = std::chrono::steady_clock::now();
    const double wallSec = std::chrono::duration<double>(t1 - t0).count();

    assert(tel.allSolved);
    assert((tel.cubesSolved == std::array<bool, 3>{true, true, true}));
    assert((tel.cubesSolvedFaces == std::array<int, 3>{6, 6, 6}));
    assert(tel.catches > 0);
    assert(tel.throws > 0);
    assert(static_cast<std::size_t>(tel.physicalTurnsCommitted) >= sumInitialQtm);
    assert(tel.simTime >= kPostSolveDuration);
    verifyTelemetryIntegrity(tel);

    // 3. Confirm continued clean post-solve cascading preserves solved states & increases catches/throws
    const int catchesAtEnd = tel.catches;
    const int throwsAtEnd = tel.throws;
    for (int s = 0; s < 1500; ++s) { // +1.5 s
        sim.stepOneMs();
    }
    const TelemetrySnapshot telPost = sim.getTelemetrySnapshot();
    assert(telPost.allSolved);
    assert((telPost.cubesSolved == std::array<bool, 3>{true, true, true}));
    assert((telPost.cubesSolvedFaces == std::array<int, 3>{6, 6, 6}));
    assert(telPost.catches > catchesAtEnd);
    assert(telPost.throws > throwsAtEnd);
    verifyTelemetryIntegrity(telPost);

    std::cout << "[M3] Seed " << seed << " E2E juggle+solve passed"
              << " (simTime=" << tel.simTime << " s, wall=" << wallSec << " s"
              << ", sumInitialQtm=" << sumInitialQtm
              << ", physicalTurns=" << tel.physicalTurnsCommitted
              << ", catches=" << tel.catches << ", throws=" << tel.throws << ")\n";
}

void testCleanSolvedCascade() {
    Simulation sim(42, 0);
    for (int i = 0; i < 3; ++i) {
        assert(sim.world().cube(i).mechanics.state().isSolved());
    }

    const TelemetrySnapshot tel = sim.runHeadless(42, 15.0, 0, 15.0);
    assert(tel.allSolved);
    assert((tel.cubesSolved == std::array<bool, 3>{true, true, true}));
    assert(tel.physicalTurnsCommitted == 0);
    assert(tel.catches >= 15);
    assert(tel.throws >= 15);
    verifyTelemetryIntegrity(tel);

    std::cout << "[M3] Clean 0-move solved cascade (15 s) passed"
              << " (catches=" << tel.catches << ", throws=" << tel.throws << ")\n";
}

} // namespace

int main() {
    testCleanSolvedCascade();
    for (uint64_t seed : {uint64_t{1}, uint64_t{2}, uint64_t{7}, uint64_t{31}, uint64_t{42}, uint64_t{777}, uint64_t{1337}}) {
        testSeedE2EJuggleSolve(seed);
    }
    std::cout << "All M3 E2E juggle+solve acceptance tests passed!\n";
    return 0;
}
