#include "cube/cube_mechanics.hpp"
#include "cube/cube_solver.hpp"
#include "cube/cube_state.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

namespace {

using cube::CubeMechanics;
using cube::CubeSolver;
using cube::CubeState;
using cube::Move;

void executeQuarterTurnPhysically(CubeMechanics& mech, Move qm) {
    const int axis = cube::moveAxis(qm);
    const int dir = cube::moveDir(qm);
    assert(axis >= 0 && axis < 6);
    assert(dir == 1 || dir == -1);

    // Apply realistic single-finger tangential torque (~0.06 N*m) with base grip reaction
    // balancing total cube torque on the axis (tauTotal = 0).
    constexpr double kDt = 0.001;
    constexpr double kHandTorqueMag = 0.06;

    std::array<double, 6> tauLayer{};
    std::array<double, 6> tauTotal{};
    std::array<double, 6> tauLayerHand{};
    tauLayer[axis] = static_cast<double>(dir) * kHandTorqueMag;
    tauLayerHand[axis] = static_cast<double>(dir) * kHandTorqueMag;

    bool committed = false;
    for (int step = 0; step < 250; ++step) {
        mech.step(kDt, tauLayer, tauTotal, tauLayerHand);
        assert(!mech.interlockBlockedThisStep());
        if (mech.committedThisStep()) {
            assert(mech.lastCommitAxis() == axis);
            assert(mech.lastCommitDir() == dir);
            committed = true;
            break;
        }
    }
    assert(committed);

    // Release finger torque and let magnetic detent settle inside +/- eps_lock
    // and clear post-commit cooldown before starting the next move.
    const std::array<double, 6> zero{};
    bool settled = false;
    for (int step = 0; step < 120; ++step) {
        mech.step(kDt, zero, zero, zero);
        if (std::abs(mech.theta()) <= CubeMechanics::kEpsLock &&
            std::abs(mech.thetaDot()) <= 0.1 &&
            mech.cooldownTimer() <= 0.0) {
            settled = true;
            break;
        }
    }
    assert(settled);
    assert(std::abs(mech.theta()) <= CubeMechanics::kEpsLock);
}

void verifySolution(const CubeState& initialState, const std::vector<Move>& sol) {
    assert(sol.size() <= 25);

    // 1. Verify discrete CubeState restoration
    CubeState discrete = initialState;
    discrete.applyMoves(sol);
    assert(discrete.isSolved());
    assert(discrete.countSolvedFaces() == 6);

    // 2. Verify physical execution via QTM decomposition + CubeMechanics
    const std::vector<Move> qtm = cube::toQuarterTurns(sol);
    CubeMechanics mech;
    mech.reset(initialState);

    for (Move qm : qtm) {
        executeQuarterTurnPhysically(mech, qm);
    }

    assert(mech.state().isSolved());
    assert(mech.state().countSolvedFaces() == 6);
    assert(mech.zeroContactTurns() == 0);
    assert(mech.directStateMutations() == 0);
    assert(mech.physicalTurnsCommitted() == static_cast<int>(qtm.size()));
}

} // namespace

int main() {
    // 1. Init timing & memory footprint check (< 4 MB)
    const auto t0 = std::chrono::steady_clock::now();
    CubeSolver::init();
    const auto t1 = std::chrono::steady_clock::now();
    const double initMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const std::size_t memBytes = CubeSolver::memoryUsageBytes();

    std::cout << "CubeSolver::init() took " << initMs << " ms, memoryUsageBytes = "
              << memBytes << " (" << (static_cast<double>(memBytes) / (1024.0 * 1024.0))
              << " MB)\n";
    assert(memBytes > 0);
    assert(memBytes < 4u * 1024u * 1024u);

    // 2. Solved-state edge case (0 moves)
    {
        CubeState solved;
        assert(solved.isSolved());
        assert(solved.countSolvedFaces() == 6);
        const auto sol = CubeSolver::solve(solved, 25);
        assert(sol.empty());
        verifySolution(solved, sol);
    }

    // 3. All 18 1-move edge cases (U..B2, including X2 half-turns)
    for (int m = 0; m < 18; ++m) {
        const Move move = static_cast<Move>(m);
        CubeState s;
        s.applyMove(move);
        assert(!s.isSolved());
        assert(s.countSolvedFaces() < 6);

        const auto sol = CubeSolver::solve(s, 25);
        assert(!sol.empty());
        assert(sol.size() <= 25);
        verifySolution(s, sol);
    }
    std::cout << "Passed solved-state and all 18 1-move edge cases.\n";

    // 4. 100/100 deterministic random 20-move scrambles (diverse seeds)
    constexpr int kNumScrambles = 100;
    std::size_t totalHtm = 0;
    std::size_t maxHtm = 0;
    std::size_t totalQtm = 0;

    const auto solveT0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kNumScrambles; ++i) {
        const uint64_t seed = 100003ULL + static_cast<uint64_t>(i) * 7919ULL;
        CubeState s;
        s.scramble(seed, 20);
        assert(!s.isSolved());
        assert(s.countSolvedFaces() < 6);

        const auto sol = CubeSolver::solve(s, 25);
        assert(sol.size() <= 25);
        verifySolution(s, sol);

        totalHtm += sol.size();
        if (sol.size() > maxHtm) maxHtm = sol.size();
        totalQtm += cube::toQuarterTurns(sol).size();
    }
    const auto solveT1 = std::chrono::steady_clock::now();
    const double totalMs = std::chrono::duration<double, std::milli>(solveT1 - solveT0).count();

    std::cout << "Passed " << kNumScrambles << "/" << kNumScrambles
              << " random 20-move scrambles (avg HTM="
              << (static_cast<double>(totalHtm) / kNumScrambles)
              << ", max HTM=" << maxHtm
              << ", avg QTM=" << (static_cast<double>(totalQtm) / kNumScrambles)
              << ", total verify time=" << totalMs << " ms).\n";

    return 0;
}
