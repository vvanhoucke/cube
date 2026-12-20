#pragma once

#include "cube/cube_state.hpp"
#include <cstddef>
#include <vector>

namespace cube {

class CubeSolver {
public:
    // Ensures pruning/move tables are initialized (thread-safe, lazy).
    static void init();

    // Approximate memory footprint of solver tables in bytes.
    static std::size_t memoryUsageBytes();

    // Solves the given CubeState using Kociemba Two-Phase IDA*.
    // Returns WCA HTM moves (empty if already solved).
    // Guarantees length <= maxMoves (default 25; typically 18-22).
    static std::vector<Move> solve(const CubeState& state, int maxMoves = 25);
};

} // namespace cube
