#pragma once

#include "math/vec_math.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace cube {

// Face indices matching WCA / SPEC.md color indices:
// 0: U (+Y, White)
// 1: D (-Y, Yellow)
// 2: L (+X, Orange)
// 3: R (-X, Red)
// 4: F (+Z, Green)
// 5: B (-Z, Blue)
enum class Face : int {
    U = 0,
    D = 1,
    L = 2,
    R = 3,
    F = 4,
    B = 5
};

// Standard WCA HTM moves
enum class Move : int {
    U = 0, Up = 1, U2 = 2,
    D = 3, Dp = 4, D2 = 5,
    L = 6, Lp = 7, L2 = 8,
    R = 9, Rp = 10, R2 = 11,
    F = 12, Fp = 13, F2 = 14,
    B = 15, Bp = 16, B2 = 17
};

struct IntVec3 {
    int x = 0;
    int y = 0;
    int z = 0;

    constexpr bool operator==(const IntVec3& o) const {
        return x == o.x && y == o.y && z == o.z;
    }
};

struct IntMat3 {
    int m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

    static constexpr IntMat3 identity() { return IntMat3{}; }

    constexpr IntVec3 operator*(const IntVec3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    constexpr IntMat3 operator*(const IntMat3& o) const {
        IntMat3 r{};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
            }
        }
        return r;
    }

    constexpr Mat3 toMat3() const {
        return Mat3(
            static_cast<double>(m[0][0]), static_cast<double>(m[0][1]), static_cast<double>(m[0][2]),
            static_cast<double>(m[1][0]), static_cast<double>(m[1][1]), static_cast<double>(m[1][2]),
            static_cast<double>(m[2][0]), static_cast<double>(m[2][1]), static_cast<double>(m[2][2])
        );
    }
};

struct Cubie {
    int homeId = 0;                    // 0..25
    IntVec3 homePos{0, 0, 0};          // (cx, cy, cz) in {-1, 0, 1}^3 \ {(0,0,0)}
    IntVec3 pos{0, 0, 0};              // Current discrete lattice position
    IntMat3 rot = IntMat3::identity(); // Discrete integer SO(3) rotation matrix
    // Stickers in cubie-local frame: [+X, -X, +Y, -Y, +Z, -Z]
    // -1 = internal hidden face, 0..5 = {0:W/U, 1:Y/D, 2:O/L, 3:R/R, 4:G/F, 5:B/B}
    std::array<int, 6> localStickers{-1, -1, -1, -1, -1, -1};
};

// Move utilities
std::string moveToString(Move m);
bool moveFromString(const std::string& s, Move& outMove);
Move inverseMove(Move m);
inline int moveAxis(Move m) { return static_cast<int>(m) / 3; }

// Returns dir = -1 for CW (-90 deg around outward normal), +1 for CCW (+90 deg), 0 for X2
inline int moveDir(Move m) {
    const int k = static_cast<int>(m) % 3;
    if (k == 0) return -1;
    if (k == 1) return +1;
    return 0;
}

// Decompose a single HTM move into 1 or 2 90-degree quarter-turn moves (X or X')
std::vector<Move> toQuarterTurns(Move m);
std::vector<Move> toQuarterTurns(const std::vector<Move>& moves);

// Axis helpers for axis in 0..5 (U, D, L, R, F, B)
IntVec3 faceNormalInt(int axis);
Vec3 faceNormalVec3(int axis);

class CubeState {
public:
    static constexpr int kNumCubies = 26;

    CubeState();

    void reset();

    // Apply discrete +/-90 deg rotation around face outward normal faceNormalVec3(axis)
    // dir = -1: CW looking at face (-90 deg right-handed around n_axis, e.g., U, R, F)
    // dir = +1: CCW looking at face (+90 deg right-handed around n_axis, e.g., U', R', F')
    void applyQuarterTurn(int axis, int dir);

    void applyMove(Move m);
    void applyMoves(const std::vector<Move>& moves);

    // Deterministic scramble guaranteeing no redundant consecutive same-axis moves and !isSolved()
    std::vector<Move> scramble(uint64_t seed, int moves = 20);

    bool isSolved() const;
    int countSolvedFaces() const;

    const std::array<Cubie, kNumCubies>& cubies() const { return cubies_; }
    const Cubie& cubie(int idx) const { return cubies_[idx]; }

    // Sticker color facing cube-local direction dirIdx in {0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z}
    int stickerFacingDir(int cubieIdx, int dirIdx) const;

    // Sticker color facing cube-local face f in {0:U(+Y), 1:D(-Y), 2:L(+X), 3:R(-X), 4:F(+Z), 5:B(-Z)}
    int stickerOnFace(int cubieIdx, int faceIdx) const;

    // Find cubie currently occupying discrete lattice position p
    int findCubieAt(const IntVec3& p) const;

    bool operator==(const CubeState& o) const;

private:
    std::array<Cubie, kNumCubies> cubies_{};
};

} // namespace cube
