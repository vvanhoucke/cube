#include "cube/cube_state.hpp"
#include <stdexcept>

namespace cube {

namespace {

// Directions in cubie.localStickers: [+X, -X, +Y, -Y, +Z, -Z]
constexpr IntVec3 kDirVectors[6] = {
    {+1,  0,  0}, // 0: +X (L)
    {-1,  0,  0}, // 1: -X (R)
    { 0, +1,  0}, // 2: +Y (U)
    { 0, -1,  0}, // 3: -Y (D)
    { 0,  0, +1}, // 4: +Z (F)
    { 0,  0, -1}  // 5: -Z (B)
};

// Mapping from Face enum (0:U, 1:D, 2:L, 3:R, 4:F, 5:B) to kDirVectors index
constexpr int kFaceToDirIdx[6] = {
    2, // U -> +Y
    3, // D -> -Y
    0, // L -> +X
    1, // R -> -X
    4, // F -> +Z
    5  // B -> -Z
};

// Mapping from kDirVectors index [+X,-X,+Y,-Y,+Z,-Z] to color/Face index
constexpr int kDirIdxToColor[6] = {
    2, // +X -> L (Orange)
    3, // -X -> R (Red)
    0, // +Y -> U (White)
    1, // -Y -> D (Yellow)
    4, // +Z -> F (Green)
    5  // -Z -> B (Blue)
};

inline int dirVecToIdx(const IntVec3& v) {
    if (v.x ==  1) return 0;
    if (v.x == -1) return 1;
    if (v.y ==  1) return 2;
    if (v.y == -1) return 3;
    if (v.z ==  1) return 4;
    return 5; // v.z == -1
}

// Right-handed 90-degree rotation around integer unit axis u by dir * pi/2 (dir in {+1, -1})
// R = dir * [u]_x + u * u^T
constexpr IntMat3 quarterTurnMatrix(const IntVec3& u, int dir) {
    const int ux = u.x, uy = u.y, uz = u.z;
    return IntMat3{{
        {ux * ux,           ux * uy - dir * uz, ux * uz + dir * uy},
        {uy * ux + dir * uz, uy * uy,           uy * uz - dir * ux},
        {uz * ux - dir * uy, uz * uy + dir * ux, uz * uz}
    }};
}

inline int dotInt(const IntVec3& a, const IntVec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// Deterministic SplitMix64 PRNG
inline uint64_t splitmix64(uint64_t& state) {
    uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

} // namespace

IntVec3 faceNormalInt(int axis) {
    switch (axis) {
        case 0: return { 0, +1,  0}; // U (+Y)
        case 1: return { 0, -1,  0}; // D (-Y)
        case 2: return {+1,  0,  0}; // L (+X)
        case 3: return {-1,  0,  0}; // R (-X)
        case 4: return { 0,  0, +1}; // F (+Z)
        case 5: return { 0,  0, -1}; // B (-Z)
        default: return {0, +1, 0};
    }
}

Vec3 faceNormalVec3(int axis) {
    const IntVec3 n = faceNormalInt(axis);
    return {static_cast<double>(n.x), static_cast<double>(n.y), static_cast<double>(n.z)};
}

std::string moveToString(Move m) {
    static constexpr const char* kNames[18] = {
        "U", "U'", "U2",
        "D", "D'", "D2",
        "L", "L'", "L2",
        "R", "R'", "R2",
        "F", "F'", "F2",
        "B", "B'", "B2"
    };
    const int idx = static_cast<int>(m);
    if (idx < 0 || idx >= 18) return "";
    return kNames[idx];
}

bool moveFromString(const std::string& s, Move& outMove) {
    for (int i = 0; i < 18; ++i) {
        const Move m = static_cast<Move>(i);
        if (s == moveToString(m)) {
            outMove = m;
            return true;
        }
    }
    return false;
}

Move inverseMove(Move m) {
    const int idx = static_cast<int>(m);
    const int face = idx / 3;
    const int mod = idx % 3;
    if (mod == 0) return static_cast<Move>(face * 3 + 1); // X -> X'
    if (mod == 1) return static_cast<Move>(face * 3 + 0); // X' -> X
    return m; // X2 -> X2
}

std::vector<Move> toQuarterTurns(Move m) {
    const int idx = static_cast<int>(m);
    const int face = idx / 3;
    const int mod = idx % 3;
    if (mod == 2) {
        const Move q = static_cast<Move>(face * 3); // X2 -> X, X
        return {q, q};
    }
    return {m};
}

std::vector<Move> toQuarterTurns(const std::vector<Move>& moves) {
    std::vector<Move> out;
    out.reserve(moves.size() * 2);
    for (Move m : moves) {
        const int idx = static_cast<int>(m);
        const int face = idx / 3;
        const int mod = idx % 3;
        if (mod == 2) {
            const Move q = static_cast<Move>(face * 3);
            out.push_back(q);
            out.push_back(q);
        } else {
            out.push_back(m);
        }
    }
    return out;
}

CubeState::CubeState() {
    reset();
}

void CubeState::reset() {
    int id = 0;
    for (int cx = -1; cx <= 1; ++cx) {
        for (int cy = -1; cy <= 1; ++cy) {
            for (int cz = -1; cz <= 1; ++cz) {
                if (cx == 0 && cy == 0 && cz == 0) continue;
                Cubie& c = cubies_[id];
                c.homeId = id;
                c.homePos = {cx, cy, cz};
                c.pos = {cx, cy, cz};
                c.rot = IntMat3::identity();
                c.localStickers = {
                    (cx == +1) ? kDirIdxToColor[0] : -1,
                    (cx == -1) ? kDirIdxToColor[1] : -1,
                    (cy == +1) ? kDirIdxToColor[2] : -1,
                    (cy == -1) ? kDirIdxToColor[3] : -1,
                    (cz == +1) ? kDirIdxToColor[4] : -1,
                    (cz == -1) ? kDirIdxToColor[5] : -1
                };
                ++id;
            }
        }
    }
}

void CubeState::applyQuarterTurn(int axis, int dir) {
    if (axis < 0 || axis >= 6 || (dir != 1 && dir != -1)) return;
    const IntVec3 n = faceNormalInt(axis);
    const IntMat3 R = quarterTurnMatrix(n, dir);
    for (Cubie& c : cubies_) {
        if (dotInt(c.pos, n) == 1) {
            c.pos = R * c.pos;
            c.rot = R * c.rot;
        }
    }
}

void CubeState::applyMove(Move m) {
    const int idx = static_cast<int>(m);
    if (idx < 0 || idx >= 18) return;
    const int axis = idx / 3;
    const int mod = idx % 3;
    if (mod == 0) {
        applyQuarterTurn(axis, -1); // CW (-90 deg)
    } else if (mod == 1) {
        applyQuarterTurn(axis, +1); // CCW (+90 deg)
    } else {
        applyQuarterTurn(axis, -1);
        applyQuarterTurn(axis, -1);
    }
}

void CubeState::applyMoves(const std::vector<Move>& moves) {
    for (Move m : moves) {
        applyMove(m);
    }
}

std::vector<Move> CubeState::scramble(uint64_t seed, int moves) {
    reset();
    std::vector<Move> seq;
    if (moves <= 0) return seq;

    uint64_t rngState = seed ^ 0xA5A5A5A55A5A5A5AULL;
    if (rngState == 0) rngState = 0x123456789ABCDEF0ULL;

    int prevFace = -1;
    int prevPrevFace = -1;

    for (int i = 0; i < moves; ++i) {
        int face = -1;
        while (true) {
            const int candidate = static_cast<int>(splitmix64(rngState) % 6ULL);
            if (candidate == prevFace) continue;
            // Disallow redundant X Y X on opposite faces of the same axis (e.g., U D U)
            if (prevPrevFace >= 0 && (candidate / 2 == prevFace / 2) && (candidate == prevPrevFace)) {
                continue;
            }
            face = candidate;
            break;
        }
        const int pow = static_cast<int>(splitmix64(rngState) % 3ULL); // 0: X, 1: X', 2: X2
        const Move m = static_cast<Move>(face * 3 + pow);
        applyMove(m);
        seq.push_back(m);
        prevPrevFace = prevFace;
        prevFace = face;
    }

    // Guarantee unsolved state
    if (isSolved()) {
        int face = (prevFace >= 0) ? (prevFace + 2) % 6 : 0;
        const Move m = static_cast<Move>(face * 3);
        applyMove(m);
        seq.push_back(m);
    }

    return seq;
}

int CubeState::stickerFacingDir(int cubieIdx, int dirIdx) const {
    const Cubie& c = cubies_[cubieIdx];
    const IntVec3 d = kDirVectors[dirIdx];
    // R^T * d: since R is orthogonal integer matrix, R^T(i,j) = R(j,i)
    const IntVec3 localDir{
        c.rot.m[0][0] * d.x + c.rot.m[1][0] * d.y + c.rot.m[2][0] * d.z,
        c.rot.m[0][1] * d.x + c.rot.m[1][1] * d.y + c.rot.m[2][1] * d.z,
        c.rot.m[0][2] * d.x + c.rot.m[1][2] * d.y + c.rot.m[2][2] * d.z
    };
    return c.localStickers[dirVecToIdx(localDir)];
}

int CubeState::stickerOnFace(int cubieIdx, int faceIdx) const {
    return stickerFacingDir(cubieIdx, kFaceToDirIdx[faceIdx]);
}

int CubeState::findCubieAt(const IntVec3& p) const {
    for (int i = 0; i < kNumCubies; ++i) {
        if (cubies_[i].pos == p) return i;
    }
    return -1;
}

int CubeState::countSolvedFaces() const {
    int solvedCount = 0;
    for (int f = 0; f < 6; ++f) {
        const IntVec3 n = faceNormalInt(f);
        int expectedColor = -1;
        bool faceSolved = true;
        for (int i = 0; i < kNumCubies; ++i) {
            if (dotInt(cubies_[i].pos, n) == 1) {
                const int color = stickerOnFace(i, f);
                if (color < 0) {
                    faceSolved = false;
                    break;
                }
                if (expectedColor < 0) {
                    expectedColor = color;
                } else if (color != expectedColor) {
                    faceSolved = false;
                    break;
                }
            }
        }
        if (faceSolved && expectedColor >= 0) {
            ++solvedCount;
        }
    }
    return solvedCount;
}

bool CubeState::isSolved() const {
    return countSolvedFaces() == 6;
}

bool CubeState::operator==(const CubeState& o) const {
    for (int i = 0; i < kNumCubies; ++i) {
        if (!(cubies_[i].pos == o.cubies_[i].pos)) return false;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                if (cubies_[i].rot.m[r][c] != o.cubies_[i].rot.m[r][c]) return false;
            }
        }
    }
    return true;
}

} // namespace cube
