#include "cube/cube_solver.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <mutex>
#include <stdexcept>

namespace cube {

namespace {

constexpr int kNumTwist = 2187;  // 3^7
constexpr int kNumFlip  = 2048;  // 2^11
constexpr int kNumSlice = 495;   // C(12, 4)
constexpr int kNumCP    = 40320; // 8!
constexpr int kNumEP8   = 40320; // 8!
constexpr int kNumSP    = 24;    // 4!

// Corner positions in CubeState lattice:
// 0: URF, 1: UFL, 2: ULB, 3: UBR, 4: DFR, 5: DLF, 6: DBL, 7: DRB
constexpr IntVec3 kCornerPos[8] = {
    {-1, +1, +1}, // 0: URF
    {+1, +1, +1}, // 1: UFL
    {+1, +1, -1}, // 2: ULB
    {-1, +1, -1}, // 3: UBR
    {-1, -1, +1}, // 4: DFR
    {+1, -1, +1}, // 5: DLF
    {+1, -1, -1}, // 6: DBL
    {-1, -1, -1}  // 7: DRB
};

// Right-handed face indices (f0 x f1 = f2) for each corner slot:
// Faces: 0:U(+Y), 1:D(-Y), 2:L(+X), 3:R(-X), 4:F(+Z), 5:B(-Z)
constexpr int kCornerFaces[8][3] = {
    {0, 3, 4}, // URF: (+Y) x (-X) = +Z
    {0, 4, 2}, // UFL: (+Y) x (+Z) = +X
    {0, 2, 5}, // ULB: (+Y) x (+X) = -Z
    {0, 5, 3}, // UBR: (+Y) x (-Z) = -X
    {1, 4, 3}, // DFR: (-Y) x (+Z) = -X
    {1, 2, 4}, // DLF: (-Y) x (+X) = +Z
    {1, 5, 2}, // DBL: (-Y) x (-Z) = +X
    {1, 3, 5}  // DRB: (-Y) x (-X) = -Z
};

// Edge positions in CubeState lattice:
// 0..3: UD-slice (FR, FL, BL, BR)
// 4..7: U layer (UR, UF, UL, UB)
// 8..11: D layer (DR, DF, DL, DB)
constexpr IntVec3 kEdgePos[12] = {
    {-1,  0, +1}, // 0: FR
    {+1,  0, +1}, // 1: FL
    {+1,  0, -1}, // 2: BL
    {-1,  0, -1}, // 3: BR
    {-1, +1,  0}, // 4: UR
    { 0, +1, +1}, // 5: UF
    {+1, +1,  0}, // 6: UL
    { 0, +1, -1}, // 7: UB
    {-1, -1,  0}, // 8: DR
    { 0, -1, +1}, // 9: DF
    {+1, -1,  0}, // 10: DL
    { 0, -1, -1}  // 11: DB
};

// Primary & secondary face indices for each edge slot
constexpr int kEdgeFaces[12][2] = {
    {4, 3}, // 0: FR
    {4, 2}, // 1: FL
    {5, 2}, // 2: BL
    {5, 3}, // 3: BR
    {0, 3}, // 4: UR
    {0, 4}, // 5: UF
    {0, 2}, // 6: UL
    {0, 5}, // 7: UB
    {1, 3}, // 8: DR
    {1, 4}, // 9: DF
    {1, 2}, // 10: DL
    {1, 5}  // 11: DB
};

// Reference sticker color for edge piece e in 0..11
constexpr int kEdgeRefColor[12] = {
    4, 4, 5, 5, // FR(F), FL(F), BL(B), BR(B)
    0, 0, 0, 0, // UR..UB (U)
    1, 1, 1, 1  // DR..DB (D)
};

// 10 G1 moves mapped to Move enum indices (0..17):
// U, U', U2, D, D', D2, L2, R2, F2, B2
constexpr int kG1Moves[10] = {0, 1, 2, 3, 4, 5, 8, 11, 14, 17};

struct CubieState {
    std::array<uint8_t, 8> cp{};
    std::array<uint8_t, 8> co{};
    std::array<uint8_t, 12> ep{};
    std::array<uint8_t, 12> eo{};
};

// Binomial coefficients C(n, k)
int C[13][5]{};

// Home ID lookup tables from CubeState homeId (0..25)
int homeIdToCorner[26]{};
int homeIdToEdge[26]{};

// Base move permutations extracted directly from CubeState
CubieState gMoveCube[18]{};

// Move tables
uint16_t gTwistMove[kNumTwist][18]{};
uint16_t gFlipMove[kNumFlip][18]{};
uint16_t gSliceMove[kNumSlice][18]{};
uint16_t gCPMove[kNumCP][10]{};
uint16_t gEP8Move[kNumEP8][10]{};
uint16_t gSPMove[kNumSP][10]{};

// 4-bit nibble-packed pruning tables
std::array<uint8_t, (kNumSlice * kNumTwist + 1) / 2> gPrunSliceTwist{};
std::array<uint8_t, (kNumSlice * kNumFlip + 1) / 2> gPrunSliceFlip{};
std::array<uint8_t, (kNumSP * kNumCP + 1) / 2> gPrunSliceCP{};
std::array<uint8_t, (kNumSP * kNumEP8 + 1) / 2> gPrunSliceEP8{};

std::once_flag gInitOnce;

template <std::size_t N>
inline uint8_t getNibble(const std::array<uint8_t, N>& arr, std::size_t idx) {
    const uint8_t b = arr[idx >> 1];
    return (idx & 1) ? ((b >> 4) & 0x0F) : (b & 0x0F);
}

template <std::size_t N>
inline void setNibble(std::array<uint8_t, N>& arr, std::size_t idx, uint8_t val) {
    uint8_t& b = arr[idx >> 1];
    if (idx & 1) {
        b = static_cast<uint8_t>((b & 0x0F) | ((val & 0x0F) << 4));
    } else {
        b = static_cast<uint8_t>((b & 0xF0) | (val & 0x0F));
    }
}

CubieState extractCubieState(const CubeState& s) {
    CubieState cs;
    for (int i = 0; i < 8; ++i) {
        const int cubieIdx = s.findCubieAt(kCornerPos[i]);
        const int hid = s.cubie(cubieIdx).homeId;
        cs.cp[i] = static_cast<uint8_t>(homeIdToCorner[hid]);
        uint8_t ori = 0;
        for (int o = 0; o < 3; ++o) {
            const int color = s.stickerOnFace(cubieIdx, kCornerFaces[i][o]);
            if (color == 0 || color == 1) { // U or D sticker
                ori = static_cast<uint8_t>(o);
                break;
            }
        }
        cs.co[i] = ori;
    }
    for (int i = 0; i < 12; ++i) {
        const int cubieIdx = s.findCubieAt(kEdgePos[i]);
        const int hid = s.cubie(cubieIdx).homeId;
        const int e = homeIdToEdge[hid];
        cs.ep[i] = static_cast<uint8_t>(e);
        const int color0 = s.stickerOnFace(cubieIdx, kEdgeFaces[i][0]);
        cs.eo[i] = (color0 == kEdgeRefColor[e]) ? 0 : 1;
    }
    return cs;
}

inline void multiplyCubie(const CubieState& a, const CubieState& m, CubieState& out) {
    for (int i = 0; i < 8; ++i) {
        const int p = m.cp[i];
        out.cp[i] = a.cp[p];
        out.co[i] = static_cast<uint8_t>((a.co[p] + m.co[i]) % 3);
    }
    for (int i = 0; i < 12; ++i) {
        const int p = m.ep[i];
        out.ep[i] = a.ep[p];
        out.eo[i] = static_cast<uint8_t>(a.eo[p] ^ m.eo[i]);
    }
}

int getTwist(const CubieState& cs) {
    int t = 0;
    for (int i = 0; i < 7; ++i) t = t * 3 + cs.co[i];
    return t;
}

void setTwist(CubieState& cs, int twist) {
    int parity = 0;
    for (int i = 6; i >= 0; --i) {
        const int v = twist % 3;
        cs.co[i] = static_cast<uint8_t>(v);
        parity += v;
        twist /= 3;
    }
    cs.co[7] = static_cast<uint8_t>((3 - (parity % 3)) % 3);
}

int getFlip(const CubieState& cs) {
    int f = 0;
    for (int i = 0; i < 11; ++i) f = (f << 1) | cs.eo[i];
    return f;
}

void setFlip(CubieState& cs, int flip) {
    int parity = 0;
    for (int i = 10; i >= 0; --i) {
        const int v = flip & 1;
        cs.eo[i] = static_cast<uint8_t>(v);
        parity ^= v;
        flip >>= 1;
    }
    cs.eo[11] = static_cast<uint8_t>(parity);
}

int getSlice(const CubieState& cs) {
    int s = 0;
    int r = 0;
    for (int j = 0; j < 12; ++j) {
        if (cs.ep[j] < 4) {
            ++r;
            s += C[j][r];
        }
    }
    return s;
}

void setSlice(CubieState& cs, int slice) {
    for (int j = 0; j < 12; ++j) cs.ep[j] = 4; // non-slice marker
    int r = 3;
    for (int j = 11; j >= 0 && r >= 0; --j) {
        if (slice >= C[j][r + 1]) {
            slice -= C[j][r + 1];
            cs.ep[j] = static_cast<uint8_t>(r);
            --r;
        }
    }
}

template <int N>
int encodePerm(const uint8_t* p) {
    int idx = 0;
    for (int i = 0; i < N; ++i) {
        int inv = 0;
        for (int j = i + 1; j < N; ++j) {
            if (p[j] < p[i]) ++inv;
        }
        idx = idx * (N - i) + inv;
    }
    return idx;
}

template <int N>
void decodePerm(int idx, uint8_t* p) {
    int lehmer[N]{};
    for (int i = N - 1; i >= 0; --i) {
        const int base = N - i;
        lehmer[i] = idx % base;
        idx /= base;
    }
    bool used[N]{};
    for (int i = 0; i < N; ++i) {
        int cnt = lehmer[i];
        int val = 0;
        while (true) {
            if (!used[val]) {
                if (cnt == 0) break;
                --cnt;
            }
            ++val;
        }
        used[val] = true;
        p[i] = static_cast<uint8_t>(val);
    }
}

int getCP(const CubieState& cs) {
    return encodePerm<8>(cs.cp.data());
}

void setCP(CubieState& cs, int idx) {
    decodePerm<8>(idx, cs.cp.data());
}

int getEP8(const CubieState& cs) {
    uint8_t tmp[8];
    for (int i = 0; i < 8; ++i) tmp[i] = static_cast<uint8_t>(cs.ep[4 + i] - 4);
    return encodePerm<8>(tmp);
}

void setEP8(CubieState& cs, int idx) {
    uint8_t tmp[8];
    decodePerm<8>(idx, tmp);
    for (int i = 0; i < 4; ++i) cs.ep[i] = static_cast<uint8_t>(i);
    for (int i = 0; i < 8; ++i) cs.ep[4 + i] = static_cast<uint8_t>(tmp[i] + 4);
}

int getSP(const CubieState& cs) {
    return encodePerm<4>(cs.ep.data());
}

void setSP(CubieState& cs, int idx) {
    decodePerm<4>(idx, cs.ep.data());
    for (int i = 4; i < 12; ++i) cs.ep[i] = static_cast<uint8_t>(i);
}

void initTablesImpl() {
    // Binomial coefficients C[n][k]
    for (int n = 0; n <= 12; ++n) {
        for (int k = 0; k <= 4; ++k) {
            if (k == 0) C[n][k] = 1;
            else if (k > n) C[n][k] = 0;
            else C[n][k] = C[n - 1][k - 1] + C[n - 1][k];
        }
    }

    // Home ID mappings from solved CubeState
    CubeState solved;
    std::fill(std::begin(homeIdToCorner), std::end(homeIdToCorner), -1);
    std::fill(std::begin(homeIdToEdge), std::end(homeIdToEdge), -1);
    for (int i = 0; i < 8; ++i) {
        const int idx = solved.findCubieAt(kCornerPos[i]);
        homeIdToCorner[solved.cubie(idx).homeId] = i;
    }
    for (int i = 0; i < 12; ++i) {
        const int idx = solved.findCubieAt(kEdgePos[i]);
        homeIdToEdge[solved.cubie(idx).homeId] = i;
    }

    // Extract 18 move permutations directly from CubeState
    for (int m = 0; m < 18; ++m) {
        CubeState s;
        s.applyMove(static_cast<Move>(m));
        gMoveCube[m] = extractCubieState(s);
    }

    // Build move tables
    CubieState cs{}, tmp{};
    for (int i = 0; i < kNumTwist; ++i) {
        setTwist(cs, i);
        for (int m = 0; m < 18; ++m) {
            for (int k = 0; k < 8; ++k) {
                tmp.co[k] = static_cast<uint8_t>((cs.co[gMoveCube[m].cp[k]] + gMoveCube[m].co[k]) % 3);
            }
            gTwistMove[i][m] = static_cast<uint16_t>(getTwist(tmp));
        }
    }

    for (int i = 0; i < kNumFlip; ++i) {
        setFlip(cs, i);
        for (int m = 0; m < 18; ++m) {
            for (int k = 0; k < 12; ++k) {
                tmp.eo[k] = static_cast<uint8_t>(cs.eo[gMoveCube[m].ep[k]] ^ gMoveCube[m].eo[k]);
            }
            gFlipMove[i][m] = static_cast<uint16_t>(getFlip(tmp));
        }
    }

    for (int i = 0; i < kNumSlice; ++i) {
        setSlice(cs, i);
        for (int m = 0; m < 18; ++m) {
            for (int k = 0; k < 12; ++k) {
                tmp.ep[k] = cs.ep[gMoveCube[m].ep[k]];
            }
            gSliceMove[i][m] = static_cast<uint16_t>(getSlice(tmp));
        }
    }

    for (int i = 0; i < kNumCP; ++i) {
        setCP(cs, i);
        for (int gm = 0; gm < 10; ++gm) {
            const int m = kG1Moves[gm];
            for (int k = 0; k < 8; ++k) {
                tmp.cp[k] = cs.cp[gMoveCube[m].cp[k]];
            }
            gCPMove[i][gm] = static_cast<uint16_t>(getCP(tmp));
        }
    }

    for (int i = 0; i < kNumEP8; ++i) {
        setEP8(cs, i);
        for (int gm = 0; gm < 10; ++gm) {
            const int m = kG1Moves[gm];
            for (int k = 4; k < 12; ++k) {
                tmp.ep[k] = cs.ep[gMoveCube[m].ep[k]];
            }
            gEP8Move[i][gm] = static_cast<uint16_t>(getEP8(tmp));
        }
    }

    for (int i = 0; i < kNumSP; ++i) {
        setSP(cs, i);
        for (int gm = 0; gm < 10; ++gm) {
            const int m = kG1Moves[gm];
            for (int k = 0; k < 4; ++k) {
                tmp.ep[k] = cs.ep[gMoveCube[m].ep[k]];
            }
            gSPMove[i][gm] = static_cast<uint16_t>(getSP(tmp));
        }
    }

    // Build pruning tables via bidirectional/hybrid BFS (0x0F = unvisited)
    auto buildPrun2 = [](auto& prunArr, int totalStates, int nCoord2,
                         auto nextStateFn, int numMoves) {
        prunArr.fill(0xFF);
        setNibble(prunArr, 0, 0);
        int done = 1;
        uint8_t depth = 0;
        while (done < totalStates && depth < 14) {
            const bool backward = (done > totalStates / 2);
            if (!backward) {
                for (int idx = 0; idx < totalStates; ++idx) {
                    if (getNibble(prunArr, idx) == depth) {
                        const int c1 = idx / nCoord2;
                        const int c2 = idx - c1 * nCoord2;
                        for (int m = 0; m < numMoves; ++m) {
                            const int nIdx = nextStateFn(c1, c2, m);
                            if (getNibble(prunArr, nIdx) == 0x0F) {
                                setNibble(prunArr, nIdx, static_cast<uint8_t>(depth + 1));
                                ++done;
                            }
                        }
                    }
                }
            } else {
                for (int idx = 0; idx < totalStates; ++idx) {
                    if (getNibble(prunArr, idx) == 0x0F) {
                        const int c1 = idx / nCoord2;
                        const int c2 = idx - c1 * nCoord2;
                        for (int m = 0; m < numMoves; ++m) {
                            const int nIdx = nextStateFn(c1, c2, m);
                            if (getNibble(prunArr, nIdx) == depth) {
                                setNibble(prunArr, idx, static_cast<uint8_t>(depth + 1));
                                ++done;
                                break;
                            }
                        }
                    }
                }
            }
            ++depth;
        }
    };

    buildPrun2(gPrunSliceTwist, kNumSlice * kNumTwist, kNumTwist,
               [](int s, int t, int m) { return gSliceMove[s][m] * kNumTwist + gTwistMove[t][m]; }, 18);

    buildPrun2(gPrunSliceFlip, kNumSlice * kNumFlip, kNumFlip,
               [](int s, int f, int m) { return gSliceMove[s][m] * kNumFlip + gFlipMove[f][m]; }, 18);

    buildPrun2(gPrunSliceCP, kNumSP * kNumCP, kNumCP,
               [](int sp, int cp, int gm) { return gSPMove[sp][gm] * kNumCP + gCPMove[cp][gm]; }, 10);

    buildPrun2(gPrunSliceEP8, kNumSP * kNumEP8, kNumEP8,
               [](int sp, int ep8, int gm) { return gSPMove[sp][gm] * kNumEP8 + gEP8Move[ep8][gm]; }, 10);
}

inline bool pruneAxis(int axis, int lastAxis) {
    if (lastAxis < 0) return false;
    if (axis == lastAxis) return true;
    // Commuting opposite faces (U/D, L/R, F/B): canonical order (lower axis first)
    if ((axis >> 1) == (lastAxis >> 1) && axis < lastAxis) return true;
    return false;
}

inline bool isG1Move(int m) {
    return (m < 6) || (m % 3 == 2); // U*, D*, or *2
}

struct SearchContext {
    CubieState rootCubie;
    int phase1Moves[30]{};
    int phase2Moves[30]{};
    int bestMoves[30]{};
    int bestLen = 100;
    int maxTarget = 25;
    int satisfactoryLen = 21;
    uint64_t nodeCount = 0;
    uint64_t maxNodes = 2000000;

    bool searchPhase2(int sp, int cp, int ep8, int depth2, int maxDepth2, int lastAxis) {
        if (sp == 0 && cp == 0 && ep8 == 0) {
            return true;
        }
        const int h1 = getNibble(gPrunSliceCP, sp * kNumCP + cp);
        const int h2 = getNibble(gPrunSliceEP8, sp * kNumEP8 + ep8);
        const int h = std::max(h1, h2);
        if (depth2 + h > maxDepth2) return false;
        if (++nodeCount > maxNodes && bestLen <= maxTarget) return false;

        for (int gm = 0; gm < 10; ++gm) {
            const int m = kG1Moves[gm];
            const int axis = m / 3;
            if (depth2 == 0 ? (axis == lastAxis) : pruneAxis(axis, lastAxis)) continue;

            const int nsp = gSPMove[sp][gm];
            const int ncp = gCPMove[cp][gm];
            const int nep8 = gEP8Move[ep8][gm];
            phase2Moves[depth2] = m;
            if (searchPhase2(nsp, ncp, nep8, depth2 + 1, maxDepth2, axis)) {
                return true;
            }
        }
        return false;
    }

    bool searchPhase1(int slice, int twist, int flip, int depth1, int maxDepth1, int lastAxis) {
        const int h1 = getNibble(gPrunSliceTwist, slice * kNumTwist + twist);
        const int h2 = getNibble(gPrunSliceFlip, slice * kNumFlip + flip);
        const int h = std::max(h1, h2);
        if (depth1 + h > maxDepth1) return false;
        if (++nodeCount > maxNodes && bestLen <= maxTarget) return false;

        if (depth1 == maxDepth1) {
            if (slice != 0 || twist != 0 || flip != 0) return false;
            if (depth1 > 0 && isG1Move(phase1Moves[depth1 - 1])) return false;

            // Compute exact Phase 2 state by applying Phase 1 moves to rootCubie
            CubieState cur = rootCubie;
            CubieState nxt{};
            for (int i = 0; i < depth1; ++i) {
                multiplyCubie(cur, gMoveCube[phase1Moves[i]], nxt);
                cur = nxt;
            }
            const int cp = getCP(cur);
            const int ep8 = getEP8(cur);
            const int sp = getSP(cur);

            const int maxD2 = std::min(maxTarget - depth1, bestLen - 1 - depth1);
            const int minD2 = std::max(
                static_cast<int>(getNibble(gPrunSliceCP, sp * kNumCP + cp)),
                static_cast<int>(getNibble(gPrunSliceEP8, sp * kNumEP8 + ep8))
            );
            if (minD2 > maxD2) return false;

            for (int d2 = minD2; d2 <= maxD2; ++d2) {
                if (searchPhase2(sp, cp, ep8, 0, d2, lastAxis)) {
                    const int total = depth1 + d2;
                    if (total < bestLen) {
                        bestLen = total;
                        for (int i = 0; i < depth1; ++i) bestMoves[i] = phase1Moves[i];
                        for (int i = 0; i < d2; ++i) bestMoves[depth1 + i] = phase2Moves[i];
                        if (bestLen <= maxDepth1 || (maxDepth1 >= 5 && bestLen <= satisfactoryLen)) return true;
                    }
                    break;
                }
            }
            return false;
        }

        for (int m = 0; m < 18; ++m) {
            const int axis = m / 3;
            if (pruneAxis(axis, lastAxis)) continue;

            const int nslice = gSliceMove[slice][m];
            const int ntwist = gTwistMove[twist][m];
            const int nflip  = gFlipMove[flip][m];
            phase1Moves[depth1] = m;
            if (searchPhase1(nslice, ntwist, nflip, depth1 + 1, maxDepth1, axis)) {
                return true;
            }
            if (nodeCount > maxNodes && bestLen <= maxTarget) return false;
        }
        return false;
    }
};

} // namespace

void CubeSolver::init() {
    std::call_once(gInitOnce, initTablesImpl);
}

std::size_t CubeSolver::memoryUsageBytes() {
    return sizeof(gTwistMove) + sizeof(gFlipMove) + sizeof(gSliceMove)
         + sizeof(gCPMove) + sizeof(gEP8Move) + sizeof(gSPMove)
         + gPrunSliceTwist.size() + gPrunSliceFlip.size()
         + gPrunSliceCP.size() + gPrunSliceEP8.size();
}

std::vector<Move> CubeSolver::solve(const CubeState& state, int maxMoves) {
    init();
    if (state.isSolved()) return {};

    SearchContext ctx;
    ctx.rootCubie = extractCubieState(state);
    ctx.maxTarget = maxMoves;
    ctx.satisfactoryLen = std::min(21, maxMoves);

    const int slice0 = getSlice(ctx.rootCubie);
    const int twist0 = getTwist(ctx.rootCubie);
    const int flip0  = getFlip(ctx.rootCubie);

    const int minD1 = std::max(
        static_cast<int>(getNibble(gPrunSliceTwist, slice0 * kNumTwist + twist0)),
        static_cast<int>(getNibble(gPrunSliceFlip, slice0 * kNumFlip + flip0))
    );

    for (int d1 = minD1; d1 <= maxMoves; ++d1) {
        if (d1 >= ctx.bestLen) break;
        if (ctx.searchPhase1(slice0, twist0, flip0, 0, d1, -1)) {
            break;
        }
        if (ctx.bestLen <= maxMoves && (d1 >= 12 || ctx.nodeCount > ctx.maxNodes)) {
            break;
        }
    }

    if (ctx.bestLen > maxMoves) {
        // Retry with expanded node budget if needed
        ctx.maxNodes = 20000000;
        for (int d1 = minD1; d1 <= maxMoves; ++d1) {
            if (d1 >= ctx.bestLen) break;
            if (ctx.searchPhase1(slice0, twist0, flip0, 0, d1, -1)) {
                break;
            }
            if (ctx.bestLen <= maxMoves && d1 >= 14) break;
        }
    }

    std::vector<Move> result;
    if (ctx.bestLen <= maxMoves) {
        result.reserve(ctx.bestLen);
        for (int i = 0; i < ctx.bestLen; ++i) {
            result.push_back(static_cast<Move>(ctx.bestMoves[i]));
        }
    }
    return result;
}

} // namespace cube
