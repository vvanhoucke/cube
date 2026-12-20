#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace cube {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kHalfPi = 1.57079632679489661923;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    constexpr double operator[](int i) const {
        return i == 0 ? x : (i == 1 ? y : z);
    }
    constexpr double& operator[](int i) {
        return i == 0 ? x : (i == 1 ? y : z);
    }

    constexpr Vec3 operator+() const { return *this; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }

    constexpr Vec3& operator+=(const Vec3& o) {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& o) {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }
    constexpr Vec3& operator/=(double s) {
        x /= s;
        y /= s;
        z /= s;
        return *this;
    }

    constexpr double normSq() const { return x * x + y * y + z * z; }
    inline double norm() const { return std::sqrt(normSq()); }

    inline Vec3 normalized(const Vec3& fallback = Vec3{0.0, 0.0, 0.0}) const {
        const double n = norm();
        if (n <= 1e-15) return fallback;
        return (*this) / n;
    }
};

constexpr inline Vec3 operator*(double s, const Vec3& v) {
    return {s * v.x, s * v.y, s * v.z};
}

constexpr inline double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline Vec3 clampVec(const Vec3& v, const Vec3& lo, const Vec3& hi) {
    return {
        std::clamp(v.x, lo.x, hi.x),
        std::clamp(v.y, lo.y, hi.y),
        std::clamp(v.z, lo.z, hi.z)
    };
}

inline void orthonormalBasis(const Vec3& n, Vec3& t1, Vec3& t2) {
    if (std::abs(n.x) < 0.57735) {
        t1 = cross(n, Vec3{1.0, 0.0, 0.0}).normalized();
    } else {
        t1 = cross(n, Vec3{0.0, 1.0, 0.0}).normalized();
    }
    t2 = cross(n, t1).normalized();
}

struct Mat3 {
    double m[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

    constexpr Mat3() = default;
    constexpr Mat3(double m00, double m01, double m02,
                   double m10, double m11, double m12,
                   double m20, double m21, double m22)
        : m{{m00, m01, m02}, {m10, m11, m12}, {m20, m21, m22}} {}

    static constexpr Mat3 identity() { return Mat3{}; }

    static constexpr Mat3 zero() {
        return Mat3(0, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    static constexpr Mat3 diag(double d0, double d1, double d2) {
        return Mat3(d0, 0, 0, 0, d1, 0, 0, 0, d2);
    }

    static constexpr Mat3 fromCols(const Vec3& c0, const Vec3& c1, const Vec3& c2) {
        return Mat3(
            c0.x, c1.x, c2.x,
            c0.y, c1.y, c2.y,
            c0.z, c1.z, c2.z
        );
    }

    static constexpr Mat3 skew(const Vec3& v) {
        return Mat3(
            0.0, -v.z, v.y,
            v.z, 0.0, -v.x,
            -v.y, v.x, 0.0
        );
    }

    constexpr double operator()(int r, int c) const { return m[r][c]; }
    constexpr double& operator()(int r, int c) { return m[r][c]; }

    constexpr Vec3 col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
    constexpr Vec3 row(int r) const { return {m[r][0], m[r][1], m[r][2]}; }

    constexpr Mat3 operator+(const Mat3& o) const {
        return Mat3(
            m[0][0] + o.m[0][0], m[0][1] + o.m[0][1], m[0][2] + o.m[0][2],
            m[1][0] + o.m[1][0], m[1][1] + o.m[1][1], m[1][2] + o.m[1][2],
            m[2][0] + o.m[2][0], m[2][1] + o.m[2][1], m[2][2] + o.m[2][2]
        );
    }

    constexpr Mat3 operator-(const Mat3& o) const {
        return Mat3(
            m[0][0] - o.m[0][0], m[0][1] - o.m[0][1], m[0][2] - o.m[0][2],
            m[1][0] - o.m[1][0], m[1][1] - o.m[1][1], m[1][2] - o.m[1][2],
            m[2][0] - o.m[2][0], m[2][1] - o.m[2][1], m[2][2] - o.m[2][2]
        );
    }

    constexpr Mat3 operator*(double s) const {
        return Mat3(
            m[0][0] * s, m[0][1] * s, m[0][2] * s,
            m[1][0] * s, m[1][1] * s, m[1][2] * s,
            m[2][0] * s, m[2][1] * s, m[2][2] * s
        );
    }

    constexpr Vec3 operator*(const Vec3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    constexpr Mat3 operator*(const Mat3& o) const {
        Mat3 r = Mat3::zero();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
            }
        }
        return r;
    }

    constexpr Mat3 transpose() const {
        return Mat3(
            m[0][0], m[1][0], m[2][0],
            m[0][1], m[1][1], m[2][1],
            m[0][2], m[1][2], m[2][2]
        );
    }

    constexpr double trace() const { return m[0][0] + m[1][1] + m[2][2]; }

    constexpr double determinant() const {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
             - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }

    inline Mat3 inverse() const {
        const double c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
        const double c01 = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
        const double c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
        const double det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
        if (std::abs(det) <= 1e-18) return Mat3::identity();
        const double invDet = 1.0 / det;
        return Mat3(
            c00 * invDet,
            -(m[0][1] * m[2][2] - m[0][2] * m[2][1]) * invDet,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet,
            c01 * invDet,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet,
            -(m[0][0] * m[1][2] - m[0][2] * m[1][0]) * invDet,
            c02 * invDet,
            -(m[0][0] * m[2][1] - m[0][1] * m[2][0]) * invDet,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet
        );
    }
};

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static constexpr Quat identity() { return Quat{1.0, 0.0, 0.0, 0.0}; }

    constexpr Quat operator-() const { return {-w, -x, -y, -z}; }
    constexpr Quat operator+(const Quat& o) const { return {w + o.w, x + o.x, y + o.y, z + o.z}; }
    constexpr Quat operator-(const Quat& o) const { return {w - o.w, x - o.x, y - o.y, z - o.z}; }
    constexpr Quat operator*(double s) const { return {w * s, x * s, y * s, z * s}; }

    constexpr Quat operator*(const Quat& o) const {
        return {
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w
        };
    }

    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }

    constexpr double normSq() const { return w * w + x * x + y * y + z * z; }
    inline double norm() const { return std::sqrt(normSq()); }

    inline Quat normalized() const {
        const double n = norm();
        if (n <= 1e-15) return Quat::identity();
        const double inv = 1.0 / n;
        return {w * inv, x * inv, y * inv, z * inv};
    }

    inline Quat inverse() const {
        const double n2 = normSq();
        if (n2 <= 1e-15) return Quat::identity();
        const double inv = 1.0 / n2;
        return {w * inv, -x * inv, -y * inv, -z * inv};
    }

    constexpr Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = 2.0 * cross(u, v);
        return v + w * t + cross(u, t);
    }
};

constexpr inline double dot(const Quat& a, const Quat& b) {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Quat axisAngleToQuat(const Vec3& axis, double angle) {
    const double half = 0.5 * angle;
    const Vec3 n = axis.normalized(Vec3{1.0, 0.0, 0.0});
    const double s = std::sin(half);
    return Quat{std::cos(half), n.x * s, n.y * s, n.z * s}.normalized();
}

// Exponential map for incremental rotation vector delta = omega * dt:
// Returns exp(0.5 * delta) = [cos(|delta|/2), sin(|delta|/2) * delta / |delta|]
inline Quat expMap(const Vec3& omega_dt) {
    const double thetaSq = omega_dt.normSq();
    if (thetaSq < 1e-16) {
        // 2nd-order Taylor: cos(t/2) ~ 1 - t^2/8, sin(t/2)/t ~ 0.5 - t^2/48
        const double w = 1.0 - thetaSq * 0.125;
        const double s = 0.5 - thetaSq / 48.0;
        return Quat{w, omega_dt.x * s, omega_dt.y * s, omega_dt.z * s}.normalized();
    }
    const double theta = std::sqrt(thetaSq);
    const double half = 0.5 * theta;
    const double s = std::sin(half) / theta;
    return Quat{std::cos(half), omega_dt.x * s, omega_dt.y * s, omega_dt.z * s}.normalized();
}

inline double quatAngle(const Quat& q) {
    const Quat u = q.normalized();
    const double wAbs = std::clamp(std::abs(u.w), 0.0, 1.0);
    return 2.0 * std::acos(wAbs);
}

inline double quatAngle(const Quat& a, const Quat& b) {
    const double d = std::clamp(std::abs(dot(a.normalized(), b.normalized())), 0.0, 1.0);
    return 2.0 * std::acos(d);
}

inline void quatToAxisAngle(const Quat& q, Vec3& outAxis, double& outAngle) {
    Quat u = q.normalized();
    if (u.w < 0.0) u = -u;
    const double vNorm = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
    if (vNorm < 1e-12) {
        outAxis = Vec3{1.0, 0.0, 0.0};
        outAngle = 0.0;
        return;
    }
    outAxis = Vec3{u.x / vNorm, u.y / vNorm, u.z / vNorm};
    outAngle = 2.0 * std::atan2(vNorm, u.w);
}

inline Mat3 quatToMat3(const Quat& qIn) {
    const Quat q = qIn.normalized();
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;

    return Mat3(
        1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
        2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
        2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)
    );
}

inline Quat mat3ToQuat(const Mat3& R) {
    const double tr = R.trace();
    Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (R(2, 1) - R(1, 2)) / s;
        q.y = (R(0, 2) - R(2, 0)) / s;
        q.z = (R(1, 0) - R(0, 1)) / s;
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
        const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
        q.w = (R(2, 1) - R(1, 2)) / s;
        q.x = 0.25 * s;
        q.y = (R(0, 1) + R(1, 0)) / s;
        q.z = (R(0, 2) + R(2, 0)) / s;
    } else if (R(1, 1) > R(2, 2)) {
        const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
        q.w = (R(0, 2) - R(2, 0)) / s;
        q.x = (R(0, 1) + R(1, 0)) / s;
        q.y = 0.25 * s;
        q.z = (R(1, 2) + R(2, 1)) / s;
    } else {
        const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
        q.w = (R(1, 0) - R(0, 1)) / s;
        q.x = (R(0, 2) + R(2, 0)) / s;
        q.y = (R(1, 2) + R(2, 1)) / s;
        q.z = 0.25 * s;
    }
    return q.normalized();
}

inline Quat slerp(const Quat& a, const Quat& bIn, double t) {
    Quat qa = a.normalized();
    Quat qb = bIn.normalized();
    double d = dot(qa, qb);
    if (d < 0.0) {
        qb = -qb;
        d = -d;
    }
    if (d > 0.9995) {
        return (qa * (1.0 - t) + qb * t).normalized();
    }
    const double theta0 = std::acos(std::clamp(d, -1.0, 1.0));
    const double theta = theta0 * t;
    const double sinTheta = std::sin(theta);
    const double sinTheta0 = std::sin(theta0);
    const double s0 = std::cos(theta) - d * sinTheta / sinTheta0;
    const double s1 = sinTheta / sinTheta0;
    return (qa * s0 + qb * s1).normalized();
}

// Oriented Bounding Box (axes columns are local X, Y, Z unit vectors in world frame)
struct OBB {
    Vec3 center;
    Mat3 axes = Mat3::identity();
    Vec3 halfExtents;

    static inline OBB fromPose(const Vec3& pos, const Quat& quat, const Vec3& halfExt) {
        return OBB{pos, quatToMat3(quat), halfExt};
    }
};

inline Vec3 closestPointOnOBB(const OBB& obb, const Vec3& p) {
    const Vec3 d = p - obb.center;
    Vec3 q = obb.center;
    for (int i = 0; i < 3; ++i) {
        const Vec3 axis = obb.axes.col(i);
        double dist = dot(d, axis);
        dist = std::clamp(dist, -obb.halfExtents[i], obb.halfExtents[i]);
        q += axis * dist;
    }
    return q;
}

inline std::array<Vec3, 8> obbCorners(const OBB& obb) {
    const Vec3 ax = obb.axes.col(0) * obb.halfExtents.x;
    const Vec3 ay = obb.axes.col(1) * obb.halfExtents.y;
    const Vec3 az = obb.axes.col(2) * obb.halfExtents.z;
    std::array<Vec3, 8> corners;
    int idx = 0;
    for (int sx : {-1, 1}) {
        for (int sy : {-1, 1}) {
            for (int sz : {-1, 1}) {
                corners[idx++] = obb.center + ax * static_cast<double>(sx)
                                            + ay * static_cast<double>(sy)
                                            + az * static_cast<double>(sz);
            }
        }
    }
    return corners;
}

// Sphere vs OBB collision query.
// outNormal points FROM sphere INTO OBB (so impulse +j_n * outNormal pushes OBB away from sphere).
// outPenetration > 0 when overlapping (or >= -margin when within margin).
inline bool sphereVsOBB(const Vec3& sphereCenter, double radius, const OBB& obb,
                        double margin, Vec3& outNormal, double& outPenetration, Vec3& outContactPoint) {
    const Vec3 local = obb.axes.transpose() * (sphereCenter - obb.center);
    const Vec3 clamped{
        std::clamp(local.x, -obb.halfExtents.x, obb.halfExtents.x),
        std::clamp(local.y, -obb.halfExtents.y, obb.halfExtents.y),
        std::clamp(local.z, -obb.halfExtents.z, obb.halfExtents.z)
    };
    const Vec3 diffLocal = local - clamped;
    const double distSq = diffLocal.normSq();

    if (distSq > 1e-24) {
        const double dist = std::sqrt(distSq);
        const double pen = radius - dist;
        if (pen < -margin) return false;
        const Vec3 nLocal = -(diffLocal / dist); // from sphere toward OBB
        outNormal = (obb.axes * nLocal).normalized();
        outPenetration = pen;
        outContactPoint = obb.center + obb.axes * clamped;
        return true;
    }

    // Sphere center is inside OBB: pick shallowest face exit
    double minGap = obb.halfExtents.x - std::abs(local.x);
    int bestAxis = 0;
    double sign = (local.x >= 0.0) ? 1.0 : -1.0;

    const double gapY = obb.halfExtents.y - std::abs(local.y);
    if (gapY < minGap) {
        minGap = gapY;
        bestAxis = 1;
        sign = (local.y >= 0.0) ? 1.0 : -1.0;
    }
    const double gapZ = obb.halfExtents.z - std::abs(local.z);
    if (gapZ < minGap) {
        minGap = gapZ;
        bestAxis = 2;
        sign = (local.z >= 0.0) ? 1.0 : -1.0;
    }

    Vec3 surfLocal = local;
    surfLocal[bestAxis] = sign * obb.halfExtents[bestAxis];
    Vec3 nLocal{0.0, 0.0, 0.0};
    nLocal[bestAxis] = -sign; // from sphere (near face) inward to OBB
    outNormal = (obb.axes * nLocal).normalized();
    outPenetration = radius + minGap;
    outContactPoint = obb.center + obb.axes * surfLocal;
    return true;
}

// Closest point on segment [segA, segB] to OBB via iterative refinement (exact enough for small capsules)
inline Vec3 closestPointOnSegmentToOBB(const Vec3& segA, const Vec3& segB, const OBB& obb) {
    const Vec3 ab = segB - segA;
    const double lenSq = ab.normSq();
    if (lenSq < 1e-18) return segA;

    // Sample 5 points + 6 alternating projections between segment and OBB
    double bestT = 0.0;
    double bestDistSq = 1e30;
    for (int i = 0; i <= 4; ++i) {
        const double t = 0.25 * i;
        const Vec3 p = segA + ab * t;
        const Vec3 q = closestPointOnOBB(obb, p);
        const double d2 = (p - q).normSq();
        if (d2 < bestDistSq) {
            bestDistSq = d2;
            bestT = t;
        }
    }
    Vec3 p = segA + ab * bestT;
    for (int iter = 0; iter < 6; ++iter) {
        const Vec3 q = closestPointOnOBB(obb, p);
        const double t = std::clamp(dot(q - segA, ab) / lenSq, 0.0, 1.0);
        p = segA + ab * t;
    }
    return p;
}

inline bool capsuleVsOBB(const Vec3& segA, const Vec3& segB, double radius, const OBB& obb,
                         double margin, Vec3& outNormal, double& outPenetration, Vec3& outContactPoint) {
    const Vec3 pSeg = closestPointOnSegmentToOBB(segA, segB, obb);
    return sphereVsOBB(pSeg, radius, obb, margin, outNormal, outPenetration, outContactPoint);
}

// Separating Axis Theorem for OBB vs OBB.
// outNormal points FROM a INTO b.
inline bool obbVsOBB(const OBB& a, const OBB& b, double margin,
                     Vec3& outNormal, double& outPenetration, Vec3& outContactPoint) {
    const Vec3 t = b.center - a.center;
    double R[3][3], absR[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            R[i][j] = dot(a.axes.col(i), b.axes.col(j));
            absR[i][j] = std::abs(R[i][j]) + 1e-12;
        }
    }

    double minPen = 1e30;
    Vec3 bestAxis{0.0, 1.0, 0.0};

    auto testAxis = [&](const Vec3& axis, double projCenter, double ra, double rb) -> bool {
        const double lenSq = axis.normSq();
        if (lenSq < 1e-12) return true;
        const double invLen = 1.0 / std::sqrt(lenSq);
        const double dist = std::abs(projCenter) * invLen;
        const double sumExt = (ra + rb) * invLen;
        const double pen = sumExt - dist;
        if (pen < -margin) return false;
        if (pen < minPen) {
            minPen = pen;
            bestAxis = (projCenter >= 0.0 ? axis : -axis) * invLen;
        }
        return true;
    };

    // 3 face axes of A
    for (int i = 0; i < 3; ++i) {
        const Vec3 axis = a.axes.col(i);
        const double proj = dot(t, axis);
        const double ra = a.halfExtents[i];
        const double rb = b.halfExtents.x * absR[i][0] + b.halfExtents.y * absR[i][1] + b.halfExtents.z * absR[i][2];
        if (!testAxis(axis, proj, ra, rb)) return false;
    }

    // 3 face axes of B
    for (int j = 0; j < 3; ++j) {
        const Vec3 axis = b.axes.col(j);
        const double proj = dot(t, axis);
        const double ra = a.halfExtents.x * absR[0][j] + a.halfExtents.y * absR[1][j] + a.halfExtents.z * absR[2][j];
        const double rb = b.halfExtents[j];
        if (!testAxis(axis, proj, ra, rb)) return false;
    }

    // 9 edge-edge cross products
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const Vec3 axis = cross(a.axes.col(i), b.axes.col(j));
            if (axis.normSq() < 1e-10) continue;
            const double proj = dot(t, axis);
            const int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            const int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
            const double ra = a.halfExtents[i1] * absR[i2][j] + a.halfExtents[i2] * absR[i1][j];
            const double rb = b.halfExtents[j1] * absR[i][j2] + b.halfExtents[j2] * absR[i][j1];
            if (!testAxis(axis, proj, ra, rb)) return false;
        }
    }

    outNormal = bestAxis;
    outPenetration = minPen;
    const Vec3 pOnA = closestPointOnOBB(a, b.center);
    const Vec3 pOnB = closestPointOnOBB(b, a.center);
    outContactPoint = 0.5 * (pOnA + pOnB);
    return true;
}

} // namespace cube
