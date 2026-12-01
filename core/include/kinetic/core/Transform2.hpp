#pragma once

#include <cmath>

#include <kinetic/core/Vec2.hpp>

namespace kin {

struct Rot2 {
    // rotation stored as cos/sin of angle so rotating a vector never calls
    // trig; better performance than storing angle itself and better storage
    // than storing rotation matrix
    Real c{1}, s{0};

    constexpr Rot2() = default;
    explicit Rot2(Real angle) : c(std::cos(angle)), s(std::sin(angle)) {}

    // static makes function callable without requiring a Rot2 instance
    static constexpr Rot2 fromCosSin(Real c_, Real s_) {
        Rot2 r;
        r.c = c_;
        r.s = s_;
        return r;
    }

    Real angle() const { return std::atan2(s, c); }
};

inline Vec2 rotate(Rot2 q, Vec2 v) {
    return {q.c * v.x - q.s * v.y, q.s * v.x + q.c * v.y};
}
inline Vec2 inverseRotate(Rot2 q, Vec2 v) {
    return {q.c * v.x + q.s * v.y, -q.s * v.x + q.c * v.y};
}

// q * r  (apply r, then q)
inline Rot2 mul(Rot2 q, Rot2 r) {
    // called mul cuz rotation matrices, quaternions, and complex numbers are
    // combined via multiplication

    // trigonometric angle addition identity
    return Rot2::fromCosSin(q.c * r.c - q.s * r.s, q.s * r.c + q.c * r.s);
}
// q^-1 * r
inline Rot2 inverseMul(Rot2 q, Rot2 r) {
    // calculates the relative rotation from q to r (subtracting angle q from
    // angle r)
    return Rot2::fromCosSin(q.c * r.c + q.s * r.s, q.c * r.s - q.s * r.c);
}

// Rigid transform T(r) = R(theta) * r + r_O.
// p = r_O: world position of the local frame origin.
// q = R(theta): local-to-world rotation.
struct Transform2 {
    Vec2 p;
    Rot2 q;
};

inline Vec2 transform(const Transform2& xf, Vec2 v) {
    return rotate(xf.q, v) + xf.p;
}
inline Vec2 inverseTransform(const Transform2& xf, Vec2 v) {
    return inverseRotate(xf.q, v - xf.p);
}

// expresses transform `b` in the local frame of `a`  (a^-1 * b)
inline Transform2 relativeTransform(const Transform2& a, const Transform2& b) {
    return {inverseRotate(a.q, b.p - a.p), inverseMul(a.q, b.q)};
}

/// @brief Blend two transforms for render interpolation. Position is lerped;
/// rotation uses normalized lerp, which is accurate for the tiny per-step
/// angles involved.
inline Transform2 interpolate(const Transform2& a, const Transform2& b,
                              Real t) {
    Real c = (Real(1) - t) * a.q.c + t * b.q.c;
    Real s = (Real(1) - t) * a.q.s + t * b.q.s;
    const Real len = std::sqrt(c * c + s * s);
    if (len > Real(1e-12)) {
        c /= len;
        s /= len;
    } else {
        c = 1;
        s = 0;
    }
    return {lerp(a.p, b.p, t), Rot2::fromCosSin(c, s)};
}

} // namespace kin
