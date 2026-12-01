#pragma once

#include <kinetic/core/Real.hpp>

#include <cmath>

namespace kin {

struct Vec2 {
    Real x{0}, y{0};

    constexpr Vec2() = default;
    constexpr Vec2(Real x_, Real y_) : x(x_), y(y_) {}

    constexpr Vec2 operator-() const { return {-x, -y}; }
    constexpr Vec2& operator+=(Vec2 o) {
        x += o.x;
        y += o.y;
        return *this;
    }
    constexpr Vec2& operator-=(Vec2 o) {
        x -= o.x;
        y -= o.y;
        return *this;
    }
    constexpr Vec2& operator*=(Real s) {
        x *= s;
        y *= s;
        return *this;
    }
};

// constexpr is implicitly inline for functions and static data members
// if these lived in a .cpp file, each vector operation in a hot loop would
// become a real function call, killing performance
constexpr Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
constexpr Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
constexpr Vec2 operator*(Vec2 v, Real s) { return {v.x * s, v.y * s}; }
constexpr Vec2 operator*(Real s, Vec2 v) { return {v.x * s, v.y * s}; }
constexpr Vec2 operator/(Vec2 v, Real s) { return {v.x / s, v.y / s}; }

constexpr Real dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
constexpr Real cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
} // scalar z of the 3D cross
constexpr Vec2 cross(Vec2 v, Real s) {
    return {s * v.y, -s * v.x};
} // v x (s z^hat)
constexpr Vec2 cross(Real s, Vec2 v) {
    return {-s * v.y, s * v.x};
} // (s z^hat) x v: velocity of point r on a body spinning at s, same as doing
  // 3D cross product with v^vec = v_x x^hat + v_y y^hat and s^vec = s z^hat
constexpr Vec2 perp(Vec2 v) { return {-v.y, v.x}; } // 90 degrees CCW
constexpr Real lengthSq(Vec2 v) { return dot(v, v); }
inline Real length(Vec2 v) { return std::sqrt(lengthSq(v)); }

// returns zero vector for (near-)zero input instead of NaNs
inline Vec2 normalized(Vec2 v, Real eps = Real(1e-12)) {
    const Real l2 = lengthSq(v);
    return l2 > eps ? v / std::sqrt(l2) : Vec2{};
}

constexpr Vec2 lerp(Vec2 a, Vec2 b, Real t) { return a + (b - a) * t; }

} // namespace kin
