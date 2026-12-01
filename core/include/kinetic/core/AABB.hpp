#pragma once

#include <algorithm>

#include <kinetic/core/Vec2.hpp>

namespace kin {

/// @brief axis-aligned bounding box
struct AABB {
    Vec2 lower;
    Vec2 upper;
};

/// @brief returns true if a and b overlap
inline bool overlaps(const AABB& a, const AABB& b) {
    // left_a <= right_b and
    // right_a >= left_b and
    // bottom_a <= top_b and
    // top_a >= bottom_b
    return a.lower.x <= b.upper.x && a.upper.x >= b.lower.x &&
           a.lower.y <= b.upper.y && a.upper.y >= b.lower.y;
}

/// @brief returns new AABB with (lower - margin) and (upper + margin)
inline AABB inflated(const AABB& b, Real margin) {
    return {
        {b.lower.x - margin, b.lower.y - margin},
        {b.upper.x + margin, b.upper.y + margin}
    };
}

/// @brief returns the AABB of both a and b
inline AABB combine(const AABB& a, const AABB& b) {
    return {
        {std::min(a.lower.x, b.lower.x), std::min(a.lower.y, b.lower.y)},
        {std::max(a.upper.x, b.upper.x), std::max(a.upper.y, b.upper.y)}
    };
}

} // namespace kin
