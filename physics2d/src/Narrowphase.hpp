#pragma once

#include <cstdint>

#include <kinetic/core/Transform2.hpp>
#include <kinetic/physics2d/Geometry.hpp>

namespace kin {

struct ManifoldPoint {
    Vec2 point; // world-space contact point (midway between the two surfaces)
    Real separation{0};    // < 0 means penetrating
    std::uint32_t id{0};   // identifies the geometric feature; same feature =>
                           // same id next frame
    Real normalImpulse{0}; // accumulated by the solver; carried across frames
                           // for warm starting
    Real tangentImpulse{0};
};

// Contact between shape A and shape B. `normal` is a world-space unit vector
// pointing from A toward B. Up to two points (a face-face polygon contact).
struct Manifold {
    Vec2 normal;
    ManifoldPoint points[2];
    int count{0};
};

// Generates the manifold for any shape pair (either argument order).
// `out.count == 0` means no contact (separated by more than `margin`).
// Impulses in `out` are left at zero; use transferImpulses() to warm start.
void collide(const Geometry& a, const Transform2& xfA, const Geometry& b,
             const Transform2& xfB, Real margin, Manifold& out);

// Copies accumulated impulses from the previous frame's manifold to points of
// the new manifold that have the same feature id.
inline void transferImpulses(const Manifold& previous, Manifold& next) {
    for (int i = 0; i < next.count; ++i) {
        for (int j = 0; j < previous.count; ++j) {
            if (next.points[i].id == previous.points[j].id) {
                next.points[i].normalImpulse = previous.points[j].normalImpulse;
                next.points[i].tangentImpulse =
                    previous.points[j].tangentImpulse;
                break;
            }
        }
    }
}

} // namespace kin
