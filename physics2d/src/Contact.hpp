#pragma once
#include <cstdint>

#include <kinetic/physics2d/Handle.hpp>

#include "Narrowphase.hpp"

namespace kin {

// A persistent contact between two shapes. It lives as long as the shapes'
// AABBs overlap (not just while they touch), which is what lets accumulated
// impulses carry over between frames.
struct Contact {
    ShapeId shapeA; // shapeA.index < shapeB.index
    ShapeId shapeB;
    std::uint32_t bodyA{0}; // body slots, cached
    std::uint32_t bodyB{0};
    Manifold manifold;
    Real friction{0};
    Real restitution{0};
    bool touching{false}; // manifold.count > 0 after the last update
    bool sensor{false};   // reports events only; never reaches the solver
};

inline std::uint64_t pairKey(std::uint32_t a, std::uint32_t b) {
    return (static_cast<std::uint64_t>(a) << 32) | b;
}

inline std::uint64_t contactKey(const Contact& c) {
    return pairKey(c.shapeA.index, c.shapeB.index);
}

} // namespace kin
