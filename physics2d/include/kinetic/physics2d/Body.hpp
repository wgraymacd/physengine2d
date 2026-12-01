#pragma once

#include <cstdint>

#include <kinetic/core/Vec2.hpp>

namespace kin {

enum class BodyType {
    Static,    // never moves; infinite mass
    Kinematic, // moved by setting its velocity; pushes others, is never pushed
    Dynamic    // fully simulated
};

struct BodyDef {
    BodyType type{BodyType::Dynamic};
    // r_O: initial world position of the body origin. For dynamic bodies,
    // r_C = r_O + R(theta) * c is derived later from attached shapes.
    Vec2 position{};
    Real angle{0};           // theta: initial CCW orientation, in radians
    Vec2 linearVelocity{};   // v_C: initial center-of-mass velocity
    Real angularVelocity{0}; // omega: initial angular velocity
    Real linearDamping{0};
    Real angularDamping{0};
    Real gravityScale{1};
    bool fixedRotation{false}; // infinite rotational inertia
    std::uint64_t userData{
        0}; // for use by client: map handles back to game objects
};

} // namespace kin
