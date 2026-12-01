#pragma once

#include <cstddef>
#include <memory>
#include <span>

#include <kinetic/core/DebugDraw.hpp>
#include <kinetic/core/Transform2.hpp>
#include <kinetic/core/Vec2.hpp>
#include <kinetic/physics2d/Body.hpp>
#include <kinetic/physics2d/Constants.hpp>
#include <kinetic/physics2d/Events.hpp>
#include <kinetic/physics2d/Geometry.hpp>
#include <kinetic/physics2d/Handle.hpp>
#include <kinetic/physics2d/Shape.hpp>

namespace kin {

struct WorldDef {
    Vec2 gravity{0, Real(-9.81)};
    int velocityIterations{8};
    Real contactMargin{0};     // >0 enables speculative contacts
    Real baumgarte{Real(0.2)}; // fraction of penetration corrected per step
    Real linearSlop{kLinearSlop};
    Real restitutionThreshold{1}; // m/s: slower impacts don't bounce
};

struct DebugDrawOptions {
    bool shapes{true};
    bool contacts{false};
    bool aabbs{false};
    bool centersOfMass{false};
};

// The physics world. Public header only: all storage and algorithms live
// behind a private implementation (src/), so they can be reorganized freely.
//
// Units: meters, kilograms, seconds, radians. +Y up, counter-clockwise
// positive. Not thread-safe. Do not call mutating functions from inside event
// handling of the same world while a step is running (events are buffered to
// prevent this).
class World {
  public:
    World();
    explicit World(const WorldDef& def);
    ~World();
    World(World&&) noexcept;
    World& operator=(World&&) noexcept;
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    // ---- Lifetime -------------------------------------------------------
    BodyId createBody(const BodyDef& def);
    void destroyBody(BodyId body); // destroys its shapes too
    ShapeId createCircle(BodyId body, const ShapeDef& def, const Circle& circle);
    ShapeId createPolygon(BodyId body, const ShapeDef& def, const Polygon& polygon);
    ShapeId createBox(BodyId body, const ShapeDef& def, Real halfWidth, Real halfHeight);
    void destroyShape(ShapeId shape);
    bool isValid(BodyId body) const;
    bool isValid(ShapeId shape) const;

    // ---- Simulation -----------------------------------------------------
    // Advance by a FIXED dt (the caller owns the accumulator loop).
    void step(Real dt);

    // Valid until the next step().
    const WorldEvents& events() const;

    // ---- Body state -----------------------------------------------------
    BodyType bodyType(BodyId body) const;
    Transform2 bodyTransform(BodyId body) const; // body ORIGIN transform
    Vec2 worldCenter(BodyId body) const;         // r_C: center of mass in world space
    Vec2 linearVelocity(BodyId body) const;      // v_C: center-of-mass velocity
    Real angularVelocity(BodyId body) const;     // omega
    Real mass(BodyId body) const;                // m
    Real inertia(BodyId body) const;             // I_C: inertia about the center of mass

    void setLinearVelocity(BodyId body, Vec2 v);
    void setAngularVelocity(BodyId body, Real w);
    void setTransform(BodyId body, Vec2 position,
                      Real angle); // position = r_O; teleport

    // Forces accumulate until the next step(); impulses change velocity
    // immediately.
    void applyForce(BodyId body, Vec2 force,
                    Vec2 worldPoint);           // r = worldPoint - r_C
    void applyTorque(BodyId body, Real torque); // tau
    void applyLinearImpulse(BodyId body, Vec2 impulse,
                            Vec2 worldPoint); // J at r_F

    // ---- Diagnostics ----------------------------------------------------
    std::size_t bodyCount() const;
    std::size_t shapeCount() const;
    std::size_t contactCount() const;

    // alpha in [0, 1] blends previous and current state for smooth rendering
    void debugDraw(DebugDraw& draw, Real alpha = 1, const DebugDrawOptions& options = {}) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace kin
