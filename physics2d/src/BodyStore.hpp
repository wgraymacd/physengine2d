#pragma once

#include <cstdint>
#include <vector>

#include <kinetic/core/Transform2.hpp>
#include <kinetic/physics2d/Body.hpp>
#include <kinetic/physics2d/Handle.hpp>

#include "SlotAllocator.hpp"

namespace kin {

inline constexpr std::uint32_t kNullSlot = 0xFFFFFFFFu;

// Body data in structure-of-arrays form, indexed by slot. Arrays are split by
// access pattern:
//   HOT  : touched every step by integration and the solver
//   COLD : touched when bodies/shapes are created or queried
// Handles hide this layout, so it can later be compacted/reordered (e.g. sorted
// by island for cache locality) without changing the public API.
//
// Two reference points per body:
//   origin          : the frame shapes are defined in; reported to users (xf)
//   center of mass  : where the solver works (position); localCenter is the
//                     offset between them, derived from the attached shapes.
struct BodyStore {
    SlotAllocator slots;

    // ---- hot ----
    std::vector<Vec2> position;        // r_C: world position of the center of mass
    std::vector<Real> angle;           // theta: CCW orientation
    std::vector<Transform2> xf;        // T_O: {r_O, R(theta)}, origin frame transform
    std::vector<Transform2> prevXf;    // T_O from the previous step
    std::vector<Vec2> linearVelocity;  // v_C: center-of-mass velocity
    std::vector<Real> angularVelocity; // omega: angular velocity
    std::vector<Real> invMass;         // 1/m: 0 means infinite or immovable mass
    std::vector<Real> invInertia;      // 1/I_C: 0 means infinite rotational inertia
    std::vector<Vec2> force;           // F: accumulated world force
    std::vector<Real> torque;          // tau: accumulated out-of-plane torque

    // ---- cold ----
    std::vector<BodyType> type;
    std::vector<Vec2> localCenter; // c: center of mass in body-local coordinates
    std::vector<Real> mass;        // m
    std::vector<Real> inertia;     // I_C: inertia about the center of mass
    std::vector<Real> linearDamping;
    std::vector<Real> angularDamping;
    std::vector<Real> gravityScale;
    std::vector<std::uint8_t> fixedRotation;
    std::vector<std::uint32_t> firstShape; // head of this body's intrusive shape list
    std::vector<std::uint64_t> userData;

    template <class F> void forEachArray(F&& f) {
        f(position);
        f(angle);
        f(xf);
        f(prevXf);
        f(linearVelocity);
        f(angularVelocity);
        f(invMass);
        f(invInertia);
        f(force);
        f(torque);
        f(type);
        f(localCenter);
        f(mass);
        f(inertia);
        f(linearDamping);
        f(angularDamping);
        f(gravityScale);
        f(fixedRotation);
        f(firstShape);
        f(userData);
    }

    /// @brief resize all arrays in the body store
    void grow(std::size_t n) {
        forEachArray([n](auto& v) { v.resize(n); });
    }

    std::uint32_t create(const BodyDef& def) {
        const std::uint32_t s = slots.allocate();
        if (s >= position.size())
            grow(static_cast<std::size_t>(s) + 1);

        type[s] = def.type;
        angle[s] = def.angle;
        xf[s] = Transform2{def.position, Rot2(def.angle)};
        prevXf[s] = xf[s];
        position[s] = def.position; // origin == center of mass until shapes are added
        localCenter[s] = Vec2{};
        linearVelocity[s] = def.type == BodyType::Static ? Vec2{} : def.linearVelocity;
        angularVelocity[s] = def.type == BodyType::Static ? Real(0) : def.angularVelocity;
        invMass[s] = 0;
        invInertia[s] = 0;
        mass[s] = 0;
        inertia[s] = 0;
        force[s] = Vec2{};
        torque[s] = 0;
        linearDamping[s] = def.linearDamping;
        angularDamping[s] = def.angularDamping;
        gravityScale[s] = def.gravityScale;
        fixedRotation[s] = def.fixedRotation ? 1 : 0;
        firstShape[s] = kNullSlot;
        userData[s] = def.userData;
        return s;
    }

    void destroy(std::uint32_t s) { slots.release(s); }

    BodyId idOf(std::uint32_t s) const { return BodyId{s, slots.generation(s)}; }
    bool isValid(BodyId id) const { return slots.matches(id.index, id.generation); }
};

} // namespace kin
