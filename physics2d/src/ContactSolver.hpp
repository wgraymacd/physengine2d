#pragma once

#include <span>
#include <vector>

#include "BodyStore.hpp"
#include "Contact.hpp"

namespace kin {

struct SolverParams {
    Real dt{0};
    Real invDt{0};
    Real baumgarte{Real(0.2)};
    Real linearSlop{Real(0.005)};
    Real restitutionThreshold{1};
};

// Sequential-impulse contact solver (velocity level, accumulated impulses).
//
//   prepare()    once per step : build per-point constraint data
//   warmStart()  once per step : re-apply last step's impulses
//   solve()      N iterations  : friction, then normal, point by point
//
// Accumulated impulses live directly in Contact::manifold, so there is no
// separate "store" phase and they persist into the next step automatically.
//
// This is deliberately the classic, readable scheme. Upgrade path when you
// want better stacking/stability: substepping + soft constraints (Box2D v3),
// or a block solver for 2-point manifolds.
class ContactSolver {
  public:
    void prepare(std::span<Contact> contacts, const BodyStore& bodies,
                 const SolverParams& params);
    void warmStart(BodyStore& bodies);
    void solve(BodyStore& bodies);

  private:
    struct PointData {
        // r_A and r_B: contact-point vectors from r_C,A and r_C,B
        Vec2 rA, rB;
        Real normalMass{0}; // 1 / effective mass along the normal
        Real tangentMass{0};
        Real targetVelocity{
            0}; // desired minimum separating velocity along the normal
    };
    struct Constraint {
        Contact* contact{nullptr};
        std::uint32_t a{0}, b{0};
        Real invMassA{0}, invIA{0}, invMassB{0}, invIB{0};
        Vec2 normal, tangent;
        Real friction{0};
        int count{0};
        PointData points[2];
    };

    std::vector<Constraint> m_constraints;
};

} // namespace kin
