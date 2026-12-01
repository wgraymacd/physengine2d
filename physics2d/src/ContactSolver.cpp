#include "ContactSolver.hpp"

#include <algorithm>

namespace kin {

void ContactSolver::prepare(std::span<Contact> contacts,
                            const BodyStore& bodies, const SolverParams& sp) {
    m_constraints.clear();

    for (Contact& contact : contacts) {
        if (contact.sensor || contact.manifold.count == 0)
            continue;

        Constraint k;
        k.contact = &contact;
        k.a = contact.bodyA;
        k.b = contact.bodyB;
        k.invMassA = bodies.invMass[k.a];
        k.invIA = bodies.invInertia[k.a];
        k.invMassB = bodies.invMass[k.b];
        k.invIB = bodies.invInertia[k.b];
        k.normal = contact.manifold.normal;
        k.tangent = Vec2{k.normal.y, -k.normal.x}; // normal rotated -90 degrees
        k.friction = contact.friction;
        k.count = contact.manifold.count;

        const Vec2 cA = bodies.position[k.a], cB = bodies.position[k.b];
        const Vec2 vA = bodies.linearVelocity[k.a],
                   vB = bodies.linearVelocity[k.b];
        const Real wA = bodies.angularVelocity[k.a],
                   wB = bodies.angularVelocity[k.b];

        for (int i = 0; i < k.count; ++i) {
            const ManifoldPoint& mp = contact.manifold.points[i];
            PointData& p = k.points[i];
            p.rA = mp.point - cA;
            p.rB = mp.point - cB;

            // Effective mass along a direction d: 1 / (mA + mB + iA (rA x d)^2
            // + iB (rB x d)^2)
            // TODO: review
            const Real rnA = cross(p.rA, k.normal), rnB = cross(p.rB, k.normal);
            const Real kN = k.invMassA + k.invMassB + k.invIA * rnA * rnA +
                            k.invIB * rnB * rnB;
            p.normalMass = kN > 0 ? Real(1) / kN : Real(0);

            const Real rtA = cross(p.rA, k.tangent),
                       rtB = cross(p.rB, k.tangent);
            const Real kT = k.invMassA + k.invMassB + k.invIA * rtA * rtA +
                            k.invIB * rtB * rtB;
            p.tangentMass = kT > 0 ? Real(1) / kT : Real(0);

            // Target separating velocity along the normal = max(restitution,
            // position correction).
            // TODO: review
            const Vec2 dv = (vB + cross(wB, p.rB)) - (vA + cross(wA, p.rA));
            const Real vn = dot(dv, k.normal);

            Real restitutionBias = 0; // bounce: rebound at e * (approach speed)
            if (mp.separation <= 0 && vn < -sp.restitutionThreshold)
                restitutionBias = -contact.restitution * vn;

            Real positionBias; // push apart in proportion to penetration beyond
                               // the slop
            if (mp.separation >
                0) // speculative: allow closing the gap, but not more
                positionBias = -mp.separation * sp.invDt;
            else
                positionBias =
                    sp.baumgarte * sp.invDt *
                    std::max(Real(0), -mp.separation - sp.linearSlop);

            p.targetVelocity = std::max(restitutionBias, positionBias);
        }
        m_constraints.push_back(k);
    }
}

void ContactSolver::warmStart(BodyStore& bodies) {
    for (Constraint& k : m_constraints) {
        Vec2 vA = bodies.linearVelocity[k.a], vB = bodies.linearVelocity[k.b];
        Real wA = bodies.angularVelocity[k.a], wB = bodies.angularVelocity[k.b];

        for (int i = 0; i < k.count; ++i) {
            const ManifoldPoint& mp = k.contact->manifold.points[i];
            const PointData& p = k.points[i];
            const Vec2 P =
                k.normal * mp.normalImpulse + k.tangent * mp.tangentImpulse;
            vA -= P * k.invMassA;
            wA -= k.invIA * cross(p.rA, P);
            vB += P * k.invMassB;
            wB += k.invIB * cross(p.rB, P);
        }
        bodies.linearVelocity[k.a] = vA;
        bodies.angularVelocity[k.a] = wA;
        bodies.linearVelocity[k.b] = vB;
        bodies.angularVelocity[k.b] = wB;
    }
}

// TODO: review
void ContactSolver::solve(BodyStore& bodies) {
    for (Constraint& k : m_constraints) {
        Vec2 vA = bodies.linearVelocity[k.a], vB = bodies.linearVelocity[k.b];
        Real wA = bodies.angularVelocity[k.a], wB = bodies.angularVelocity[k.b];

        // Friction first, so the (more important) non-penetration constraint
        // gets the last word. Coulomb: |friction impulse| <= mu * (accumulated
        // normal impulse).
        for (int i = 0; i < k.count; ++i) {
            ManifoldPoint& mp = k.contact->manifold.points[i];
            const PointData& p = k.points[i];

            const Vec2 dv = (vB + cross(wB, p.rB)) - (vA + cross(wA, p.rA));
            const Real vt = dot(dv, k.tangent);
            Real lambda = -p.tangentMass * vt;

            const Real maxFriction = k.friction * mp.normalImpulse;
            const Real newImpulse = std::clamp(mp.tangentImpulse + lambda,
                                               -maxFriction, maxFriction);
            lambda = newImpulse - mp.tangentImpulse;
            mp.tangentImpulse = newImpulse;

            const Vec2 P = k.tangent * lambda;
            vA -= P * k.invMassA;
            wA -= k.invIA * cross(p.rA, P);
            vB += P * k.invMassB;
            wB += k.invIB * cross(p.rB, P);
        }

        // Normal: drive the separating velocity up to its target; the total
        // impulse may only push (never pull), hence the clamp at zero.
        for (int i = 0; i < k.count; ++i) {
            ManifoldPoint& mp = k.contact->manifold.points[i];
            const PointData& p = k.points[i];

            const Vec2 dv = (vB + cross(wB, p.rB)) - (vA + cross(wA, p.rA));
            const Real vn = dot(dv, k.normal);
            Real lambda = p.normalMass * (p.targetVelocity - vn);

            const Real newImpulse =
                std::max(mp.normalImpulse + lambda, Real(0));
            lambda = newImpulse - mp.normalImpulse;
            mp.normalImpulse = newImpulse;

            const Vec2 P = k.normal * lambda;
            vA -= P * k.invMassA;
            wA -= k.invIA * cross(p.rA, P);
            vB += P * k.invMassB;
            wB += k.invIB * cross(p.rB, P);
        }

        bodies.linearVelocity[k.a] = vA;
        bodies.angularVelocity[k.a] = wA;
        bodies.linearVelocity[k.b] = vB;
        bodies.angularVelocity[k.b] = wB;
    }
}

} // namespace kin
