#include <kinetic/physics2d/World.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include <kinetic/core/Assert.hpp>
#include <kinetic/core/Math.hpp>

#include "BodyStore.hpp"
#include "Broadphase.hpp"
#include "ContactManager.hpp"
#include "ContactSolver.hpp"
#include "Narrowphase.hpp"
#include "ShapeStore.hpp"

namespace kin {

// ===========================================================================
// World::Impl : all state and the step pipeline.
// Reading order: step() -> the stages it calls -> body/shape management.
// ===========================================================================
struct World::Impl {
    explicit Impl(const WorldDef& d) : def(d) {}

    WorldDef def;
    BodyStore bodies;
    ShapeStore shapes;
    BruteForceBroadphase broadphase;
    ContactManager contacts;
    ContactSolver solver;
    WorldEvents events;

    std::vector<Proxy> proxies;   // scratch, rebuilt each step
    std::vector<ShapePair> pairs; // scratch, rebuilt each step

    // -----------------------------------------------------------------------
    // The step pipeline
    // -----------------------------------------------------------------------
    void step(Real dt) {
        KIN_ASSERT(dt > 0);
        events.clear();
        bodies.prevXf = bodies.xf; // snapshot for render interpolation

        integrateVelocities(dt); // 1. forces, gravity, damping
        updateProxies();         // 2. world-space AABBs
        broadphase.findPairs(    // 3. candidate pairs (filtered)
            proxies, [this](ShapeId a, ShapeId b) { return canPair(a, b); }, pairs);
        contacts.update( // 4. narrowphase + persistent contacts + events
            pairs,
            [this](Contact& c, const ShapePair& p, bool isNew) { refreshContact(c, p, isNew); },
            events);
        solveContacts(dt);      // 5. impulses
        integratePositions(dt); // 6. move bodies
    }

    // Stage 1 -- semi-implicit Euler: update velocity first, position later
    // with the new velocity.
    // TODO: review
    void integrateVelocities(Real dt) {
        for (std::uint32_t i = 0; i < bodies.slots.capacity(); ++i) {
            if (!bodies.slots.isAlive(i))
                continue;
            if (bodies.type[i] == BodyType::Dynamic) {
                const Vec2 accel
                    = def.gravity * bodies.gravityScale[i] + bodies.force[i] * bodies.invMass[i];
                bodies.linearVelocity[i] += accel * dt;
                bodies.angularVelocity[i] += bodies.torque[i] * bodies.invInertia[i] * dt;

                // Implicit damping: v *= 1 / (1 + c*dt). Stable for any c*dt,
                // unlike v *= (1 - c*dt).
                bodies.linearVelocity[i] = bodies.linearVelocity[i]
                                           * (Real(1) / (Real(1) + dt * bodies.linearDamping[i]));
                bodies.angularVelocity[i] *= Real(1) / (Real(1) + dt * bodies.angularDamping[i]);
            }
            bodies.force[i] = Vec2{};
            bodies.torque[i] = 0;
        }
    }

    // Stage 2
    void updateProxies() {
        proxies.clear();
        for (std::uint32_t s = 0; s < shapes.slots.capacity();
             ++s) { // ascending slot order = broadphase contract
            if (!shapes.slots.isAlive(s))
                continue;
            const AABB box = inflated(computeAABB(shapes.geometry[s], bodies.xf[shapes.body[s]]),
                                      def.contactMargin);
            shapes.aabb[s] = box;
            proxies.push_back({box, shapes.idOf(s)});
        }
    }

    // Stage 3 filter: runs inside the broadphase so rejected pairs cost nothing
    // later.
    bool canPair(ShapeId a, ShapeId b) const {
        const std::uint32_t ba = shapes.body[a.index], bb = shapes.body[b.index];
        if (ba == bb)
            return false; // shapes of one body never collide

        const ShapeDef& da = shapes.def[a.index];
        const ShapeDef& db = shapes.def[b.index];
        if (da.isSensor && db.isSensor)
            return false;

        const BodyType ta = bodies.type[ba], tb = bodies.type[bb];
        if (da.isSensor || db.isSensor) {
            if (ta == BodyType::Static && tb == BodyType::Static)
                return false;
        } else if (ta != BodyType::Dynamic && tb != BodyType::Dynamic) {
            return false; // nothing to resolve
        }
        return shouldCollide(da.filter, db.filter);
    }

    // Stage 4: called once per candidate pair.
    void refreshContact(Contact& c, const ShapePair& p, bool isNew) {
        const ShapeDef& da = shapes.def[p.a.index];
        const ShapeDef& db = shapes.def[p.b.index];
        if (isNew) {
            c.shapeA = p.a;
            c.shapeB = p.b;
            c.bodyA = shapes.body[p.a.index];
            c.bodyB = shapes.body[p.b.index];
            c.sensor = da.isSensor || db.isSensor;
        }
        // Material mixing: geometric mean for friction, the livelier one wins
        // for restitution.
        c.friction = std::sqrt(da.friction * db.friction);
        c.restitution = std::max(da.restitution, db.restitution);

        Manifold fresh;
        collide(shapes.geometry[p.a.index], bodies.xf[c.bodyA], shapes.geometry[p.b.index],
                bodies.xf[c.bodyB], def.contactMargin, fresh);
        transferImpulses(c.manifold,
                         fresh); // warm starting: same feature => keep impulse
        c.manifold = fresh;
        c.touching = fresh.count > 0;
    }

    // Stage 5
    void solveContacts(Real dt) {
        const SolverParams sp{dt, Real(1) / dt, def.baumgarte, def.linearSlop,
                              def.restitutionThreshold};
        solver.prepare(contacts.contacts(), bodies, sp);
        solver.warmStart(bodies);
        for (int i = 0; i < def.velocityIterations; ++i)
            solver.solve(bodies);
    }

    // Stage 6. Kinematic bodies move by their velocity too; static bodies never
    // do.
    // TODO: review
    void integratePositions(Real dt) {
        for (std::uint32_t i = 0; i < bodies.slots.capacity(); ++i) {
            if (!bodies.slots.isAlive(i) || bodies.type[i] == BodyType::Static)
                continue;
            bodies.position[i] += bodies.linearVelocity[i] * dt;
            bodies.angle[i] += bodies.angularVelocity[i] * dt;
            syncTransform(i);
        }
    }

    // r_O = r_C - R(theta) * c: derive the body-origin transform.
    void syncTransform(std::uint32_t i) {
        const Rot2 q(bodies.angle[i]);
        bodies.xf[i].q = q;
        bodies.xf[i].p = bodies.position[i] - rotate(q, bodies.localCenter[i]);
    }

    // -----------------------------------------------------------------------
    // Bodies and shapes
    // -----------------------------------------------------------------------
    BodyId createBody(const BodyDef& d) { return bodies.idOf(bodies.create(d)); }

    void destroyBody(BodyId id) {
        KIN_ASSERT(bodies.isValid(id));
        std::uint32_t s = bodies.firstShape[id.index];
        while (s != kNullSlot) {
            const std::uint32_t next = shapes.nextOnBody[s];
            shapes.destroy(s);
            s = next;
        }
        bodies.destroy(id.index); // its contacts vanish at the next step's pair merge
    }

    ShapeId createShape(BodyId body, const ShapeDef& d, const Geometry& g) {
        KIN_ASSERT(bodies.isValid(body));
        const std::uint32_t s = shapes.create(body.index, d, g);
        shapes.nextOnBody[s] = bodies.firstShape[body.index]; // push front
        bodies.firstShape[body.index] = s;
        updateMass(body.index);
        return shapes.idOf(s);
    }

    void destroyShape(ShapeId id) {
        KIN_ASSERT(shapes.isValid(id));
        const std::uint32_t b = shapes.body[id.index];
        std::uint32_t* link = &bodies.firstShape[b]; // unlink from the body's list
        while (*link != id.index)
            link = &shapes.nextOnBody[*link];
        *link = shapes.nextOnBody[id.index];
        shapes.destroy(id.index);
        updateMass(b);
    }

    // Derives mass, center of mass and rotational inertia from the attached
    // shapes.
    // TODO: review
    void updateMass(std::uint32_t b) {
        bodies.mass[b] = 0;
        bodies.invMass[b] = 0;
        bodies.inertia[b] = 0;
        bodies.invInertia[b] = 0;
        bodies.localCenter[b] = Vec2{};

        if (bodies.type[b] != BodyType::Dynamic) { // static/kinematic: center of mass == origin
            bodies.position[b] = bodies.xf[b].p;
            return;
        }

        Real mass = 0, inertiaAboutOrigin = 0;
        Vec2 weightedCenter{};
        for (std::uint32_t s = bodies.firstShape[b]; s != kNullSlot; s = shapes.nextOnBody[s]) {
            const ShapeDef& sd = shapes.def[s];
            if (sd.density <= 0)
                continue;
            const MassData md = computeMass(shapes.geometry[s], sd.density);
            mass += md.mass;
            weightedCenter += md.center * md.mass;
            inertiaAboutOrigin += md.inertia;
        }

        Vec2 center{};
        if (mass > 0) {
            bodies.invMass[b] = Real(1) / mass;
            center = weightedCenter * bodies.invMass[b];
        } else { // a dynamic body with no density behaves as 1 kg
            mass = 1;
            bodies.invMass[b] = 1;
        }
        bodies.mass[b] = mass;

        if (inertiaAboutOrigin > 0 && !bodies.fixedRotation[b]) {
            // Parallel-axis theorem back from the origin to the center of mass.
            const Real I = inertiaAboutOrigin - mass * dot(center, center);
            KIN_ASSERT(I > 0);
            bodies.inertia[b] = I;
            bodies.invInertia[b] = Real(1) / I;
        }

        // Move the center of mass; keep the origin fixed and preserve the
        // velocity of every physical point on the body.
        const Vec2 oldCenter = bodies.position[b];
        bodies.localCenter[b] = center;
        bodies.position[b] = transform(bodies.xf[b], center);
        bodies.linearVelocity[b]
            += cross(bodies.angularVelocity[b], bodies.position[b] - oldCenter);
    }

    // -----------------------------------------------------------------------
    // Debug drawing
    // -----------------------------------------------------------------------
    void debugDraw(DebugDraw& draw, Real alpha, const DebugDrawOptions& opt) const {
        for (std::uint32_t s = 0; s < shapes.slots.capacity(); ++s) {
            if (!shapes.slots.isAlive(s))
                continue;
            const std::uint32_t b = shapes.body[s];
            const Transform2 xf = interpolate(bodies.prevXf[b], bodies.xf[b], alpha);

            Color color = colors::green;
            if (bodies.type[b] == BodyType::Static)
                color = colors::gray;
            if (bodies.type[b] == BodyType::Kinematic)
                color = colors::blue;
            if (shapes.def[s].isSensor)
                color = colors::yellow;

            if (opt.shapes) {
                if (const Circle* c = std::get_if<Circle>(&shapes.geometry[s])) {
                    const Vec2 center = transform(xf, c->center);
                    draw.circle(center, c->radius, color);
                    draw.line(center, center + rotate(xf.q, Vec2{c->radius, 0}),
                              color); // shows rotation
                } else {
                    const Polygon& p = std::get<Polygon>(shapes.geometry[s]);
                    Vec2 v[kMaxPolygonVertices];
                    for (int i = 0; i < p.count; ++i)
                        v[i] = transform(xf, p.vertices[i]);
                    draw.polygon(v, p.count, color);
                }
            }
            if (opt.aabbs)
                draw.aabb(shapes.aabb[s].lower, shapes.aabb[s].upper, colors::gray);
        }

        if (opt.centersOfMass) {
            for (std::uint32_t b = 0; b < bodies.slots.capacity(); ++b)
                if (bodies.slots.isAlive(b) && bodies.type[b] == BodyType::Dynamic)
                    draw.point(bodies.position[b], colors::white);
        }
        if (opt.contacts) {
            for (const Contact& c : contacts.contacts()) {
                for (int i = 0; i < c.manifold.count; ++i) {
                    draw.point(c.manifold.points[i].point, colors::red);
                    draw.line(c.manifold.points[i].point,
                              c.manifold.points[i].point + c.manifold.normal * Real(0.3),
                              colors::yellow);
                }
            }
        }
    }
};

// ===========================================================================
// Public API: thin forwarding layer over Impl.
// ===========================================================================
World::World() : m_impl(std::make_unique<Impl>(WorldDef{})) {}
World::World(const WorldDef& def) : m_impl(std::make_unique<Impl>(def)) {}
World::~World() = default;
World::World(World&&) noexcept = default;
World& World::operator=(World&&) noexcept = default;

BodyId World::createBody(const BodyDef& def) { return m_impl->createBody(def); }
void World::destroyBody(BodyId body) { m_impl->destroyBody(body); }
ShapeId World::createCircle(BodyId body, const ShapeDef& def, const Circle& c) {
    return m_impl->createShape(body, def, c);
}
ShapeId World::createPolygon(BodyId body, const ShapeDef& def, const Polygon& p) {
    return m_impl->createShape(body, def, p);
}
ShapeId World::createBox(BodyId body, const ShapeDef& def, Real hw, Real hh) {
    return m_impl->createShape(body, def, makeBox(hw, hh));
}
void World::destroyShape(ShapeId shape) { m_impl->destroyShape(shape); }
bool World::isValid(BodyId body) const { return m_impl->bodies.isValid(body); }
bool World::isValid(ShapeId shape) const { return m_impl->shapes.isValid(shape); }

void World::step(Real dt) { m_impl->step(dt); }
const WorldEvents& World::events() const { return m_impl->events; }

#define KIN_BODY(id) (KIN_ASSERT(m_impl->bodies.isValid(id)), (id).index)

BodyType World::bodyType(BodyId b) const { return m_impl->bodies.type[KIN_BODY(b)]; }
Transform2 World::bodyTransform(BodyId b) const { return m_impl->bodies.xf[KIN_BODY(b)]; }
Vec2 World::worldCenter(BodyId b) const { return m_impl->bodies.position[KIN_BODY(b)]; }
Vec2 World::linearVelocity(BodyId b) const { return m_impl->bodies.linearVelocity[KIN_BODY(b)]; }
Real World::angularVelocity(BodyId b) const { return m_impl->bodies.angularVelocity[KIN_BODY(b)]; }
Real World::mass(BodyId b) const { return m_impl->bodies.mass[KIN_BODY(b)]; }
Real World::inertia(BodyId b) const { return m_impl->bodies.inertia[KIN_BODY(b)]; }

void World::setLinearVelocity(BodyId b, Vec2 v) {
    const auto i = KIN_BODY(b);
    if (m_impl->bodies.type[i] != BodyType::Static)
        m_impl->bodies.linearVelocity[i] = v;
}
void World::setAngularVelocity(BodyId b, Real w) {
    const auto i = KIN_BODY(b);
    if (m_impl->bodies.type[i] != BodyType::Static)
        m_impl->bodies.angularVelocity[i] = w;
}
void World::setTransform(BodyId b, Vec2 position, Real angle) {
    const auto i = KIN_BODY(b);
    BodyStore& bs = m_impl->bodies;
    bs.xf[i] = Transform2{position, Rot2(angle)};
    bs.prevXf[i] = bs.xf[i];
    bs.angle[i] = angle;
    bs.position[i] = transform(bs.xf[i], bs.localCenter[i]);
}

// TODO: review
void World::applyForce(BodyId b, Vec2 force, Vec2 worldPoint) {
    const auto i = KIN_BODY(b);
    BodyStore& bs = m_impl->bodies;
    if (bs.type[i] != BodyType::Dynamic)
        return;
    bs.force[i] += force;
    bs.torque[i] += cross(worldPoint - bs.position[i],
                          force); // torque = r x F about the center of mass
}
void World::applyTorque(BodyId b, Real torque) {
    const auto i = KIN_BODY(b);
    if (m_impl->bodies.type[i] == BodyType::Dynamic)
        m_impl->bodies.torque[i] += torque;
}
// TODO: review
void World::applyLinearImpulse(BodyId b, Vec2 impulse, Vec2 worldPoint) {
    const auto i = KIN_BODY(b);
    BodyStore& bs = m_impl->bodies;
    if (bs.type[i] != BodyType::Dynamic)
        return;
    bs.linearVelocity[i] += impulse * bs.invMass[i];
    bs.angularVelocity[i] += bs.invInertia[i] * cross(worldPoint - bs.position[i], impulse);
}

std::size_t World::bodyCount() const { return m_impl->bodies.slots.aliveCount(); }
std::size_t World::shapeCount() const { return m_impl->shapes.slots.aliveCount(); }
std::size_t World::contactCount() const { return m_impl->contacts.size(); }

void World::debugDraw(DebugDraw& draw, Real alpha, const DebugDrawOptions& options) const {
    m_impl->debugDraw(draw, alpha, options);
}

} // namespace kin
