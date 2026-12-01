// Headless tests for physics2d. No SDL, no window: this is the payoff of
// keeping rendering out of the physics library.
#include <algorithm>
#include <cmath>
#include <cstdio>

#include <kinetic/core/Math.hpp>
#include <kinetic/physics2d/World.hpp>

#include "Narrowphase.hpp" // private header, visible to tests only

using namespace kin;

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            ++g_failures;                                                      \
            std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                  \
    do {                                                                       \
        ++g_checks;                                                            \
        const double va = (a), vb = (b);                                       \
        if (std::fabs(va - vb) > (tol)) {                                      \
            ++g_failures;                                                      \
            std::printf("  FAIL %s:%d  %s = %.5f, expected %.5f (+-%g)\n",     \
                        __FILE__, __LINE__, #a, va, vb, double(tol));          \
        }                                                                      \
    } while (0)

static constexpr Real kDt = Real(1) / Real(120);

static void run(World& w, Real seconds) {
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 0; i < n; ++i)
        w.step(kDt);
}

// Static ground whose TOP surface is at y = 0.
static BodyId makeGround(World& w, Real friction = Real(0.6),
                         Filter filter = {}) {
    BodyDef bd;
    bd.type = BodyType::Static;
    bd.position = {0, Real(-0.5)};
    const BodyId g = w.createBody(bd);
    ShapeDef sd;
    sd.friction = friction;
    sd.filter = filter;
    w.createBox(g, sd, 50, Real(0.5));
    return g;
}

static BodyId makeBall(World& w, Vec2 pos, Real r, const ShapeDef& sd = {}) {
    BodyDef bd;
    bd.position = pos;
    const BodyId b = w.createBody(bd);
    w.createCircle(b, sd,
                   Circle{
                       {0, 0},
                       r
    });
    return b;
}

static BodyId makeBox(World& w, Vec2 pos, Real hx, Real hy,
                      const ShapeDef& sd = {}) {
    BodyDef bd;
    bd.position = pos;
    const BodyId b = w.createBody(bd);
    w.createBox(b, sd, hx, hy);
    return b;
}

// ---------------------------------------------------------------------------
static void testMass() {
    std::puts("mass properties");
    // Disc r=1, density 1: m = pi, I = m r^2 / 2
    MassData c = computeMass(
        Circle{
            {0, 0},
            1
    },
        1);
    CHECK_NEAR(c.mass, kPi, 1e-5);
    CHECK_NEAR(c.inertia, kPi / 2, 1e-5);

    // Box 2 x 1 (hx=1, hy=0.5): m = 2, I = m (w^2 + h^2) / 12 = 2 * 5 / 12
    MassData b = computeMass(makeBox(1, Real(0.5)), 1);
    CHECK_NEAR(b.mass, 2, 1e-5);
    CHECK_NEAR(b.inertia, 2.0 * 5.0 / 12.0, 1e-5);
    CHECK_NEAR(b.center.x, 0, 1e-6);

    // Offset disc: parallel-axis theorem. I_origin = m (r^2/2 + d^2)
    MassData o = computeMass(
        Circle{
            {3, 0},
            1
    },
        1);
    CHECK_NEAR(o.inertia, kPi * (0.5 + 9.0), 1e-4);

    // Offset box must give the same mass and (about its own centroid) the same
    // inertia as the centered one.
    MassData ob = computeMass(makeBox(1, Real(0.5), {5, 2}), 1);
    CHECK_NEAR(ob.mass, 2, 1e-5);
    CHECK_NEAR(ob.center.x, 5, 1e-5);
    CHECK_NEAR(ob.inertia - ob.mass * (25.0 + 4.0), 2.0 * 5.0 / 12.0, 1e-3);

    // Body-level: two discs of equal mass 2 m apart -> center of mass midway,
    // I_com = 2 * (m (r^2/2) + m d^2)
    World w;
    BodyDef bd;
    const BodyId body = w.createBody(bd);
    w.createCircle(body,
                   {
    },
                   Circle{{-1, 0}, Real(0.5)});
    w.createCircle(body,
                   {
    },
                   Circle{{1, 0}, Real(0.5)});
    const Real m1 = kPi * Real(0.25);
    CHECK_NEAR(w.mass(body), 2 * m1, 1e-5);
    CHECK_NEAR(w.worldCenter(body).x, 0, 1e-5);
    CHECK_NEAR(w.inertia(body), 2 * m1 * (0.125 + 1.0), 1e-4);
}

static void testPolygonHull() {
    std::puts("polygon hull");
    const Vec2 pts[] = {
        {0, 0},
        {2, 0},
        {2, 2},
        {0, 2},
        {1, 1},
        {1, 0}
    }; // interior + collinear points
    auto p = makePolygon(pts);
    CHECK(p.has_value());
    if (p) {
        CHECK(p->count == 4);
        CHECK_NEAR(p->centroid.x, 1, 1e-5);
        CHECK_NEAR(p->centroid.y, 1, 1e-5);
        for (int i = 0; i < p->count; ++i)
            CHECK_NEAR(length(p->normals[i]), 1, 1e-5);
        // CCW winding => positive area
        CHECK(computeMass(*p, 1).mass > 0);
    }
    const Vec2 line[] = {
        {0, 0},
        {1, 1},
        {2, 2}
    };
    CHECK(!makePolygon(line).has_value());
}

static void testFilter() {
    std::puts("filtering");
    Filter a{0x1, 0x2, 0}, b{0x2, 0x1, 0}, c{0x4, 0xFFFFFFFF, 0};
    CHECK(shouldCollide(a, b));
    CHECK(!shouldCollide(a, c)); // a's mask excludes category 0x4
    Filter g1{0x1, 0xFFFFFFFF, -3}, g2{0x1, 0xFFFFFFFF, -3};
    CHECK(!shouldCollide(g1, g2)); // same negative group: never
    Filter p1{0x1, 0x0, 5}, p2{0x1, 0x0, 5};
    CHECK(shouldCollide(
        p1, p2)); // same positive group: always, even with empty masks
}

static void testHandles() {
    std::puts("handles");
    World w;
    const BodyId a = w.createBody({});
    CHECK(w.isValid(a));
    w.destroyBody(a);
    CHECK(!w.isValid(a));
    const BodyId b = w.createBody({}); // reuses the slot
    CHECK(a.index == b.index);
    CHECK(!(a == b));
    CHECK(w.isValid(b) && !w.isValid(a)); // the stale handle stays dead
    CHECK(BodyId{}.isNull());
}

static void testManifolds() {
    std::puts("manifolds");
    Manifold m;

    // circle-circle: r=1 each, centers 1.5 apart -> overlap 0.5, normal A->B =
    // +x
    collide(
        Circle{
            {0, 0},
            1
    },
        Transform2{{0, 0}, Rot2()}, Circle{{0, 0}, 1},
        Transform2{{Real(1.5), 0}, Rot2()}, 0, m);
    CHECK(m.count == 1);
    CHECK_NEAR(m.normal.x, 1, 1e-5);
    CHECK_NEAR(m.points[0].separation, -0.5, 1e-5);
    CHECK_NEAR(m.points[0].point.x, 0.75, 1e-5);

    // separated circles
    collide(
        Circle{
            {0, 0},
            1
    },
        Transform2{{0, 0}, Rot2()}, Circle{{0, 0}, 1},
        Transform2{{3, 0}, Rot2()}, 0, m);
    CHECK(m.count == 0);

    // box (hx=1) vs circle r=0.5 whose center is 1.4 to the right: overlap 0.1
    // (face region)
    const Geometry box = makeBox(1, 1);
    const Geometry circ = Circle{
        {0, 0},
        Real(0.5)
    };
    collide(box,
            Transform2{
                {0, 0},
                Rot2()
    },
            circ, Transform2{{Real(1.4), 0}, Rot2()}, 0, m);
    CHECK(m.count == 1);
    CHECK_NEAR(m.normal.x, 1, 1e-5);
    CHECK_NEAR(m.points[0].separation, -0.1, 1e-5);

    // same, argument order swapped: normal must flip (still A -> B)
    collide(circ,
            Transform2{
                {Real(1.4), 0},
                Rot2()
    },
            box, Transform2{{0, 0}, Rot2()}, 0, m);
    CHECK(m.count == 1);
    CHECK_NEAR(m.normal.x, -1, 1e-5);

    // circle near a box corner (vertex region): normal should be along the
    // diagonal
    collide(box,
            Transform2{
                {0, 0},
                Rot2()
    },
            circ, Transform2{{Real(1.3), Real(1.3)}, Rot2()}, 0, m);
    CHECK(m.count == 1);
    CHECK_NEAR(m.normal.x, std::sqrt(0.5), 1e-4);
    CHECK_NEAR(m.normal.y, std::sqrt(0.5), 1e-4);

    // box-box face contact: overlap 0.1 along x -> 2 points, normal +x,
    // separation -0.1
    collide(makeBox(1, 1),
            Transform2{
                {0, 0},
                Rot2()
    },
            makeBox(1, 1), Transform2{{Real(1.9), 0}, Rot2()}, 0, m);
    CHECK(m.count == 2);
    CHECK_NEAR(m.normal.x, 1, 1e-5);
    CHECK_NEAR(m.points[0].separation, -0.1, 1e-5);
    CHECK_NEAR(m.points[1].separation, -0.1, 1e-5);
    CHECK(m.points[0].id != m.points[1].id);

    // box-box, B above A and shifted: normal +y, and the manifold survives a
    // rotated frame
    const Rot2 q(Real(0.7));
    collide(makeBox(1, 1),
            Transform2{
                {3, 4},
                q
    },
            makeBox(1, 1),
            Transform2{Vec2{3, 4} + rotate(q, Vec2{0, Real(1.95)}), q}, 0, m);
    CHECK(m.count == 2);
    const Vec2 expectN = rotate(q, Vec2{0, 1});
    CHECK_NEAR(m.normal.x, expectN.x, 1e-4);
    CHECK_NEAR(m.normal.y, expectN.y, 1e-4);
    CHECK_NEAR(m.points[0].separation, -0.05, 1e-4);

    // separated boxes
    collide(makeBox(1, 1),
            Transform2{
                {0, 0},
                Rot2()
    },
            makeBox(1, 1), Transform2{{Real(2.5), 0}, Rot2()}, 0, m);
    CHECK(m.count == 0);
}

static void testRestingBall() {
    std::puts("ball comes to rest on ground");
    World w;
    makeGround(w);
    const BodyId ball = makeBall(w, {0, 3}, Real(0.5));
    run(w, 3);
    CHECK_NEAR(w.bodyTransform(ball).p.y, 0.5, 0.02);
    CHECK_NEAR(w.linearVelocity(ball).y, 0, 0.05);
}

static void testRestitution() {
    std::puts("restitution (e = 0.5: rebound height = e^2 * drop height)");
    World w;
    makeGround(w);
    ShapeDef bs;
    bs.restitution = Real(0.5);
    const BodyId ball = makeBall(w, {0, Real(2.5)}, Real(0.5),
                                 bs); // bottom starts 2.0 m above ground

    Real prevVy = 0, peak = 0;
    bool bounced = false;
    for (int i = 0; i < 600; ++i) {
        w.step(kDt);
        const Real vy = w.linearVelocity(ball).y;
        if (!bounced && prevVy < -1 && vy > 0)
            bounced = true;
        if (bounced)
            peak = std::max(peak, w.bodyTransform(ball).p.y - Real(0.5));
        prevVy = vy;
        if (bounced && vy < 0)
            break; // reached the apex
    }
    CHECK(bounced);
    std::printf("  rebound height = %.3f (ideal 0.500)\n", double(peak));
    CHECK_NEAR(peak, 0.5, 0.06);
}

static void testStack() {
    std::puts("three-box stack stays standing");
    World w;
    makeGround(w);
    BodyId boxes[3];
    for (int i = 0; i < 3; ++i)
        boxes[i] = makeBox(w, {0, Real(0.5) + Real(i)}, Real(0.5), Real(0.5));
    run(w, 5);
    const Transform2 top = w.bodyTransform(boxes[2]);
    std::printf("  top box at (%.3f, %.3f) angle %.4f\n", double(top.p.x),
                double(top.p.y), double(top.q.angle()));
    CHECK_NEAR(top.p.y, 2.5, 0.08);
    CHECK_NEAR(top.p.x, 0, 0.05);
    CHECK_NEAR(top.q.angle(), 0, 0.02);
}

static void testFriction() {
    std::puts("sliding friction: v(t) = v0 - mu g t");
    World w;
    makeGround(w, Real(0.5));
    ShapeDef sd;
    sd.friction = Real(0.5);
    const BodyId box = makeBox(w, {0, Real(0.5)}, Real(0.5), Real(0.5), sd);
    run(w, 1); // settle
    w.setLinearVelocity(box, {3, 0});
    run(w, Real(0.3));
    const double expected = 3.0 - 0.5 * 9.81 * 0.3;
    std::printf("  v = %.3f (ideal %.3f)\n", double(w.linearVelocity(box).x),
                expected);
    CHECK_NEAR(w.linearVelocity(box).x, expected, 0.15);
    run(w, 1); // must come to a stop and stay stopped
    CHECK_NEAR(w.linearVelocity(box).x, 0, 0.02);
}

static void testFilteringInWorld() {
    std::puts("filtering in a running world");
    { // ball whose mask excludes the ground's category falls straight through
        World w;
        makeGround(w, Real(0.6), Filter{0x2, 0xFFFFFFFF, 0});
        ShapeDef sd;
        sd.filter = Filter{0x1, 0x1, 0}; // only collides with category 0x1
        const BodyId ball = makeBall(w, {0, 2}, Real(0.5), sd);
        run(w, 2);
        CHECK(w.bodyTransform(ball).p.y < -5);
    }
    { // negative group: overlapping bodies don't push each other apart
        WorldDef wd;
        wd.gravity = {0, 0};
        World w(wd);
        ShapeDef sd;
        sd.filter = Filter{0x1, 0xFFFFFFFF, -1};
        const BodyId a = makeBall(w, {0, 0}, 1, sd);
        const BodyId b = makeBall(w, {Real(0.2), 0}, 1, sd);
        run(w, 1);
        CHECK_NEAR(w.bodyTransform(a).p.x, 0, 1e-4);
        CHECK_NEAR(w.bodyTransform(b).p.x, 0.2, 1e-4);
        CHECK(w.contactCount() == 0);
    }
    { // same overlap without the group: they separate
        WorldDef wd;
        wd.gravity = {0, 0};
        World w(wd);
        const BodyId a = makeBall(w, {0, 0}, 1);
        const BodyId b = makeBall(w, {Real(0.2), 0}, 1);
        run(w, 1);
        CHECK(w.bodyTransform(b).p.x - w.bodyTransform(a).p.x > 1.9);
    }
}

static void testEventsAndSensors() {
    std::puts("contact events and sensors");
    World w;
    makeGround(w);

    // Sensor region: a static, non-colliding box floating at y = 2.
    BodyDef sbd;
    sbd.type = BodyType::Static;
    sbd.position = {0, 2};
    const BodyId zone = w.createBody(sbd);
    ShapeDef zs;
    zs.isSensor = true;
    const ShapeId zoneShape = w.createBox(zone, zs, 2, Real(0.5));

    const BodyId ball = makeBall(w, {0, 4}, Real(0.25));
    int contactBegins = 0, sensorBegins = 0, sensorEnds = 0;
    bool sensorIdOk = false;
    for (int i = 0; i < 480; ++i) {
        w.step(kDt);
        contactBegins += static_cast<int>(w.events().contactBegin.size());
        sensorBegins += static_cast<int>(w.events().sensorBegin.size());
        sensorEnds += static_cast<int>(w.events().sensorEnd.size());
        for (const ContactEvent& e : w.events().sensorBegin)
            if (e.a == zoneShape || e.b == zoneShape)
                sensorIdOk = true;
    }
    CHECK(contactBegins >= 1); // landed on the ground
    CHECK(sensorBegins == 1 &&
          sensorEnds == 1); // passed through the zone exactly once
    CHECK(sensorIdOk);
    CHECK_NEAR(w.bodyTransform(ball).p.y, 0.25,
               0.03); // the sensor never blocked it
}

static void testImpulseAndSpin() {
    std::puts("impulses");
    WorldDef wd;
    wd.gravity = {0, 0};
    World w(wd);
    const BodyId b = makeBox(w, {0, 0}, 1, Real(0.5)); // mass 2
    w.applyLinearImpulse(b, {4, 0},
                         w.worldCenter(b)); // through the center: no spin
    CHECK_NEAR(w.linearVelocity(b).x, 2, 1e-5);
    CHECK_NEAR(w.angularVelocity(b), 0, 1e-6);
    w.applyLinearImpulse(b, {0, 1},
                         {1, 0}); // off-center: r x J = 1*1 = 1; I = 2*5/12
    CHECK_NEAR(w.angularVelocity(b), 1.0 / (2.0 * 5.0 / 12.0), 1e-4);

    // A free spinning body conserves angular momentum and kinetic energy in
    // zero g.
    const Real e0 = Real(0.5) * w.mass(b) * lengthSq(w.linearVelocity(b)) +
                    Real(0.5) * w.inertia(b) * square(w.angularVelocity(b));
    run(w, 2);
    const Real e1 = Real(0.5) * w.mass(b) * lengthSq(w.linearVelocity(b)) +
                    Real(0.5) * w.inertia(b) * square(w.angularVelocity(b));
    CHECK_NEAR(e1, e0, 1e-4);
}

int main() {
    testMass();
    testPolygonHull();
    testFilter();
    testHandles();
    testManifolds();
    testImpulseAndSpin();
    testRestingBall();
    testRestitution();
    testStack();
    testFriction();
    testFilteringInWorld();
    testEventsAndSensors();

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
