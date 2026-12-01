#include <kinetic/physics2d/Geometry.hpp>

#include <algorithm>
#include <vector>

#include <kinetic/core/Assert.hpp>
#include <kinetic/core/Math.hpp>

namespace kin {

namespace {

// Recomputes outward normals from CCW-ordered vertices.
void computeNormals(Polygon& p) {
    for (int i = 0; i < p.count; ++i) {
        const Vec2 edge = p.vertices[(i + 1) % p.count] - p.vertices[i];
        p.normals[i] = normalized(
            cross(edge, Real(1))); // (e.y, -e.x): outward for CCW winding
    }
}

// Area, centroid, and inertia of a convex polygon by summing triangles
// (s, v_i, v_i+1) fanned from a reference point s. Taking s = vertices[0]
// keeps the numbers small for polygons far from the origin.
MassData computePolygonMass(const Polygon& p, Real density) {
    KIN_ASSERT(p.count >= 3);
    const Vec2 s = p.vertices[0];

    Real area = 0;
    Vec2 center{};     // area-weighted centroid accumulator, relative to s
    Real inertiaS = 0; // I_s^(A): area second moment about s; actual mass
                       // inertia is rho * I_s^(A).

    for (int i = 1; i < p.count - 1; ++i) {
        const Vec2 e1 = p.vertices[i] - s;
        const Vec2 e2 = p.vertices[i + 1] - s;
        const Real D = cross(e1, e2);
        const Real triArea = Real(0.5) * D;
        area += triArea;
        center += (e1 + e2) * (triArea / Real(3));
        const Real intx2 = e1.x * e1.x + e2.x * e1.x + e2.x * e2.x;
        const Real inty2 = e1.y * e1.y + e2.y * e1.y + e2.y * e2.y;
        inertiaS += (Real(1) / Real(12)) * D * (intx2 + inty2);
    }
    KIN_ASSERT(area > Real(1e-9));

    center = center / area; // relative to s

    MassData md;
    md.mass = density * area;
    md.center = s + center;
    // Shift inertia: about s -> about centroid -> about body origin.
    //   I_origin = I_s^(A) - m|center|^2 + m|md.center|^2
    md.inertia = density * inertiaS +
                 md.mass * (dot(md.center, md.center) - dot(center, center));
    return md;
}

} // namespace

Polygon makeBox(Real hx, Real hy, Vec2 center, Real angle) {
    const Rot2 q(angle);
    const Vec2 localVerts[4] = {
        {-hx, -hy},
        { hx, -hy},
        { hx,  hy},
        {-hx,  hy}
    };
    const Vec2 localNormals[4] = {
        { 0, -1},
        { 1,  0},
        { 0,  1},
        {-1,  0}
    };

    Polygon p;
    p.count = 4;
    for (int i = 0; i < 4; ++i) {
        p.vertices[i] = center + rotate(q, localVerts[i]);
        p.normals[i] = rotate(q, localNormals[i]);
    }
    p.centroid = center;
    return p;
}

// Convex hull by Andrew's monotone chain: sort by x then y, build the lower
// and upper chains, popping any point that makes a clockwise (or straight)
// turn. The result is counter-clockwise, which is the winding the engine
// expects.
std::optional<Polygon> makePolygon(std::span<const Vec2> points) {
    if (points.size() < 3)
        return std::nullopt;

    std::vector<Vec2> pts(points.begin(), points.end());
    std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });

    // Drop points closer than half a slop to the previously kept one
    // (duplicates / slivers).
    const Real tol2 = square(Real(0.5) * kLinearSlop);
    std::vector<Vec2> unique;
    for (Vec2 v : pts)
        if (unique.empty() || lengthSq(v - unique.back()) > tol2)
            unique.push_back(v);
    if (unique.size() < 3)
        return std::nullopt;

    const std::size_t n = unique.size();
    std::vector<Vec2> hull(2 * n);
    std::size_t k = 0;
    for (std::size_t i = 0; i < n; ++i) { // lower chain
        while (k >= 2 &&
               cross(hull[k - 1] - hull[k - 2], unique[i] - hull[k - 2]) <= 0)
            --k;
        hull[k++] = unique[i];
    }
    for (std::size_t i = n - 1, t = k + 1; i-- > 0;) { // upper chain
        while (k >= t &&
               cross(hull[k - 1] - hull[k - 2], unique[i] - hull[k - 2]) <= 0)
            --k;
        hull[k++] = unique[i];
    }
    hull.resize(k - 1); // last point repeats the first

    if (hull.size() < 3 ||
        hull.size() > static_cast<std::size_t>(kMaxPolygonVertices))
        return std::nullopt;

    Polygon p;
    p.count = static_cast<int>(hull.size());
    for (int i = 0; i < p.count; ++i)
        p.vertices[i] = hull[static_cast<std::size_t>(i)];
    computeNormals(p);
    p.centroid = computePolygonMass(p, Real(1)).center;
    return p;
}

MassData computeMass(const Geometry& g, Real density) {
    if (const Circle* c = std::get_if<Circle>(&g)) {
        // Solid disc: area = pi r^2, inertia about its center = m r^2 / 2.
        // Parallel-axis theorem moves it to the body origin: + m |center|^2.
        MassData md;
        md.mass = density * kPi * c->radius * c->radius;
        md.center = c->center;
        md.inertia = md.mass * (Real(0.5) * c->radius * c->radius +
                                dot(c->center, c->center));
        return md;
    }
    return computePolygonMass(std::get<Polygon>(g), density);
}

AABB computeAABB(const Geometry& g, const Transform2& xf) {
    if (const Circle* c = std::get_if<Circle>(&g)) {
        const Vec2 p = transform(xf, c->center);
        return {
            {p.x - c->radius, p.y - c->radius},
            {p.x + c->radius, p.y + c->radius}
        };
    }
    const Polygon& poly = std::get<Polygon>(g);
    Vec2 lo = transform(xf, poly.vertices[0]);
    Vec2 hi = lo;
    for (int i = 1; i < poly.count; ++i) {
        const Vec2 v = transform(xf, poly.vertices[i]);
        lo = {std::min(lo.x, v.x), std::min(lo.y, v.y)};
        hi = {std::max(hi.x, v.x), std::max(hi.y, v.y)};
    }
    return {lo, hi};
}

} // namespace kin
