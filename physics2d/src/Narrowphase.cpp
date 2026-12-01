#include "Narrowphase.hpp"

#include <algorithm>

#include <kinetic/core/Assert.hpp>
#include <kinetic/core/Math.hpp>

namespace kin {

namespace {

// ---------------------------------------------------------------------------
// Circle vs circle
// ---------------------------------------------------------------------------
// TODO: review
void collide(const Circle& a, const Transform2& xfA, const Circle& b,
             const Transform2& xfB, Real margin, Manifold& out) {
    const Vec2 pA = transform(xfA, a.center);
    const Vec2 pB = transform(xfB, b.center);
    const Vec2 d = pB - pA;
    const Real dist = length(d);
    const Real separation = dist - (a.radius + b.radius);
    if (separation > margin)
        return;

    const Vec2 n = dist > Real(1e-9)
                       ? d / dist
                       : Vec2{1, 0}; // coincident centers: pick any direction
    const Vec2 surfaceA = pA + n * a.radius;
    const Vec2 surfaceB = pB - n * b.radius;

    out.normal = n;
    out.count = 1;
    out.points[0].point = (surfaceA + surfaceB) * Real(0.5);
    out.points[0].separation = separation;
    out.points[0].id = 0;
}

// ---------------------------------------------------------------------------
// Polygon (A) vs circle (B)
// ---------------------------------------------------------------------------
// Done in the polygon's local frame. The circle center lies in one of three
// regions relative to its closest edge: before the first vertex, past the
// second vertex, or alongside the face.
// TODO: review
void collide(const Polygon& a, const Transform2& xfA, const Circle& b,
             const Transform2& xfB, Real margin, Manifold& out) {
    const Vec2 c = inverseTransform(xfA, transform(xfB, b.center));
    const Real r = b.radius;

    // Face with the greatest signed distance to the circle center.
    int face = 0;
    Real faceSep = -kInfinity;
    for (int i = 0; i < a.count; ++i) {
        const Real s = dot(a.normals[i], c - a.vertices[i]);
        if (s > faceSep) {
            faceSep = s;
            face = i;
        }
    }
    if (faceSep > r + margin)
        return; // fully outside that face's plane

    const Vec2 v1 = a.vertices[face];
    const Vec2 v2 = a.vertices[(face + 1) % a.count];
    const Real u1 =
        dot(c - v1, v2 - v1); // <= 0 : center is before v1 along the edge
    const Real u2 =
        dot(c - v2, v1 - v2); // <= 0 : center is past v2 along the edge

    Vec2 n, polyPoint;
    Real separation;
    if (u1 <= 0 || u2 <= 0) { // vertex region
        const Vec2 v = u1 <= 0 ? v1 : v2;
        const Vec2 d = c - v;
        const Real dist = length(d);
        separation = dist - r;
        if (separation > margin)
            return;
        n = dist > Real(1e-9) ? d / dist : a.normals[face];
        polyPoint = v;
    } else { // face region
        n = a.normals[face];
        separation = faceSep - r;
        polyPoint = c - n * faceSep; // projection of the center onto the face
    }
    const Vec2 circlePoint = c - n * r;

    out.normal = rotate(xfA.q, n);
    out.count = 1;
    out.points[0].point = transform(xfA, (polyPoint + circlePoint) * Real(0.5));
    out.points[0].separation = separation;
    out.points[0].id = 0;
}

// Circle (A) vs polygon (B): reuse the above with roles swapped, flip the
// normal.
void collide(const Circle& a, const Transform2& xfA, const Polygon& b,
             const Transform2& xfB, Real margin, Manifold& out) {
    collide(b, xfB, a, xfA, margin, out);
    out.normal = -out.normal;
}

// ---------------------------------------------------------------------------
// Polygon vs polygon: SAT + reference/incident face clipping
// ---------------------------------------------------------------------------
Polygon transformPolygon(const Polygon& p, const Transform2& xf) {
    Polygon r;
    r.count = p.count;
    for (int i = 0; i < p.count; ++i) {
        r.vertices[i] = transform(xf, p.vertices[i]);
        r.normals[i] = rotate(xf.q, p.normals[i]);
    }
    r.centroid = transform(xf, p.centroid);
    return r;
}

struct EdgeSeparation {
    int edge{-1};
    Real separation{-kInfinity};
};

// For every edge of `a`, how far is the closest point of `b` in front of it?
// The edge where that distance is greatest is the best separating axis
// candidate. Positive result => a separating axis exists => no collision.
// TODO: review
EdgeSeparation findMaxSeparation(const Polygon& a, const Polygon& b) {
    EdgeSeparation best;
    for (int i = 0; i < a.count; ++i) {
        const Vec2 n = a.normals[i];
        const Vec2 v = a.vertices[i];
        Real si = kInfinity;
        for (int j = 0; j < b.count; ++j)
            si = std::min(si, dot(n, b.vertices[j] - v));
        if (si > best.separation)
            best = {i, si};
    }
    return best;
}

struct ClipVertex {
    Vec2 v;
    std::uint8_t tag{0}; // which feature produced this point (for contact ids)
};

// Keeps the part of segment `in` where dot(normal, p) <= offset.
// TODO: review
int clipSegmentToLine(ClipVertex out[2], const ClipVertex in[2], Vec2 normal,
                      Real offset, std::uint8_t newTag) {
    int n = 0;
    const Real d0 = dot(normal, in[0].v) - offset;
    const Real d1 = dot(normal, in[1].v) - offset;
    if (d0 <= 0)
        out[n++] = in[0];
    if (d1 <= 0)
        out[n++] = in[1];
    if (d0 * d1 < 0) { // endpoints straddle the line: add the intersection
        const Real t = d0 / (d0 - d1);
        out[n].v = in[0].v + (in[1].v - in[0].v) * t;
        out[n].tag = newTag;
        ++n;
    }
    return n;
}

// TODO: review
void collide(const Polygon& a, const Transform2& xfA, const Polygon& b,
             const Transform2& xfB, Real margin, Manifold& out) {
    // Work in A's local frame: B's geometry is transformed into it once.
    const Polygon bl = transformPolygon(b, relativeTransform(xfA, xfB));

    const EdgeSeparation sepA = findMaxSeparation(a, bl);
    if (sepA.separation > margin)
        return;
    const EdgeSeparation sepB = findMaxSeparation(bl, a);
    if (sepB.separation > margin)
        return;

    // Prefer A's face as reference unless B's is clearly better; the small
    // tolerance prevents the choice flickering between frames.
    const bool flip =
        sepB.separation > sepA.separation + Real(0.1) * kLinearSlop;
    const Polygon& ref = flip ? bl : a;
    const Polygon& inc = flip ? a : bl;
    const int refEdge = flip ? sepB.edge : sepA.edge;
    const Vec2 refNormal = ref.normals[refEdge];

    // Incident edge: the edge of the other polygon most anti-parallel to the
    // reference normal.
    int incEdge = 0;
    Real minDot = kInfinity;
    for (int i = 0; i < inc.count; ++i) {
        const Real d = dot(refNormal, inc.normals[i]);
        if (d < minDot) {
            minDot = d;
            incEdge = i;
        }
    }
    const ClipVertex incident[2] = {
        {                  inc.vertices[incEdge], 0},
        {inc.vertices[(incEdge + 1) % inc.count], 1}
    };

    // Clip the incident edge to the side planes of the reference edge.
    const Vec2 v11 = ref.vertices[refEdge];
    const Vec2 v12 = ref.vertices[(refEdge + 1) % ref.count];
    const Vec2 tangent = normalized(v12 - v11);

    ClipVertex clip1[2], clip2[2];
    if (clipSegmentToLine(clip1, incident, -tangent, -dot(tangent, v11), 2) < 2)
        return;
    if (clipSegmentToLine(clip2, clip1, tangent, dot(tangent, v12), 3) < 2)
        return;

    // Keep clipped points that lie behind (or within margin of) the reference
    // face.
    out.normal = rotate(xfA.q, flip ? -refNormal : refNormal); // always A -> B
    out.count = 0;
    for (const ClipVertex& cv : clip2) {
        const Real s = dot(refNormal, cv.v - v11);
        if (s > margin)
            continue;
        ManifoldPoint& mp = out.points[out.count++];
        mp.point = transform(
            xfA,
            cv.v - refNormal * (Real(0.5) * s)); // midway between the surfaces
        mp.separation = s;
        mp.id = (flip ? 0x80000000u : 0u) |
                (static_cast<std::uint32_t>(refEdge) << 16) |
                (static_cast<std::uint32_t>(incEdge) << 8) | cv.tag;
    }
}

} // namespace

void collide(const Geometry& a, const Transform2& xfA, const Geometry& b,
             const Transform2& xfB, Real margin, Manifold& out) {
    out.count = 0;
    std::visit([&](const auto& ga,
                   const auto& gb) { collide(ga, xfA, gb, xfB, margin, out); },
               a, b);
}

} // namespace kin
