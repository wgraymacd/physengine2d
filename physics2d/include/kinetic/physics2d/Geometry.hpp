#pragma once

#include <array>
#include <optional>
#include <span>
#include <variant>

#include <kinetic/core/AABB.hpp>
#include <kinetic/core/Transform2.hpp>
#include <kinetic/core/Vec2.hpp>
#include <kinetic/physics2d/Constants.hpp>

namespace kin {

// All geometry is stored in BODY-LOCAL coordinates (relative to the body's
// origin), so a shape can be offset/rotated within its body.

struct Circle {
    Vec2 center{}; // d_i: circle-center offset from the body origin
    Real radius{Real(0.5)};
};

// Convex polygon, counter-clockwise winding, outward unit normals.
// Build with makeBox() or makePolygon() rather than by hand.
struct Polygon {
    std::array<Vec2, kMaxPolygonVertices> vertices{};
    std::array<Vec2, kMaxPolygonVertices>
        normals{}; // normals[i] belongs to edge i -> i+1
    int count{0};
    Vec2 centroid{}; // r_C,i: centroid in body-local coordinates
};

using Geometry = std::variant<Circle, Polygon>;

// Axis-aligned box of half-extents (hx, hy), optionally offset and rotated.
Polygon makeBox(Real hx, Real hy, Vec2 center = {}, Real angle = 0);

// Convex hull of a point cloud. Returns nullopt if the points are degenerate
// (fewer than 3 distinct, or all collinear) or the hull exceeds
// kMaxPolygonVertices.
std::optional<Polygon> makePolygon(std::span<const Vec2> points);

struct MassData {
    Real mass{0}; // m_i
    Vec2 center{}; // r_i: shape centroid in body-local coordinates
    Real inertia{0}; // I_O,i: rotational inertia about the body origin
};

MassData computeMass(const Geometry& geometry, Real density);
AABB computeAABB(const Geometry& geometry, const Transform2& xf);

} // namespace kin
