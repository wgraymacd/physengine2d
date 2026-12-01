#pragma once

#include <kinetic/core/Real.hpp>

namespace kin {

// Maximum vertices of a convex polygon. Concave shapes are built from several
// convex shapes attached to one body.
inline constexpr int kMaxPolygonVertices = 8;

// Allowed overlap before position correction kicks in. Also keeps resting
// contacts alive frame to frame (needed for warm starting). Tuned for objects
// of roughly 0.1 - 10 meters.
inline constexpr Real kLinearSlop = Real(0.005); // 5 mm

} // namespace kin
