#pragma once

#include <limits>

#include <kinetic/core/Real.hpp>

namespace kin {

inline constexpr Real kPi = Real(3.14159265358979323846);
inline constexpr Real kInfinity = std::numeric_limits<Real>::infinity();

constexpr Real square(Real x) { return x * x; }

} // namespace kin
