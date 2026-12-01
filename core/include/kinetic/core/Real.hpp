#pragma once

namespace kin {

// Single switch for the library's floating point precision.
// float is the usual choice for games and GPU interop; double is handy for
// debugging stability problems. Everything else should use Real.
using Real = float;

} // namespace kin
