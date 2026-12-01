#pragma once

#include <kinetic/core/Real.hpp>
#include <kinetic/physics2d/Filter.hpp>

namespace kin {

// Everything about a shape that is NOT its geometry. Mass and rotational
// inertia of a body are computed from its shapes' geometry and density; nobody
// sets mass by hand.
struct ShapeDef {
    Real density{1}; // rho: areal density in kg / m^2. Zero contributes no mass.
    Real friction{Real(0.6)};
    Real restitution{0}; // bounciness, 0..1
    Filter filter{};
    bool isSensor{
        false}; // reports overlap events but never collides physically
};

} // namespace kin
