#pragma once
#include <kinetic/core/Vec2.hpp>

namespace kin {

// Maps physics world units (meters, +Y up) to screen pixels (+Y down).
// Keeping this separate from the physics is what lets the simulation use
// natural units regardless of window size or zoom.
struct Camera2D {
    Vec2 center{0, 5};      // world point shown at the middle of the screen
    Real pixelsPerUnit{50}; // zoom
    Real viewportW{1280};   // updated each frame by the renderer
    Real viewportH{720};

    Vec2 worldToScreen(Vec2 w) const {
        return {(w.x - center.x) * pixelsPerUnit + viewportW * Real(0.5),
                viewportH * Real(0.5) - (w.y - center.y) * pixelsPerUnit};
    }
    Vec2 screenToWorld(Vec2 s) const {
        return {(s.x - viewportW * Real(0.5)) / pixelsPerUnit + center.x,
                (viewportH * Real(0.5) - s.y) / pixelsPerUnit + center.y};
    }
};

} // namespace kin
