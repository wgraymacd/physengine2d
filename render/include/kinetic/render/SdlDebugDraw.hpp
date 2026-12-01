#pragma once

#include <kinetic/core/DebugDraw.hpp>
#include <kinetic/render/Camera2D.hpp>

struct SDL_Renderer; // forward declaration; no SDL headers needed here

namespace kin {

// DebugDraw backend built on SDL_Renderer. The app owns the window, the
// renderer, clearing, and presenting; this class only draws primitives.
class SdlDebugDraw final : public DebugDraw {
  public:
    // explicit: prevents implicit conversion from argument type to class type
    // when a constructor takes exactly one argument
    explicit SdlDebugDraw(SDL_Renderer* renderer);

    /// @brief Handles window resizing, adjusting camera viewport. Called once
    /// per frame before drawing.
    void syncViewport();

    // overrides: using `override` tells compiler you intend to override
    // function, so can't accidentally misspell or change paramter types or drop
    // a const and create a new function; safety mechanism and clarification
    void line(Vec2 a, Vec2 b, Color c) override;
    void circle(Vec2 center, Real radius, Color c) override;
    void point(Vec2 p, Color c) override;
    void polygon(const Vec2* verts, int count, Color c) override;

    Camera2D camera;

  private:
    void setColor(Color c);
    SDL_Renderer* m_renderer;
};

} // namespace kin
