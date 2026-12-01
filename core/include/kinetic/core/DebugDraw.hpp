#pragma once

#include <kinetic/core/Vec2.hpp>

namespace kin {

struct Color {
    float r{1}, g{1}, b{1}, a{1};
};

namespace colors {
inline constexpr Color white{1.0f, 1.0f, 1.0f, 1.0f};
inline constexpr Color red{0.95f, 0.30f, 0.30f, 1.0f};
inline constexpr Color green{0.30f, 0.85f, 0.40f, 1.0f};
inline constexpr Color blue{0.35f, 0.55f, 0.95f, 1.0f};
inline constexpr Color gray{0.55f, 0.55f, 0.55f, 1.0f};
inline constexpr Color yellow{0.95f, 0.85f, 0.30f, 1.0f};
} // namespace colors

// Abstract drawing interface. The physics code draws in WORLD units through
// this and never knows what backend (SDL_Renderer, SDL_gpu, ImGui, a test
// recorder...) is on the other end.
// NOTE: this is for debugging and small scenes. A virtual call per primitive
// is fine for thousands of shapes, not for 100k+ particles; those will get a
// dedicated instanced renderer.
// Core declares it, physics2d calls it, and render implements it: if it were in
// render, physics2d would have to depend on render, and if it were in
// physics2d, then render would depend on physics2d just to know an interface.
class DebugDraw {
  public:
    // virtual functions ensure that the program calls the overriden function
    // for the actual derived object, even when you access it through a base
    // class or pointer reference
    virtual ~DebugDraw() = default;

    // three primitives from which everything else if built on top of
    virtual void line(Vec2 a, Vec2 b, Color c) = 0;
    virtual void circle(Vec2 center, Real radius, Color c) = 0;
    virtual void point(Vec2 p, Color c) = 0;

    virtual void polygon(const Vec2* verts, int count, Color c) {
        for (int i = 0; i < count; ++i)
            line(verts[i], verts[(i + 1) % count], c);
    }

    void aabb(Vec2 min, Vec2 max, Color c) {
        const Vec2 v[4] = {
            {min.x, min.y},
            {max.x, min.y},
            {max.x, max.y},
            {min.x, max.y}
        };
        polygon(v, 4, c);
    }

    void arrow(Vec2 from, Vec2 to, Color c, Real head = Real(0.15)) {
        line(from, to, c);
        const Vec2 d = normalized(to - from);
        const Vec2 n = perp(d);
        line(to, to - d * head + n * (head * Real(0.5)), c);
        line(to, to - d * head - n * (head * Real(0.5)), c);
    }
};

} // namespace kin
