#include <kinetic/render/SdlDebugDraw.hpp>

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace kin {

namespace {

/// @brief converts from float in [0.0, 1.0] to uint8 in [0, 255]
Uint8 toByte(float v) {
    return static_cast<Uint8>(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

} // namespace

SdlDebugDraw::SdlDebugDraw(SDL_Renderer* renderer) : m_renderer(renderer) {
    SDL_SetRenderDrawBlendMode(m_renderer, SDL_BLENDMODE_BLEND);
}

void SdlDebugDraw::syncViewport() {
    int w = 0, h = 0;
    if (SDL_GetCurrentRenderOutputSize(m_renderer, &w, &h)) {
        camera.viewportW = static_cast<Real>(w);
        camera.viewportH = static_cast<Real>(h);
    }
}

void SdlDebugDraw::setColor(Color c) {
    SDL_SetRenderDrawColor(m_renderer, toByte(c.r), toByte(c.g), toByte(c.b),
                           toByte(c.a));
}

void SdlDebugDraw::line(Vec2 a, Vec2 b, Color c) {
    const Vec2 sa = camera.worldToScreen(a);
    const Vec2 sb = camera.worldToScreen(b);
    setColor(c);
    SDL_RenderLine(m_renderer, static_cast<float>(sa.x),
                   static_cast<float>(sa.y), static_cast<float>(sb.x),
                   static_cast<float>(sb.y));
}

/// @brief draws a circle with a bunch of line segments
void SdlDebugDraw::circle(Vec2 center, Real radius, Color c) {
    const Vec2 s = camera.worldToScreen(center);
    const float rPx = static_cast<float>(radius * camera.pixelsPerUnit);

    // find number of segments to use based on radius (can tune mult factor)
    const int segments = std::clamp(static_cast<int>(rPx * 0.75f), 12, 64);

    // up to 64 segments + 1 closing point
    SDL_FPoint pts[65];

    // divide full circle into segments equal angles
    const float step =
        2.0f * std::numbers::pi_v<float> / static_cast<float>(segments);

    // generate segments + 1 points on cirlce, where last point == first point
    for (int i = 0; i <= segments; ++i) {
        const float a = step * static_cast<float>(i);
        pts[i] = {static_cast<float>(s.x) + std::cos(a) * rPx,
                  static_cast<float>(s.y) + std::sin(a) * rPx};
    }

    setColor(c);
    SDL_RenderLines(m_renderer, pts, segments + 1);
}

/// @brief draws a small square centered at p
void SdlDebugDraw::point(Vec2 p, Color c) {
    const Vec2 s = camera.worldToScreen(p);
    const SDL_FRect r{static_cast<float>(s.x) - 2.0f,
                      static_cast<float>(s.y) - 2.0f, 4.0f, 4.0f};
    setColor(c);
    SDL_RenderFillRect(m_renderer, &r);
}

void SdlDebugDraw::polygon(const Vec2* verts, int count, Color c) {
    if (count < 2)
        return;

    // one batched SDL call instead of `count` separate line calls
    std::vector<SDL_FPoint> pts;
    pts.reserve(static_cast<std::size_t>(count) + 1);
    for (int i = 0; i <= count; ++i) {
        const Vec2 s = camera.worldToScreen(verts[i % count]);
        pts.push_back({static_cast<float>(s.x), static_cast<float>(s.y)});
    }
    setColor(c);
    SDL_RenderLines(m_renderer, pts.data(), static_cast<int>(pts.size()));
}

} // namespace kin
