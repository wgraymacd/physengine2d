#pragma once

#include <cstdint>
#include <vector>

#include <kinetic/core/AABB.hpp>
#include <kinetic/physics2d/Geometry.hpp>
#include <kinetic/physics2d/Handle.hpp>
#include <kinetic/physics2d/Shape.hpp>

#include "BodyStore.hpp"
#include "SlotAllocator.hpp"

namespace kin {

// Shape data indexed by slot. Shapes belong to exactly one body; a body's
// shapes form an intrusive singly-linked list (BodyStore::firstShape ->
// nextOnBody -> ...), so bodies need no per-body heap allocation.
struct ShapeStore {
    SlotAllocator slots;

    std::vector<Geometry> geometry;
    std::vector<ShapeDef> def;
    std::vector<std::uint32_t> body; // owning body slot
    std::vector<std::uint32_t> nextOnBody;
    std::vector<AABB> aabb; // world-space, refreshed every step

    template <class F> void forEachArray(F&& f) {
        f(geometry);
        f(def);
        f(body);
        f(nextOnBody);
        f(aabb);
    }

    void grow(std::size_t n) {
        forEachArray([n](auto& v) { v.resize(n); });
    }

    std::uint32_t create(std::uint32_t bodySlot, const ShapeDef& d,
                         const Geometry& g) {
        const std::uint32_t s = slots.allocate();
        if (s >= geometry.size())
            grow(static_cast<std::size_t>(s) + 1);
        geometry[s] = g;
        def[s] = d;
        body[s] = bodySlot;
        nextOnBody[s] = kNullSlot;
        aabb[s] = AABB{};
        return s;
    }

    void destroy(std::uint32_t s) { slots.release(s); }

    ShapeId idOf(std::uint32_t s) const {
        return ShapeId{s, slots.generation(s)};
    }
    bool isValid(ShapeId id) const {
        return slots.matches(id.index, id.generation);
    }
};

} // namespace kin
