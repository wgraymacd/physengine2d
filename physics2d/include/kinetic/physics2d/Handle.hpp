#pragma once

#include <cstdint>

namespace kin {

// A handle is a slot index plus a generation counter. When a slot is freed its
// generation is bumped, so a stale handle to a destroyed object is detectably
// invalid instead of silently pointing at whatever reused the slot. Because
// users never hold pointers, the engine is free to reshuffle its storage.
template <class Tag> struct Handle {
    static constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

    std::uint32_t index{kInvalidIndex};
    std::uint32_t generation{
        0}; // 0 is never a live generation: default handles are null

    constexpr bool isNull() const { return generation == 0; }
    friend constexpr bool operator==(const Handle&, const Handle&) = default;
};

struct BodyTag;
struct ShapeTag;
using BodyId = Handle<BodyTag>;
using ShapeId = Handle<ShapeTag>;

} // namespace kin
