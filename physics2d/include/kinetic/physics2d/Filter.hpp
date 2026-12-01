#pragma once

#include <cstdint>

namespace kin {

// Collision filtering (bitmasks)
//      category : what this shape IS (usually exactly one bit)
//      mask     : what this shape COLLIDES WITH (any bits)
//      group    : optional override; shapes sharing a non-zero group either
//                 ALWAYS collide (group > 0) or NEVER collide (group < 0),
//                 regardless of category/mask
struct Filter {
    std::uint32_t category{0x1u};
    std::uint32_t mask{0xFFFFFFFFu};
    std::int32_t group{0};
};

inline bool shouldCollide(const Filter& a, const Filter& b) {
    if (a.group != 0 && a.group == b.group)
        return a.group > 0;
    return (a.mask & b.category) != 0 && (b.mask & a.category) != 0;
}

} // namespace kin
