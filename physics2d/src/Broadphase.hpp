#pragma once

#include <span>
#include <vector>

#include <kinetic/core/AABB.hpp>
#include <kinetic/physics2d/Handle.hpp>

namespace kin {

struct Proxy {
    AABB box;
    ShapeId shape;
};

struct ShapePair {
    ShapeId a;
    ShapeId b; // a.index < b.index
};

// O(n^2) reference broadphase. Simple, obviously correct, and the oracle that
// a faster structure (dynamic AABB tree, sweep-and-prune) must agree with.
//
// CONTRACT for any broadphase (keeps the swap painless):
//   * input proxies are ordered by ascending shape.index
//   * `accept(a, b)` is the pair filter (collision filter, same-body,
//   static-static...);
//     it is applied INSIDE the pair test so rejected pairs never reach the
//     narrowphase
//   * output pairs are unique and sorted by (a.index, b.index) -- the contact
//     manager merges them against last frame's contacts in that order
class BruteForceBroadphase {
  public:
    template <class Accept>
    void findPairs(std::span<const Proxy> proxies, Accept&& accept,
                   std::vector<ShapePair>& out) const {
        out.clear();
        for (std::size_t i = 0; i < proxies.size(); ++i) {
            for (std::size_t j = i + 1; j < proxies.size(); ++j) {
                if (!overlaps(proxies[i].box, proxies[j].box))
                    continue;
                if (!accept(proxies[i].shape, proxies[j].shape))
                    continue;
                out.push_back({proxies[i].shape, proxies[j].shape});
            }
        }
    }
};

} // namespace kin
