#pragma once

#include <vector>

#include <kinetic/physics2d/Handle.hpp>

namespace kin {

struct ContactEvent {
    ShapeId a;
    ShapeId b;

    // a.index < b.index
    // either may have been destroyed since the event fired
};

// Filled during World::step() and valid until the NEXT step() call.
// Events are buffered rather than delivered as callbacks so your code can never
// mutate the world while the solver is running.
struct WorldEvents {
    std::vector<ContactEvent> contactBegin;
    std::vector<ContactEvent> contactEnd;
    std::vector<ContactEvent> sensorBegin;
    std::vector<ContactEvent> sensorEnd;

    void clear() {
        contactBegin.clear();
        contactEnd.clear();
        sensorBegin.clear();
        sensorEnd.clear();
    }
};

} // namespace kin
