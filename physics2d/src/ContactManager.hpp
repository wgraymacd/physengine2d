#pragma once

#include <span>
#include <utility>
#include <vector>

#include <kinetic/physics2d/Events.hpp>

#include "Broadphase.hpp"
#include "Contact.hpp"

namespace kin {

// Owns the persistent contact list, kept sorted by pair key.
//
// Each step, update() merges the broadphase's sorted pair list against the old
// sorted contact list (like merging two sorted arrays):
//   old & new : contact persists (impulses preserved for warm starting)
//   new only  : contact created
//   old only  : contact destroyed
// No hash map, no explicit removal logic, and the result is deterministic.
class ContactManager {
  public:
    std::span<Contact> contacts() { return m_contacts; }
    std::span<const Contact> contacts() const { return m_contacts; }
    std::size_t size() const { return m_contacts.size(); }

    // refresh(Contact&, const ShapePair&, bool isNew) must fill/refresh the
    // contact (including running the narrowphase and setting `touching`).
    template <class Refresh>
    void update(std::span<const ShapePair> pairs, Refresh&& refresh,
                WorldEvents& events) {
        m_scratch.clear();
        m_scratch.reserve(pairs.size());

        std::size_t oi = 0;
        for (const ShapePair& pair : pairs) {
            const std::uint64_t key = pairKey(pair.a.index, pair.b.index);

            // Old contacts that sort before this pair are gone.
            while (oi < m_contacts.size() && contactKey(m_contacts[oi]) < key)
                retire(m_contacts[oi++], events);

            Contact c;
            bool isNew = true;
            if (oi < m_contacts.size() && contactKey(m_contacts[oi]) == key) {
                Contact& old = m_contacts[oi++];
                if (old.shapeA == pair.a && old.shapeB == pair.b) {
                    c = old;
                    isNew = false;
                } else {
                    retire(old, events); // same slots, but a shape was
                                         // destroyed and the slot reused
                }
            }

            const bool wasTouching = c.touching;
            refresh(c, pair, isNew);
            if (c.touching != wasTouching)
                emit(c.touching, c, events);
            m_scratch.push_back(c);
        }
        while (oi < m_contacts.size())
            retire(m_contacts[oi++], events);

        m_contacts.swap(m_scratch);
    }

  private:
    static void emit(bool begin, const Contact& c, WorldEvents& ev) {
        auto& list = c.sensor ? (begin ? ev.sensorBegin : ev.sensorEnd)
                              : (begin ? ev.contactBegin : ev.contactEnd);
        list.push_back({c.shapeA, c.shapeB});
    }
    static void retire(const Contact& c, WorldEvents& ev) {
        if (c.touching)
            emit(false, c, ev);
    }

    std::vector<Contact> m_contacts;
    std::vector<Contact> m_scratch;
};

} // namespace kin
