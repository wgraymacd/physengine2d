#pragma once

#include <cstdint>
#include <vector>

namespace kin {

// Hands out slot indices and recycles freed ones, tracking a generation per
// slot so handles to destroyed objects can be detected. The owning store keeps
// its data in arrays indexed by slot.
class SlotAllocator {
  public:
    std::uint32_t allocate() {
        if (!m_free.empty()) {
            const std::uint32_t i = m_free.back();
            m_free.pop_back();
            m_alive[i] = 1;
            ++m_aliveCount;
            return i;
        }

        m_generation.push_back(1); // generation 0 is reserved for "null handle"
        m_alive.push_back(1);
        ++m_aliveCount;
        return static_cast<std::uint32_t>(m_alive.size() - 1);
    }

    void release(std::uint32_t i) {
        m_alive[i] = 0;
        ++m_generation[i];
        m_free.push_back(i);
        --m_aliveCount;
    }

    bool isAlive(std::uint32_t i) const { return i < m_alive.size() && m_alive[i]; }
    bool matches(std::uint32_t i, std::uint32_t gen) const {
        return isAlive(i) && m_generation[i] == gen;
    }
    std::uint32_t generation(std::uint32_t i) const { return m_generation[i]; }

    std::uint32_t capacity() const { return static_cast<std::uint32_t>(m_alive.size()); }
    std::size_t aliveCount() const { return m_aliveCount; }

  private:
    std::vector<std::uint8_t> m_alive;
    std::vector<std::uint32_t> m_generation;
    std::vector<std::uint32_t> m_free;
    std::size_t m_aliveCount{0};
};

} // namespace kin
