#pragma once
#include <collision/ContactPair.h>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>

namespace kp {
struct ContactMemory;

// Зазоры в метрах, по номеру площадки в памяти предыдущего кадра.
// Позы начала кадра нужны прибору, запросившему мировые точки уже после сдвига.
class RecycledContactGaps {
public:
    void begin(const std::vector<Body>& bodies, size_t slots);
    std::array<Real,4>& at(size_t slot) { return m_current[slot]; }
    const std::array<Real,4>& at(size_t slot) const { return m_current[slot]; }
    void observe(const std::vector<ContactMemory>& memories, std::vector<ContactPair>& pairs) const;
private:
    std::vector<std::array<Real,4>> m_current;
    std::vector<Transform> m_poses;
    std::array<std::uint64_t,2> m_control{};
    std::shared_ptr<std::mutex> m_readers; // Копии мира имеют независимые точки и общий замок для их чтения.
    mutable bool m_observed = true;
};
} // namespace kp
