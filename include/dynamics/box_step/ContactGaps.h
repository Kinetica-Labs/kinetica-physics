#pragma once
#include <collision/ContactPair.h>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>

namespace kp {
struct BoxContactMemory;

// Зазоры в метрах, по номеру площадки в памяти предыдущего кадра.
// Позы начала кадра нужны прибору, запросившему мировые точки уже после сдвига.
class BoxContactGaps {
public:
    void begin(const std::vector<Body>& bodies, size_t slots);
    std::array<Real,4>& at(size_t slot) { return current_[slot]; }
    const std::array<Real,4>& at(size_t slot) const { return current_[slot]; }
    void observe(const std::vector<BoxContactMemory>& cache, std::vector<ContactPair>& pairs) const;
private:
    std::vector<std::array<Real,4>> current_;
    std::vector<Transform> poses_;
    std::array<std::uint64_t,2> control_{};
    std::shared_ptr<std::mutex> readers_; // Копии мира имеют независимые точки и общий замок для их чтения.
    mutable bool observed_ = true;
};
} // namespace kp
