#pragma once
// Вид на массив: указатель и длина. Массивом не владеет и годится для любого std::vector — и
// обычного, и живущего до конца шага (StepArray): функции решателя берут тела через него.

#include <cstddef>
#include <vector>

namespace kp {

template <class T> class Span {
public:
    Span() = default;
    Span(const T* data, size_t size) : m_data(data), m_size(size) {}
    template <class Allocator> Span(const std::vector<T, Allocator>& all) : m_data(all.data()), m_size(all.size()) {}
    const T& operator[](size_t i) const { return m_data[i]; }
    size_t size() const { return m_size; }
    const T* begin() const { return m_data; }
    const T* end() const { return m_data + m_size; }

private:
    const T* m_data = nullptr;
    size_t m_size = 0;
};

} // namespace kp
