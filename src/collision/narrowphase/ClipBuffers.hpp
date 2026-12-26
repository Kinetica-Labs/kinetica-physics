#pragma once
// Рабочие массивы обрезки граней (ClipScratch) из запаса шага, без заполнения: их пишет сама обрезка.

#include "HullClip.hpp"
#include "memory/StepMemory.hpp"

namespace kp {

// Массив без начальных нулей: обрезка всё равно запишет каждый элемент до чтения, а у оболочек в десятки вершин
// заполнение нулями заметно удорожало бы каждую пару.
template<class T> class Uninitialized {
public:
    explicit Uninitialized(int count) : m_data(static_cast<T*>(StepMemory::take(size_t(count) * sizeof(T)))) {}
    ~Uninitialized() { StepMemory::give(m_data); }
    Uninitialized(const Uninitialized&) = delete;
    Uninitialized& operator=(const Uninitialized&) = delete;
    T* data() const { return m_data; }
    T& operator[](int i) const { return m_data[i]; }

private:
    T* m_data;
};

class ClipBuffers {
    Uninitialized<ContactCandidate> m_first, m_second;
    Uninitialized<int> m_idsA, m_idsB;

public:
    explicit ClipBuffers(int count)
        : m_first(count),
          m_second(count),
          m_idsA(count),
          m_idsB(count),
          scratch{{m_first.data(), m_idsA.data(), count}, {m_second.data(), m_idsB.data(), count}} {}
    const ClipScratch scratch;
};

} // namespace kp
