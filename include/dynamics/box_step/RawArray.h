#pragma once
// Память шага без обнуления, как b3AllocateArenaItem у Box3D (be8c73189, MIT): размер задаётся сразу,
// а элемент создаёт тот поток, который его готовит (make). Обнуление в resize шло одним потоком:
// 0,07 мс площадок и 0,11 мс пачек на кадр летящей кучи из 1000 кубов при 8 потоках.
#include <math/StepMemory.h>
#include <new>
#include <type_traits>

namespace kp::boxstep {
template<class T> using HeapArray = std::vector<T>; // место держится между кадрами

template<class T, template<class> class Array = StepArray> class RawArray {
    static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);
    struct alignas(T) Cell {
        unsigned char bytes[sizeof(T)];
        Cell() {} // пустой конструктор: vector не обнуляет ячейку
    };
    Array<Cell> m_cells;

public:
    RawArray() = default;
    explicit RawArray(size_t count) : m_cells(count) {}
    void resize(size_t count) { m_cells.resize(count); }
    void reserve(size_t count) { m_cells.reserve(count); }
    size_t size() const { return m_cells.size(); }
    bool empty() const { return m_cells.empty(); }
    // Создать элемент на месте: поля получают свои начальные значения.
    T& make(size_t i) { return *::new (static_cast<void*>(m_cells[i].bytes)) T{}; }
    T& emplace_back() {
        m_cells.emplace_back();
        return make(m_cells.size()-1);
    }
    void pop_back() { m_cells.pop_back(); }
    void clear() { m_cells.clear(); }
    void swap(RawArray& other) { m_cells.swap(other.m_cells); }
    T* begin() { return reinterpret_cast<T*>(m_cells.data()); }
    T* end() { return begin() + size(); }
    const T* begin() const { return reinterpret_cast<const T*>(m_cells.data()); }
    const T* end() const { return begin() + size(); }
    T& operator[](size_t i) { return *std::launder(reinterpret_cast<T*>(m_cells[i].bytes)); }
    const T& operator[](size_t i) const { return *std::launder(reinterpret_cast<const T*>(m_cells[i].bytes)); }
};
} // namespace kp::boxstep
