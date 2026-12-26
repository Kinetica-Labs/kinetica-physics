#pragma once
// Массив для рабочей памяти шага, который не обнуляется при resize: обычный vector обнуляет новые элементы
// одним потоком, а здесь размер задаётся сразу и каждый элемент создаёт (make) тот поток, который его
// заполняет. Приём — как b3AllocateArenaItem у Box3D (be8c73189, MIT).

#include "memory/StepMemory.hpp"
#include <new>
#include <type_traits>

namespace kp {

// Для массивов, которые живут между кадрами: StepArray не должен пережить шаг.
template<class T> using HeapArray = std::vector<T>;

// T хранится в ячейках сырых байтов; Array — StepArray (до конца кадра) или HeapArray (между кадрами).
template<class T, template<class> class Array = StepArray> class RawArray {
public:
    RawArray() = default;
    explicit RawArray(size_t count) : m_cells(count) {}
    void resize(size_t count) { m_cells.resize(count); }
    void reserve(size_t count) { m_cells.reserve(count); }
    size_t size() const { return m_cells.size(); }
    bool empty() const { return m_cells.empty(); }
    // Создаёт элемент i на месте: поля получают свои начальные значения.
    T& make(size_t i) { return *::new (static_cast<void*>(m_cells[i].bytes)) T{}; }
    T& emplace_back() {
        m_cells.emplace_back();
        return make(m_cells.size() - 1);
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

private:
    static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);
    struct alignas(T) Cell {
        unsigned char bytes[sizeof(T)];
        Cell() {} // пустой конструктор: vector не обнуляет ячейку
    };
    Array<Cell> m_cells;
};

} // namespace kp
