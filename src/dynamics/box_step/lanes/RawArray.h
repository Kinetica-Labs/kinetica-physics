#pragma once
// Память шага без обнуления, как b3AllocateArenaItem у Box3D (be8c73189, MIT): размер задаётся сразу,
// а элемент создаёт тот поток, который его готовит (make). Обнуление в resize шло одним потоком:
// 0,07 мс площадок и 0,11 мс пачек на кадр летящей кучи из 1000 кубов при 8 потоках.
#include <math/StepMemory.h>
#include <new>
#include <type_traits>

namespace kp::boxstep {
template<class T> class RawArray {
    static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);
    struct alignas(T) Cell {
        unsigned char bytes[sizeof(T)];
        Cell() {} // пустой конструктор: vector не обнуляет ячейку
    };
    StepArray<Cell> cells_;

public:
    RawArray() = default;
    explicit RawArray(size_t count) : cells_(count) {}
    void resize(size_t count) { cells_.resize(count); }
    void reserve(size_t count) { cells_.reserve(count); }
    size_t size() const { return cells_.size(); }
    bool empty() const { return cells_.empty(); }
    // Создать элемент на месте: поля получают свои начальные значения.
    T& make(size_t i) { return *::new (static_cast<void*>(cells_[i].bytes)) T{}; }
    T& emplace_back() {
        cells_.emplace_back();
        return make(cells_.size()-1);
    }
    void pop_back() { cells_.pop_back(); }
    T& operator[](size_t i) { return *std::launder(reinterpret_cast<T*>(cells_[i].bytes)); }
    const T& operator[](size_t i) const { return *std::launder(reinterpret_cast<const T*>(cells_[i].bytes)); }
};
} // namespace kp::boxstep
