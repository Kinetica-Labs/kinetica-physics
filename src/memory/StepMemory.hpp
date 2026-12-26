#pragma once
// Память на время шага мира.
//
// Решатель создаёт за шаг десятки тысяч рабочих массивов — строки систем, матрицы, списки точек, — и
// все они не нужны после шага. Пока в потоке открыт StepMemory, такие массивы (StepArray) берут
// память сдвигом указателя из запаса потока, а не из кучи; освобождения нет — запас целиком
// возвращается, когда закрывается самый внешний StepMemory. Вне шага StepArray работает как обычный
// std::vector, через кучу: приборы и проверки, вызывающие части решателя напрямую, ничего не замечают.
//
// Запас у каждого потока свой и возвращается, когда этот поток закрывает свой самый внешний
// StepMemory: несколько миров можно шагать из разных потоков одновременно. Потоки пула (WorkerPool)
// сами шагов не открывают — они берут память для чужих шагов, и их запасы возвращаются, когда в
// процессе не открыто ни одного StepMemory.
//
// Правило одно: StepArray не должен пережить шаг. Всё, что живёт между шагами — тела, память сил
// контакта и импульсов сочленений, рабочие массивы потоков, — хранится в std::vector.
// С переменной окружения KP_STEP_MEMORY=check запас при возврате затирается: массив, переживший шаг,
// даёт мусор сразу, а не когда-нибудь (так проверяются правки).

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

namespace kp {

class StepMemory {
public:
    StepMemory();
    ~StepMemory();
    StepMemory(const StepMemory&) = delete;
    StepMemory& operator=(const StepMemory&) = delete;

    // Память под bytes байт, выровненная на 16; освобождается через give.
    static void* take(size_t bytes);
    static void give(void* memory) noexcept;
    // Сколько байт запаса этого потока сейчас занято (для проверок: после шага — ноль).
    static size_t held();
    // Поток пула объявляет себя: память он берёт для шагов других потоков.
    static void serve();

    // Возврат части запаса раньше конца шага: всё, что поток взял после создания Scope, отдаётся при
    // его разрушении. Для рабочих массивов одного решения системы: без этого шаг, в котором таких
    // решений сотни тысяч, держит память каждого до своего конца. Массив, созданный раньше Scope,
    // расти внутри него не должен — его новая память была бы отдана вместе с остальной (с
    // KP_STEP_MEMORY=check отданная часть затирается, и такая ошибка видна сразу).
    class Scope {
    public:
        Scope();
        ~Scope();
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;

    private:
        size_t m_block, m_used;
    };
};

template<class T> struct StepAllocator {
    using value_type = T;
    StepAllocator() = default;
    template<class U> StepAllocator(const StepAllocator<U>&) {}
    T* allocate(size_t count) {
        if constexpr (alignof(T) <= 16) return static_cast<T*>(StepMemory::take(count * sizeof(T)));
        constexpr size_t extra = sizeof(void*) + alignof(T) - 1;
        if (count > (std::numeric_limits<size_t>::max() - extra - 31) / sizeof(T)) throw std::bad_array_new_length();
        const size_t bytes = count * sizeof(T);
        void* raw = StepMemory::take(bytes + extra);
        size_t space = bytes + extra - sizeof(void*);
        void* aligned = static_cast<char*>(raw) + sizeof(void*);
        std::align(alignof(T), bytes, aligned, space);
        std::memcpy(static_cast<char*>(aligned) - sizeof(raw), &raw, sizeof(raw));
        return static_cast<T*>(aligned);
    }
    void deallocate(T* memory, size_t) noexcept {
        void* raw = memory;
        if constexpr (alignof(T) > 16) std::memcpy(&raw, reinterpret_cast<char*>(memory) - sizeof(raw), sizeof(raw));
        StepMemory::give(raw);
    }
    template<class U> bool operator==(const StepAllocator<U>&) const { return true; }
    template<class U> bool operator!=(const StepAllocator<U>&) const { return false; }
};

// Массив, живущий не дольше шага мира.
template<class T> using StepArray = std::vector<T, StepAllocator<T>>;

// По возрастанию и каждое значение один раз.
template<class Array> void sortUnique(Array& items) {
    std::sort(items.begin(), items.end());
    items.erase(std::unique(items.begin(), items.end()), items.end());
}

// Раскладывает items по группам placeOf(item), внутри группы порядок прежний. end — нули на входе; на выходе группа k —
// items[end[k − 1], end[k]).
template<class Item, class PlaceOf>
void groupByPlace(StepArray<Item>& items, const PlaceOf& placeOf, StepArray<size_t>& end) {
    for (const Item& item : items) ++end[placeOf(item)];
    for (size_t k = 1; k < end.size(); ++k) end[k] += end[k - 1];
    StepArray<Item> sorted(items.size());
    for (size_t i = items.size(); i-- > 0;) sorted[--end[placeOf(items[i])]] = items[i];
    for (size_t k = 0; k + 1 < end.size(); ++k) end[k] = end[k + 1]; // начало группы — конец предыдущей
    end.back() = items.size();
    items.swap(sorted);
}

} // namespace kp
