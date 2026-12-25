#pragma once
// Массив со встроенным местом на N элементов: пока их не больше N, к куче он не обращается.
//
// Точки площадки контакта, вершины обрезаемой грани, вершины многогранника в осях соседа — массивы на
// несколько элементов, которые создаются десятки тысяч раз за кадр. У std::vector каждый такой
// массив — обращение к куче: у пирамиды из 36 кубов их было 61 тысяча на кадр (замер
// study-allocations). Здесь элементы лежат в самом объекте; если их стало больше N, массив
// переезжает в кучу и дальше ведёт себя как обычный. Элементы — только простые данные, которые можно
// копировать побайтно. Порядок элементов тот же, что у std::vector: на ответ движка замена не влияет.

#include <cstddef>
#include <cstring>
#include <new>
#include <type_traits>

namespace kp {

template<class T, size_t N> class SmallVector {
    static_assert(std::is_trivially_copyable<T>::value, "SmallVector хранит только побайтно копируемые данные");

public:
    SmallVector() {}
    SmallVector(const SmallVector& other) { *this = other; }
    SmallVector& operator=(const SmallVector& other) {
        if (this == &other) return *this;
        m_size = 0;
        reserve(other.m_size);
        std::memcpy(static_cast<void*>(m_data), other.m_data, other.m_size * sizeof(T));
        m_size = other.m_size;
        return *this;
    }
    ~SmallVector() {
        if (m_data != local()) ::operator delete(m_data);
    }

    T* data() { return m_data; }
    const T* data() const { return m_data; }
    size_t size() const { return m_size; }
    T& operator[](size_t i) { return m_data[i]; }
    const T& operator[](size_t i) const { return m_data[i]; }
    void push_back(const T& value) {
        const T copy = value; // value может лежать в этом же массиве и переехать при росте
        reserve(m_size + 1);
        new (m_data + m_size++) T(copy);
    }
    void clear() { m_size = 0; }
    // Новые элементы — со значениями по умолчанию.
    void resize(size_t count) {
        reserve(count);
        for (size_t i = m_size; i < count; ++i) new (m_data + i) T();
        m_size = count;
    }

private:
    T* local() { return reinterpret_cast<T*>(m_inline); }
    void reserve(size_t count) {
        if (count <= m_capacity) return;
        const size_t roomy = count > 2 * m_capacity ? count : 2 * m_capacity;
        T* moved = static_cast<T*>(::operator new(roomy * sizeof(T)));
        std::memcpy(static_cast<void*>(moved), m_data, m_size * sizeof(T));
        if (m_data != local()) ::operator delete(m_data);
        m_data = moved;
        m_capacity = roomy;
    }

    alignas(T) unsigned char m_inline[N * sizeof(T)];
    T* m_data = local();
    size_t m_size = 0;
    size_t m_capacity = N;
};

// Обход и алгоритмы стандартной библиотеки: begin(v), end(v).
template<class T, size_t N> T* begin(SmallVector<T, N>& v) { return v.data(); }
template<class T, size_t N> T* end(SmallVector<T, N>& v) { return v.data() + v.size(); }
template<class T, size_t N> const T* begin(const SmallVector<T, N>& v) { return v.data(); }
template<class T, size_t N> const T* end(const SmallVector<T, N>& v) { return v.data() + v.size(); }

} // namespace kp
