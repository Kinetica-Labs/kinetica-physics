#pragma once
// Значение за указателем: копируется и перемещается вместе с владельцем, как обычное поле. В заголовке владельца его
// тип может быть только объявлен — так внутренности World не видны тем, кто включает World.hpp. Раскрытый тип нужен
// один раз, в make(). В C++26 для этого есть std::indirect.

#include <utility>

namespace kp {

template<class T> class Indirect {
public:
    static Indirect make() {
        static constexpr Operations operations{
            []() { return new T(); },
            [](const T& value) { return new T(value); },
            [](T* value) { delete value; },
        };
        return Indirect(&operations);
    }

    Indirect(const Indirect& other)
        : m_operations(other.m_operations), m_value(other.m_operations->copy(*other.m_value)) {}
    // Тот, откуда взяли, остаётся с новым пустым значением: им можно пользоваться дальше.
    Indirect(Indirect&& other) : Indirect(other.m_operations) { std::swap(m_value, other.m_value); }
    Indirect& operator=(Indirect other) {
        std::swap(m_value, other.m_value);
        return *this;
    }
    ~Indirect() { m_operations->destroy(m_value); }

    T& operator*() { return *m_value; }
    const T& operator*() const { return *m_value; }
    T* operator->() { return m_value; }
    const T* operator->() const { return m_value; }

private:
    struct Operations {
        T* (*create)();
        T* (*copy)(const T&);
        void (*destroy)(T*);
    };
    explicit Indirect(const Operations* operations) : m_operations(operations), m_value(operations->create()) {}

    const Operations* m_operations;
    T* m_value;
};

} // namespace kp
