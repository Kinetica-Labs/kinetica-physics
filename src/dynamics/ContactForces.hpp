#pragma once
// Силы в точках контакта, запомненные между отрезками шага: тёплый старт решателя.

#include "collision/ContactPair.hpp"
#include "memory/Span.hpp"
#include "math/Vector3.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

namespace kp {

// Какая это точка контакта: пара тел, номер точки в их многообразии и, у составных тел, части.
struct ContactId {
    int a, b;
    std::uint32_t id;
    int partA = 0, partB = 0;
    // Порядок: тела, части, номер точки — точки одной пары тел и частей стоят в массиве подряд.
    bool samePair(const ContactId& o) const { return a == o.a && b == o.b && partA == o.partA && partB == o.partB; }
    bool pairBefore(const ContactId& o) const {
        return a != o.a ? a < o.a : b != o.b ? b < o.b : partA != o.partA ? partA < o.partA : partB < o.partB;
    }
    bool operator<(const ContactId& o) const { return samePair(o) ? id < o.id : pairBefore(o); }
};

inline ContactId idOf(const ContactPair& pair, const ContactPoint& point) {
    return {pair.a, pair.b, point.id, pair.partA, pair.partB};
}

// Точка касания в конце шага — для тех, кто смотрит на шаг снаружи.
struct TouchingPoint {
    int a, b;                 // тела
    Vector3 position, normal; // в мире; нормаль — от a к b
    Real gap;                 // м: зазор, меньше нуля — перекрытие
    bool isPressed;           // в точке есть сила
};

// Сила в точке контакта: импульс за единицу времени. Хранится сила, а не импульс, потому что
// отрезки шага бывают разной длины.
struct ContactForce {
    Real normal = 0;
    Vector3 tangent; // доля силы трения пары, мир
    Real twist = 0;  // доля момента трения пары вокруг нормали
};
// Силы по ключу точки — одним массивом, упорядоченным по ключу. Между шагами массив не
// освобождается: очистка оставляет память за ним, и запись следующего шага к куче не обращается
// (у std::map каждая запись была обращением: четверть всех обращений шага).
class ContactForces {
public:
    using Entry = std::pair<ContactId, ContactForce>;
    void clear() {
        m_entries.clear();
        m_ordered = true;
    }
    // Забывает силы всех касаний тела.
    void forgetBody(int body) {
        const auto touches = [&](const Entry& entry) { return entry.first.a == body || entry.first.b == body; };
        m_entries.erase(std::remove_if(m_entries.begin(), m_entries.end(), touches), m_entries.end());
    }
    // Сила точки key. Запись дописывается в конец, а порядок по ключу наводит order() после всех записей: вставка
    // каждой на своё место сдвигала бы остальные, и цена росла бы как квадрат их числа.
    ContactForce& operator[](const ContactId& key) {
        m_ordered = m_ordered && (m_entries.empty() || !(key < m_entries.back().first));
        m_entries.push_back({key, {}});
        return m_entries.back().second;
    }
    // Записи по порядку ключей, равные — в порядке записи (устойчивая
    // сортировка): так их читают find и of.
    void order() {
        if (!m_ordered)
            std::stable_sort(m_entries.begin(), m_entries.end(),
                             [](const Entry& x, const Entry& y) { return x.first < y.first; });
        m_ordered = true;
    }
    // Запись точки key — последняя из записанных с этим ключом — или end().
    const Entry* find(const ContactId& key) const {
        const auto after = std::upper_bound(m_entries.begin(), m_entries.end(), key,
                                            [](const ContactId& k, const Entry& e) { return k < e.first; });
        return after != m_entries.begin() && !((after - 1)->first < key) ? &*(after - 1) : end();
    }
    // Записи всех точек пары тел и частей pair (номер точки в pair не читается), по порядку ключей.
    // Пары спрашивают по порядку, поэтому поиск начинается с hint — конца отрезка прошлой пары (в первый
    // раз begin()); двоичный поиск нужен, только когда следующая по порядку пара записей не оставила.
    Span<Entry> of(const ContactId& pair, const Entry* hint) const {
        const Entry* first = hint;
        if (first == end() || !first->first.samePair(pair))
            first = std::lower_bound(begin(), end(), pair,
                                     [](const Entry& e, const ContactId& k) { return e.first.pairBefore(k); });
        const Entry* last = first;
        while (last != end() && last->first.samePair(pair)) ++last;
        return {first, size_t(last - first)};
    }
    const Entry* begin() const { return m_entries.data(); }
    const Entry* end() const { return m_entries.data() + m_entries.size(); }

private:
    std::vector<Entry> m_entries;
    bool m_ordered = true;
};

} // namespace kp
