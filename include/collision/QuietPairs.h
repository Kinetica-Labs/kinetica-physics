#pragma once
// Память тихих пар составных тел: пара тел, у которой весь поиск не нашёл ни одной живой пары частей, остаётся такой, пока
// запаса далёких пар частей хватает на сдвиг тел, и перебирать её пары частей заново (PairFinder::between) не нужно.
//
// При записи каждая пара частей (p, q) из перечня partPairs была далёкой с запасом m(p, q) = L − (reach + kContactDistance), где L —
// нижняя граница расстояния между её формами (шары, память разделённых пар, GJK), reach — её путь сближения. Запись держит наименьший
// из запасов, slack. Пока тела не сдвинулись, пара тел держится так же, как запись SeparationMemory: расстояние любой пары частей
// изменилось не больше чем на дрейф |Δp_A − Δp_B| + χ_A R_A + χ_B R_B (R — охватывающий радиус тела целиком, Body::boundingRadius), а
// путь сближения — не больше чем до reachUpper, верхней границы пути любой пары частей при нынешних скоростях. Значит, при
//     slack − дрейф − max(0, reachUpper − reach₀) > kBeyondMargin
// каждая пара частей перечня отвергнута бы и заново. Перечень на этот раз считается заново (partPairs), и запись годится, только если
// он вошёл в прежний: пару частей, которой при записи не было, никто не проверял. Пары частей, не попавшие в перечень, поиск и сам
// не проверяет, поэтому запасов отсечённых деревом пар не нужно. Ответ поиска от этой памяти не зависит; она лишь пропускает доказанное.

#include <body/Body.h>
#include <collision/SeparationMemory.h>
#include <math/StepMemory.h>

#include <utility>
#include <vector>

namespace kp {

class QuietPairs {
public:
    using Part = std::pair<int, int>; // номера частей тела a и тела b (Body::part)
    struct Entry {
        int a, b;
        const ConvexShape *shapeA, *shapeB; // другое тело или другие части записи не получат
        const void *partsA, *partsB;
        Real slack;                         // наименьший запас далёких пар частей над reach + kContactDistance при записи, м
        Real reach;                         // наименьший путь сближения этих пар, м
        Vector3 positionA, positionB;       // центры масс тел при записи
        Quaternion orientationA, orientationB;
        Real radiusA, radiusB;              // охватывающие радиусы тел целиком
        size_t first, count;                // перечень пар частей записи — m_pool[first, first + count)
    };
    // Запись следующего состава: сама запись и перечень пар частей, на который она смотрит (в памяти или у вызывающего).
    struct Kept {
        const Entry* entry;
        const Part* parts;
        size_t count;
    };
    void track(bool compound) {
        if (!compound) m_entries.clear(), m_pool.clear();
    }
    size_t size() const { return m_entries.size(); }
    // Запись пары тел i и j, если она есть и относится к этим же телам.
    const Entry* find(int i, int j, const Body& a, const Body& b) const;
    const Part* partsOf(const Entry& entry) const { return m_pool.data() + entry.first; }
    // Держит ли запись пару тел при нынешних позах: reachUpper — верхняя граница пути сближения любой пары их частей.
    static bool holds(const Entry& entry, const Body& a, const Body& b, Real reachUpper);
    static Entry entryOf(int i, int j, const Body& a, const Body& b, Real slack, Real reach);
    // Записи следующего поиска, по возрастанию (a, b); перечни копируются в место под новый состав.
    void replace(const StepArray<Kept>& kept);

private:
    std::vector<Entry> m_entries, m_nextEntries;
    std::vector<Part> m_pool, m_nextPool;
};

} // namespace kp
