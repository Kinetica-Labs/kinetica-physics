#pragma once
// Память разделённых пар частей: пара, которую поиск доказал далёкой, остаётся далёкой, пока тела не сдвинулись на
// разницу, и заново её проверять (GJK) не нужно. У составных тел из десятков частей почти все пары частей, пересёкшихся
// по брускам, именно такие: в куче чайников 1,8 тысячи пар на поиск против 0,2 тысячи с касанием, и каждая стоила одного
// GJK, а тела за поиск сдвигаются на доли миллиметра.
//
// При записи GJK дал нижнюю границу L расстояния между формами пары (examinePairWithin, separated). Точка x тела лежит в
// p + Q r, где p — центр масс, Q — поворот, |r| <= R — расстояние от центра масс до дальней точки части (Body::boundingRadius
// части). С записи x сместилась на (p − p₀) + (Q − Q₀) r, и |(Q − Q₀) r| <= χ R, где χ = 2 sin(θ/2) — хорда поворота Q Q₀ᵀ.
// Расстояние между точками частей поэтому изменилось не больше чем на |Δp_A − Δp_B| + χ_A R_A + χ_B R_B: общий сдвиг двух тел
// (куча падает вместе) его не меняет. Пока L минус это выше запаса (reach + kContactDistance) с запасом kBeyondMargin GJK,
// пара отвергнута бы и заново. Ответ поиска от этой памяти не зависит; она лишь пропускает доказанное.

#include <body/Body.h>
#include <collision/EntrySearch.h>
#include <collision/narrowphase/GjkCore.h>
#include <math/StepMemory.h>

#include <array>
#include <vector>

namespace kp {

class SeparationMemory {
public:
    using Key = std::array<int, 4>; // тело a, тело b, часть a, часть b
    struct Entry {
        Key key;
        const ConvexShape *shapeA, *shapeB; // другая форма — другая пара
        Real bound;                         // нижняя граница расстояния между формами при записи, м
        Vector3 positionA, positionB;       // центры масс тел при записи
        Quaternion orientationA, orientationB;
        Real radiusA, radiusB;              // R частей
    };
    // Память ведётся, только пока в мире есть составные тела: у простых тел пар мало, а отсев у них — carryAll.
    bool tracking() const { return tracking_; }
    void track(bool compound) {
        tracking_ = compound;
        if (!compound) entries_.clear();
    }
    // Запись пары, если она ещё доказывает «далеко» при запасе farther (метры) — иначе nullptr. a и b — части (Body::part): позы тел
    // они несут сами.
    // at — место, где кончился прошлый поиск этого тела (seekEntry).
    const Entry* holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at = nullptr) const;
    // Запись пары частей a и b, которые GJK при нынешних позах доказал дальше bound.
    static Entry entryOf(const Key& key, const Body& a, const Body& b, Real bound);
    // Записи следующего поиска, по возрастанию ключей.
    void replace(const StepArray<Entry>& entries) { entries_.assign(entries.begin(), entries.end()); }

private:
    bool tracking_ = false;
    std::vector<Entry> entries_;
};

} // namespace kp
