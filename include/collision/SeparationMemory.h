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
// пара отвергнута бы и заново.
//
// Когда дрейф съел границу, остаётся проверить опорную плоскость записи: GJK выходит по beyond на плоскости с нормалью v (ClosestPoints::axis),
// и пока та же v, пересчитанная в осях A по нынешним позам, по-прежнему разделяет формы дальше запаса, пара далёкая — одна пара опорных
// точек вместо спуска (в Box3D так же, по запомненной оси). Такая запись пишется заново с нынешними позами и новой границей.
// Ответ поиска от этой памяти не зависит; она лишь пропускает доказанное.

#include <body/Body.h>
#include <collision/ContactPair.h>
#include <collision/EntrySearch.h>
#include <collision/narrowphase/GjkCore.h>
#include <math/StepMemory.h>

#include <array>
#include <vector>

namespace kp {

// χ = 2 sin(θ/2) — удвоенная длина векторной части кватерниона поворота now · thenᵀ: на столько метров на метр радиуса сместилась точка.
inline Real rotationChord(const Quaternion& now, const Quaternion& then) {
    const Quaternion turn = now * then.conjugate();
    return 2 * Vector3{turn.x, turn.y, turn.z}.length();
}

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
        Vector3 axis;                       // опорная ось границы в осях A (FarBound::axis); ноль — оси нет
    };
    // Память ведётся, только пока в мире есть составные тела: у простых тел пар мало, а отсев у них — carryAll.
    bool tracking() const { return tracking_; }
    void track(bool compound) {
        tracking_ = compound;
        if (!compound) entries_.clear();
    }
    // Запись пары, если она ещё доказывает «далеко» при запасе farther (метры), иначе nullptr: прежняя запись остаётся доказательством,
    // пока дрейф не съел границу; когда съел — пока запомненная ось ещё разделяет формы (holdsAlong), и тогда запись следующего поиска
    // пишется заново, по нынешним позам, в конец fresh (указатель — на неё; fresh зарезервирован вызывающим по числу пар: указатели не
    // сдвигаются). a и b — части (Body::part): позы тел они несут сами. at — место, где кончился прошлый поиск этого тела (seekEntry).
    // margin, если задан, получает запас доказательства над farther: на сколько ещё могла бы вырасти досягаемость пары.
    const Entry* holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh, Real* margin = nullptr) const;
    const Entry* holding(const Key& key, const Body& a, const Body& b, Real farther, size_t* at, StepArray<Entry>& fresh, Real* margin, Real horizon) const;
    // Записи пары тел a и b — подряд, по ключам (до первой записи, не меньшей пары, и после последней, равной ей).
    std::pair<const Entry*, const Entry*> range(int a, int b) const;
    // Запись пары частей a и b, которые GJK при нынешних позах доказал дальше bound.distance.
    static Entry entryOf(const Key& key, const Body& a, const Body& b, const FarBound& bound);
    // Записи следующего поиска, по возрастанию ключей: указатели на прежние записи памяти и на новые. Каждая копируется один раз, в
    // место под новый состав, которое занимает прежнее.
    void replace(const StepArray<const Entry*>& entries);

private:
    bool tracking_ = false;
    std::vector<Entry> entries_;
    std::vector<Entry> next_; // место под новый состав: между поисками не освобождается
};

} // namespace kp
