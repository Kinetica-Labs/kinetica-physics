#pragma once
// Точка — кандидат в контакт, и порядок, в каком точки получает решатель.

#include <math/SmallVector.h>
#include <math/Vector3.h>

#include <algorithm>
#include <cstdint>
#include <limits>

namespace kp {

// Вершина обрезаемого многоугольника.
struct ContactCandidate {
    Vector3 point;       // на грани, которую обрезают
    Real separation;  // расстояние до плоскости опорной грани
    std::uint32_t id;

    // Те же точки в порядке orderCandidates.
    static SmallVector<ContactCandidate, 16> ordered(const SmallVector<ContactCandidate, 16>& points, Real touching);
};

// Вершины обрезаемой грани и точки-кандидаты одной пары тел.
using ContactCandidates = SmallVector<ContactCandidate, 16>;

// Точки, чьи глубины отличаются меньше чем на это, считаются одинаково глубокими. У плоского
// контакта все глубины равны с точностью до округления, и без запаса «самую глубокую» выбирал
// бы шум — каждый шаг другую.
constexpr Real kEqualDepth = Real(1e-7); // м

// Точки в порядке, в каком их получает решатель: сначала опора — точки, которые уже касаются
// (зазор не больше touching или такой же, как у самой глубокой), в порядке построения; за ними
// остальные по возрастанию зазора — они коснутся следующими, и поиск времени удара обязан о них
// знать. Ни одна точка не отбрасывается. Порядок зависит только от самих чисел. count точек points — в out (другой массив).
inline void orderCandidates(const ContactCandidate* points, int count, Real touching, ContactCandidate* out) {
    Real deepest = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < count; ++i) deepest = std::min(deepest, points[i].separation);
    const Real supportLevel = std::max(deepest + kEqualDepth, touching);
    int placed = 0;
    for (int i = 0; i < count; ++i)
        if (points[i].separation <= supportLevel) out[placed++] = points[i];
    const int support = placed;
    for (int i = 0; i < count; ++i)
        if (!(points[i].separation <= supportLevel)) out[placed++] = points[i];
    // Устойчивая сортировка вставками: порядок равных сохраняется, как у std::stable_sort, а к куче она не обращается.
    for (int i = support + 1; i < count; ++i)
        for (int k = i; k > support && out[k].separation < out[k - 1].separation; --k) {
            const ContactCandidate later = out[k];
            out[k] = out[k - 1], out[k - 1] = later;
        }
}

} // namespace kp
