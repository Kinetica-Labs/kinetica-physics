#include "joints/Path.hpp"

#include "math/math_functions.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr int kSteps = 16;             // узлов таблицы на отрезок
constexpr int kProbes = 8;             // проб на отрезок в грубом поиске ближайшей точки
constexpr Real kSettled = Real(1e-14); // шаг метода Ньютона по u, после которого ответ не уточняется

// Зеркальное отражение v в плоскости с нормалью across; нулевая нормаль — без отражения.
Vector3 reflected(Vector3 v, Vector3 across) {
    const Real square = across.dot(across);
    return square > 0 ? v - (2 * across.dot(v) / square) * across : v;
}

// Вектор v поперёк единичной оси, повёрнутый вокруг неё на угол angle.
Vector3 turned(Vector3 v, Vector3 axis, Real angle) {
    const SinCos turn = sinCos(angle);
    return turn.cos * v + turn.sin * axis.cross(v);
}

// Единичный вектор поперёк единичного t: от той оси, вдоль которой t идёт меньше всего.
Vector3 anyAcross(Vector3 t) {
    const Vector3 axis = abs(t.x) <= abs(t.y) && abs(t.x) <= abs(t.z) ? Vector3{1, 0, 0}
                         : abs(t.y) <= abs(t.z)                       ? Vector3{0, 1, 0}
                                                                      : Vector3{0, 0, 1};
    const Vector3 across = axis - axis.dot(t) * t;
    return (1 / across.length()) * across;
}

} // namespace

Path::Path(std::vector<Vector3> through, bool closed)
    : m_through(std::move(through)), m_closed(closed && m_through.size() > 2),
      m_segments(int(m_through.size()) - (m_closed ? 0 : 1)) {
    solveSlopes();
    tabulateLength();
    boundSegments();
    transportNormal();
}

size_t Path::knot(int index) const {
    const int n = int(m_through.size());
    return size_t(m_closed ? ((index % n) + n) % n : index);
}

// Система m_{k−1} + 4 m_k + m_{k+1} = 3 (P_{k+1} − P_{k−1}) с преобладающей
// диагональю: проход Гаусса — Зейделя уменьшает ошибку вчетверо, 64 прохода —
// до округления. Начало — производные сплайна Катмулла — Рома.
void Path::solveSlopes() {
    const int n = int(m_through.size());
    const int last = n - 1;
    const auto point = [&](int k) { return m_through[knot(k)]; };
    const auto ends = [&](int k) { return !m_closed && (k == 0 || k == last); };
    m_slope.resize(m_through.size());
    for (int k = 0; k < n; ++k)
        m_slope[k] = ends(k) ? point(k == 0 ? 1 : last) - point(k == 0 ? 0 : last - 1)
                             : Real(0.5) * (point(k + 1) - point(k - 1));
    for (int pass = 0; pass < 64; ++pass)
        for (int k = 0; k < n; ++k) {
            if (ends(k))
                m_slope[k] = Real(0.5) * (3 * (point(k == 0 ? 1 : last) - point(k == 0 ? 0 : last - 1)) -
                                          m_slope[k == 0 ? 1 : last - 1]);
            else
                m_slope[k] = Real(0.25) *
                             (3 * (point(k + 1) - point(k - 1)) - m_slope[knot(k - 1)] - m_slope[knot(k + 1)]);
        }
}

Real Path::within(Real u) const {
    if (!m_closed) return std::min(std::max(u, Real(0)), span());
    u -= span() * Real(int(u / span()));
    return u < 0 ? u + span() : u;
}

Path::Jet Path::at(Real u) const {
    u = within(u);
    const int segment = std::min(int(u), m_segments - 1); // на конце открытой кривой — последний отрезок, t = 1
    const Real t = u - Real(segment);
    const Vector3 p0 = m_through[knot(segment)];
    const Vector3 p1 = m_through[knot(segment + 1)];
    const Vector3 m0 = m_slope[knot(segment)];
    const Vector3 m1 = m_slope[knot(segment + 1)];
    const Vector3 c = 3 * (p1 - p0) - 2 * m0 - m1;
    const Vector3 d = 2 * (p0 - p1) + m0 + m1;
    return {p0 + t * m0 + (t * t) * c + (t * t * t) * d, m0 + (2 * t) * c + (3 * t * t) * d, 2 * c + (6 * t) * d,
            6 * d};
}

Vector3 Path::point(Real u) const { return at(u).point; }

Vector3 Path::tangent(Real u) const {
    const Vector3 first = at(u).first;
    return (1 / first.length()) * first;
}

// d²P/ds² = (P″ − (P″ · T) T) / |P′|²: вторая производная по длине дуги — часть P″ поперёк касательной.
Vector3 Path::curvature(Real u) const {
    const Jet jet = at(u);
    const Real speed = jet.first.length();
    const Vector3 t = (1 / speed) * jet.first;
    return (1 / (speed * speed)) * (jet.second - jet.second.dot(t) * t);
}

// Длина дуги от from до to — интеграл |P′| по u — по трём узлам Гаусса (точно для многочленов до пятой
// степени; правило Симпсона с теми же тремя вычислениями ошибалось на извилистой кривой до 6e-6 м).
// from и to не дальше шага таблицы.
Real Path::stretch(Real from, Real to) const {
    // √(3/5)
    const Real middle = (from + to) / 2;
    const Real half = (to - from) / 2;
    const Real offset = half * Real(0.77459666924148338);
    return (half / 9) * (5 * at(middle - offset).first.length() + 8 * at(middle).first.length() +
                         5 * at(middle + offset).first.length());
}

void Path::tabulateLength() {
    m_arc.assign(size_t(m_segments * kSteps) + 1, 0);
    for (size_t k = 0; k + 1 < m_arc.size(); ++k)
        m_arc[k + 1] = m_arc[k] + stretch(Real(k) / kSteps, Real(k + 1) / kSteps);
    for (size_t k = 0; k < m_arc.size(); ++k)
        m_largestCurvature = std::max(m_largestCurvature, curvature(Real(k) / kSteps).length());
}

// До узла — по таблице, от узла до u — тем же правилом.
Real Path::length(Real u) const {
    u = within(u);
    const size_t k = std::min(size_t(u * kSteps), m_arc.size() - 2);
    return m_arc[k] + stretch(Real(k) / kSteps, u);
}

// Отрезок сплайна лежит в выпуклой оболочке своих точек Безье P₀, P₀ + m₀/3, P₁ − m₁/3, P₁.
// Шар с центром в середине хорды P₀P₁, достающий до самой далёкой из них, охватывает отрезок.
void Path::boundSegments() {
    for (int s = 0; s < m_segments; ++s) {
        const Vector3 p0 = m_through[knot(s)];
        const Vector3 p1 = m_through[knot(s + 1)];
        const Vector3 center = Real(0.5) * (p0 + p1);
        const Vector3 inner[2] = {p0 + (1 / Real(3)) * m_slope[knot(s)], p1 - (1 / Real(3)) * m_slope[knot(s + 1)]};
        m_balls.push_back({center, std::max((p0 - center).length(),
                                            std::max((inner[0] - center).length(), (inner[1] - center).length()))});
    }
}

// Нормаль переносится вдоль кривой двойным отражением (Wang, Jüttler, Zheng, Liu, «Computation of
// rotation minimizing frames», ACM Trans. Graph. 27, 2008): первое отражение — в плоскости посередине между
// точками from и to, второе совмещает отражённую касательную с касательной в to. Вместе это поворот,
// который переводит касательную в касательную и вокруг неё не крутит.
Vector3 Path::carry(Vector3 normal, Real from, Real to) const {
    const Vector3 chord = at(to).point - at(from).point;
    return reflected(reflected(normal, chord), tangent(to) - reflected(tangent(from), chord));
}

// У замкнутой кривой после круга нормаль повёрнута вокруг касательной на угол −m_turn; узел на длине дуги
// s доворачивается на m_turn · s / L, и нормаль смыкается.
void Path::transportNormal() {
    m_normal.assign(1, anyAcross(tangent(0)));
    for (size_t k = 0; k + 1 < m_arc.size(); ++k)
        m_normal.push_back(carry(m_normal[k], Real(k) / kSteps, Real(k + 1) / kSteps));
    if (!m_closed) return;
    const Vector3 first = m_normal.front();
    const Vector3 last = m_normal.back();
    m_turn = atan2(last.cross(first).dot(tangent(0)), last.dot(first));
    for (size_t k = 0; k < m_normal.size(); ++k)
        m_normal[k] = turned(m_normal[k], tangent(Real(k) / kSteps), m_turn * m_arc[k] / m_arc.back());
}

// От ближайшего узла таблицы — тем же переносом, поэтому между узлами нормаль не интерполируется.
Vector3 Path::normal(Real u) const {
    u = within(u);
    const size_t k = std::min(size_t(u * kSteps), m_normal.size() - 2);
    const Vector3 carried = carry(m_normal[k], Real(k) / kSteps, u);
    if (m_turn == 0) return carried;
    // доля длины кривой от узла до u
    const Real share = (u * kSteps - Real(k)) * (m_arc[k + 1] - m_arc[k]) / m_arc.back();
    return turned(carried, tangent(u), m_turn * share);
}

Vector3 Path::turning(Real u) const {
    const Vector3 t = tangent(u);
    return t.cross(curvature(u)) + (m_turn / length()) * t;
}

// Ω = T × K + τ T, где K = d²P/ds² — кривизна, τ — распределённый остаток поворота. С v = |P′|:
//   dK/ds = (P‴ − (P‴ · T) T) / v³ − |K|² T − 3 (T · P″ / v²) K,
//   dΩ/ds = T × dK/ds + τ K = (T × P‴) / v³ − 3 (T · P″ / v²) (T × K) + τ K.
Vector3 Path::turningChange(Real u) const {
    const Jet jet = at(u);
    const Real speed = jet.first.length();
    const Vector3 t = (1 / speed) * jet.first;
    const Vector3 bend = curvature(u);
    return (1 / (speed * speed * speed)) * t.cross(jet.third) -
           (3 * t.dot(jet.second) / (speed * speed)) * t.cross(bend) + (m_turn / length()) * bend;
}

// Расстояние до ближайшей из заданных точек — граница сверху. Пробы идут только в отрезки, чей шар
// ближе этой границы: цена поиска — одно расстояние на отрезок и пробы в двух-трёх соседних.
Real Path::closest(Vector3 x) const {
    Real best = 0;
    Real least = (m_through[0] - x).dot(m_through[0] - x);
    for (size_t k = 1; k < m_through.size(); ++k) {
        const Real gap = (m_through[k] - x).dot(m_through[k] - x);
        if (gap < least) {
            least = gap;
            best = Real(k);
        }
    }
    Real reach = sqrt(least);
    for (int s = 0; s < m_segments; ++s) {
        const Real far = m_balls[s].radius + reach;
        if ((m_balls[s].center - x).dot(m_balls[s].center - x) >= far * far) continue;
        for (int probe = 1; probe < kProbes; ++probe) {
            const Real u = Real(s) + Real(probe) / kProbes;
            const Vector3 gap = at(u).point - x;
            if (gap.dot(gap) < least) {
                least = gap.dot(gap);
                best = u;
                reach = sqrt(least);
            }
        }
    }
    return refine(best, x);
}

// Метод Ньютона по условию (P − x) · P′ = 0 от грубого приближения; шаг не длиннее четверти отрезка.
// На конце открытой кривой шаг наружу оставляет u на месте — это тоже ответ.
Real Path::refine(Real u, Vector3 x) const {
    for (int iteration = 0; iteration < 12; ++iteration) {
        const Jet jet = at(u);
        const Real slope = jet.first.dot(jet.first) + (jet.point - x).dot(jet.second);
        if (!(slope > 0)) break; // вогнутость: шаг Ньютона увёл бы от ближайшей точки
        const Real step = std::min(std::max((jet.point - x).dot(jet.first) / slope, Real(-0.25)), Real(0.25));
        const Real next = within(u - step);
        const bool settled = next == u || abs(step) <= kSettled;
        u = next;
        if (settled) break;
    }
    return u;
}

} // namespace kp
