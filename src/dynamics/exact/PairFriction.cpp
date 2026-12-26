#include "PairFriction.hpp"

#include "GapDrift.hpp"
#include "memory/StepMemory.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr Real kIdle = ContactRows::kIdle;
constexpr Real kSliding = ContactRows::kSliding;
constexpr int kMaxLimitSteps = 32; // обычно хватает четырёх

// Два единичных вектора, перпендикулярных n и друг другу. Выбор зависит только от n.
void tangents(Vector3 n, Vector3& t1, Vector3& t2) {
    const Vector3 axis = abs(n.x) < Real(0.57) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
    const Vector3 t = n.cross(axis);
    t1 = (1 / t.length()) * t;
    t2 = n.cross(t1);
}

} // namespace

// Обратная к симметричной положительной матрице 3 × 3 — через алгебраические дополнения.
PairFriction::Response PairFriction::inverted(const Response& m) {
    const Real c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const Real c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const Real c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const Real determinant = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    return {{{c00 / determinant, (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / determinant,
              (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / determinant},
             {c01 / determinant, (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / determinant,
              (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / determinant},
             {c02 / determinant, (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / determinant,
              (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / determinant}}};
}

// Трение пары: центр точек касания, матрица отклика и скольжение до действия сил.
PairFriction::Pair PairFriction::frictionOf(const ContactPair& contact, size_t first, size_t last) const {
    Pair pair{};
    pair.first = first;
    pair.last = last;
    pair.a = contact.a;
    pair.b = contact.b;
    pair.normal = contact.manifold.normal;
    tangents(pair.normal, pair.tangent1, pair.tangent2);
    pair.friction = sqrt(m_state.bodies[pair.a].friction * m_state.bodies[pair.b].friction);
    pair.roundA = contact.manifold.roundA;
    pair.roundB = contact.manifold.roundB;
    pair.curved = hasCurvedGap(contact, m_state.bodies);
    // Центр — центр давления касающихся точек; если давление неизвестно — их среднее; если
    // касающихся точек нет — среднее всех точек пары.
    bool anyTouching = false;
    for (size_t i = first; i < last; ++i) anyTouching = anyTouching || m_state.rows[i].touching;
    StepArray<Real> weight(last - first, 0);
    Real total = 0;
    for (size_t i = first; i < last; ++i) {
        if (!m_state.rows[i].touching || !m_state.pressure) continue;
        const auto known = m_state.pressure->find(m_state.rows[i].key);
        if (known != m_state.pressure->end()) total += weight[i - first] = std::max(Real(0), known->second.normal);
    }
    if (total == 0)
        for (size_t i = first; i < last; ++i) total += weight[i - first] = m_state.rows[i].touching == anyTouching;
    for (size_t i = first; i < last; ++i) pair.centre += (weight[i - first] / total) * m_state.rows[i].point;
    for (size_t i = first; i < last; ++i)
        pair.reach += (weight[i - first] / total) * (m_state.rows[i].point - pair.centre).length();

    pair.coupling = frictionResponse(pair, true, true);
    for (size_t k = 0; k < 3; ++k) pair.response[k] = pair.coupling[k][k];
    pair.startSlip = slip(pair);
    pair.drift = {};
    return pair;
}

// Матрица отклика трения пары: K[i][j] — на сколько изменится скольжение i от единичного импульса
// j. Скольжение и импульс — три числа: вдоль двух касательных в центре и вокруг нормали. withA и
// withB задают вклады тел в матрицу отклика.
PairFriction::Response PairFriction::frictionResponse(const Pair& pair, bool withA, bool withB) const {
    Response k{};
    const Vector3 tangent[2] = {pair.tangent1, pair.tangent2};
    const struct {
        int index;
        Real sign;
        bool moving;
    } sides[2] = {{pair.a, -1, withA}, {pair.b, 1, withB}};
    for (const auto& side : sides) {
        const Body& body = m_state.bodies[side.index];
        if (!side.moving || body.hasInfiniteMass()) continue;
        const Vector3 r = pair.centre - body.position;
        for (size_t j = 0; j < 3; ++j) {
            // Отклик тела на единичный импульс j: изменение скорости и угловой скорости.
            const Vector3 linear = j < 2 ? (side.sign * body.mass.inverseMass) * tangent[j] : Vector3{};
            const Vector3 angular = side.sign * body.inverseInertiaTimes(j < 2 ? r.cross(tangent[j]) : pair.normal);
            for (size_t i = 0; i < 2; ++i) k[i][j] += side.sign * tangent[i].dot(linear + angular.cross(r));
            k[2][j] += side.sign * pair.normal.dot(angular);
        }
    }
    if (pair.reach == 0) { // одна точка касания: вращению вокруг нормали трение не мешает
        for (size_t i = 0; i < 3; ++i) k[i][2] = k[2][i] = 0;
        k[2][2] = 1;
    }
    return k;
}

// Скольжение тела b по телу a в центре пары: вдоль двух касательных и вокруг нормали.
PairFriction::Slip PairFriction::slip(const Pair& pair) const {
    const Body& a = m_state.bodies[pair.a];
    const Body& b = m_state.bodies[pair.b];
    const Vector3 relative = pointVelocity(b, pair.centre) - pointVelocity(a, pair.centre);
    return {pair.tangent1.dot(relative), pair.tangent2.dot(relative),
            pair.reach > 0 ? pair.normal.dot(b.angularVelocity() - a.angularVelocity()) : Real(0)};
}

// Импульс трения пары: сила в центре и момент вокруг нормали, с противоположным знаком на два тела.
void PairFriction::applyFriction(const Pair& pair, const Slip& impulse, bool toA, bool toB) {
    const Vector3 force = impulse[0] * pair.tangent1 + impulse[1] * pair.tangent2;
    Body& a = m_state.bodies[pair.a];
    Body& b = m_state.bodies[pair.b];
    if (toB && !b.hasInfiniteMass()) {
        applyImpulse(b, force, pair.centre);
        b.angularMomentum += impulse[2] * pair.normal;
    }
    if (toA && !a.hasInfiniteMass()) {
        applyImpulse(a, -force, pair.centre);
        a.angularMomentum += (-impulse[2]) * pair.normal;
    }
}

// Наименьшее ½ xᵀ K x − pullᵀ x в эллипсоиде |(x₀, x₁)|²/limit² + x₂²/twistLimit² <= 1. В долях предела y это
// задача в шаре |y| <= 1: (A + λ I) y = b; λ — методом Ньютона для 1/|y(λ)|, от нуля он идёт к корню с одной
// стороны (J. J. Moré, D. C. Sorensen, SIAM J. Sci. Stat. Comput. 4, 1983).
static PairFriction::Slip withinEllipsoid(const PairFriction::Response& k, const PairFriction::Slip& pull, Real limit,
                                          Real twistLimit) {
    using Slip = PairFriction::Slip;
    using Response = PairFriction::Response;
    const Slip scale = {limit, limit, twistLimit};
    Response a{};
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j) a[i][j] = scale[i] * k[i][j] * scale[j];
    if (twistLimit <= 0) a[2][2] = a[0][0]; // момента нет: y₂ = 0 при любой диагонали
    const auto dot = [](const Slip& u, const Slip& v) { return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]; };
    const auto times = [&](const Response& m, const Slip& v) { return Slip{dot(m[0], v), dot(m[1], v), dot(m[2], v)}; };
    const Slip b = {scale[0] * pull[0], scale[1] * pull[1], scale[2] * pull[2]};
    Response inverse = PairFriction::inverted(a);
    Slip y = times(inverse, b);
    Real size = sqrt(dot(y, y));
    for (int step = 0; step < kMaxLimitSteps && size > 1 + 4 * kEpsilon; ++step) {
        const Real push = size * size * (size - 1) / dot(y, times(inverse, y));
        for (size_t i = 0; i < 3; ++i) a[i][i] += push;
        inverse = PairFriction::inverted(a);
        y = times(inverse, b);
        size = sqrt(dot(y, y));
    }
    const Real inside = std::max(size, Real(1));
    return {scale[0] * y[0] / inside, scale[1] * y[1] / inside, scale[2] * y[2] / inside};
}

// Корень убывающей функции valueAt на отрезке [low, high]: метод хорд с сохранением знака («Иллинойс»), у застрявшего
// конца значение уменьшается вдвое. Последним valueAt зовётся в найденной точке.
template<class Value> static void searchRoot(Real low, Real high, Real tolerance, const Value& valueAt) {
    constexpr int kMostSteps = 60; // обычно хватает восьми
    Real atLow = valueAt(low);
    if (atLow <= tolerance) return;
    Real atHigh = valueAt(high);
    if (atHigh >= -tolerance) return;
    int lastSide = 0;
    for (int step = 0; step < kMostSteps; ++step) {
        const Real point = (low * atHigh - high * atLow) / (atHigh - atLow);
        const Real value = valueAt(point);
        if (abs(value) <= tolerance || high - low <= tolerance) return;
        const int side = value > 0 ? 1 : -1;
        if (side > 0) {
            low = point;
            atLow = value;
            if (lastSide == side) atHigh /= 2;
        } else {
            high = point;
            atHigh = value;
            if (lastSide == side) atLow /= 2;
        }
        lastSide = side;
    }
}

// Импульс трения x = (сила в центре, момент вокруг нормали), который гасил бы скольжение: решение K x = pull в пределах
// площадки.
//
// Сила и момент расходуют одно и то же трение точек. В долях t и τ своих наибольших они ограничены вместе:
//   (1 + t²)(1 + τ²) <= 2,
// как и у проходов (sequential_impulse/ContactKernel.hpp, frictionImpulse). На этой границе ищется наименьшее
// ½ xᵀ K x − pullᵀ x: остаток скольжения ей перпендикулярен, и работа трения отрицательна.
//
// Как ищется. Фигура — объединение эллипсоидов c (1 + t²) + (1 + τ²) / c <= 2 √2. По неравенству средних каждый лежит
// внутри неё и касается её там, где c² = (1 + τ²) / (1 + t²). Остаётся найти одно число c, при котором ответ в
// эллипсоиде попадает в точку касания; на концах отрезка [1/√2, √2] невязка разных знаков.
//
// Обычный эллипсоид t² + τ² <= 1 (R. D. Howe, M. R. Cutkosky, Int. J. Robotics Research 15, 1996) проще, но квадратную
// площадку держит крепче, чем закон Кулона.
PairFriction::Slip PairFriction::withinLimit(const Response& k, const Slip& pull, Real limit, Real twistLimit) {
    constexpr Real kShapeError = 16 * kEpsilon;
    if (limit <= 0) return {};
    if (twistLimit <= 0) return withinEllipsoid(k, pull, limit, 0);
    const auto squareOf = [](Real value) { return value * value; };
    const auto slideOf = [&](const Slip& x) { return (x[0] * x[0] + x[1] * x[1]) / squareOf(limit); };
    const auto twistOf = [&](const Slip& x) { return squareOf(x[2] / twistLimit); };

    const Response inverse = inverted(k);
    Slip x{};
    for (size_t i = 0; i < 3; ++i) x[i] = inverse[i][0] * pull[0] + inverse[i][1] * pull[1] + inverse[i][2] * pull[2];
    if ((1 + slideOf(x)) * (1 + twistOf(x)) <= 2) return x;

    const Real rootOfTwo = sqrt(Real(2));
    const auto missAt = [&](Real shape) {
        const Real size = std::max(Real(0), 2 * rootOfTwo - shape - 1 / shape);
        x = withinEllipsoid(k, pull, limit * sqrt(size / shape), twistLimit * sqrt(size * shape));
        return sqrt((1 + twistOf(x)) / (1 + slideOf(x))) - shape;
    };
    searchRoot(1 / rootOfTwo, rootOfTwo, kShapeError, missAt); // в x остаётся ответ последнего вызова
    return x;
}

// Импульс трения, который гасит скольжение пары, в пределах
// закона Кулона; возвращает новый накопленный импульс.
PairFriction::Slip PairFriction::frictionImpulse(const Pair& pair, const StepArray<Real>& goal) const {
    // Предел силы — μ Σ λn; предел момента — μ Σ λn rᵢ, где rᵢ — расстояние точки от центра.
    Real load = 0, leverLoad = 0;
    for (size_t i = pair.first; i < pair.last; ++i) {
        if (goal[i] == kIdle) continue;
        load += m_state.sum[i];
        leverLoad += m_state.sum[i] * (m_state.rows[i].point - pair.centre).length();
    }
    const Real limit = pair.friction * load;
    const Real twistLimit = pair.friction * leverLoad;
    const Slip now = slip(pair);
    Slip pull{};
    for (size_t k = 0; k < 3; ++k) {
        pull[k] = -now[k];
        for (size_t j = 0; j < 3; ++j) pull[k] += pair.coupling[k][j] * pair.impulse[j];
    }
    Slip x = withinLimit(pair.coupling, pull, limit, twistLimit);
    // На отрезке трение не толкает пару туда, куда она скользила в его начале. Работа постоянного
    // импульса равна x · (s₀ + s₁) / 2; импульс, гасящий конечное скольжение s₁, против него и
    // направлен, а без этого запрета он мог бы быть направлен вдоль s₀ — когда прочие силы сами
    // разворачивают скольжение, и трение «придерживает» тело, добавляя ему энергию.
    const Slip& start = pair.startSlip;
    const Real speed = pair.squaredSpeed(start);
    const Real power = x[0] * start[0] + x[1] * start[1] + x[2] * start[2];
    if (m_state.holding && speed >= kSliding * kSliding && power > 0) {
        x[0] -= power * start[0] / speed;
        x[1] -= power * start[1] / speed;
        x[2] -= power * pair.reach * pair.reach * start[2] / speed;
    }
    const Real size = sqrt(x[0] * x[0] + x[1] * x[1]);
    if (size > limit) {
        x[0] *= limit / size;
        x[1] *= limit / size;
    }
    x[2] = std::max(-twistLimit, std::min(twistLimit, x[2]));
    return x;
}

Real PairFriction::setImpulse(Pair& pair, const Slip& impulse) {
    const Slip change = {impulse[0] - pair.impulse[0], impulse[1] - pair.impulse[1], impulse[2] - pair.impulse[2]};
    applyFriction(pair, change, true, true);
    pair.impulse = impulse;
    return std::max({abs(change[0]) * pair.response[0], abs(change[1]) * pair.response[1],
                     abs(change[2]) * pair.response[2] * pair.reach});
}

// Трение одной пары тел. Возвращает наибольшую поправку скорости.
Real PairFriction::solveFriction(Pair& pair, const StepArray<Real>& goal) {
    bool active = false;
    for (size_t i = pair.first; i < pair.last; ++i) active = active || goal[i] != kIdle;
    if (!active) return 0;
    return setImpulse(pair, frictionImpulse(pair, goal));
}

Real PairFriction::solveSliding(const System& s, const StepArray<Real>& goal) {
    Real worst = 0;
    const auto rub = [&](size_t p) {
        if (!m_state.stuck[p]) worst = std::max(worst, solveFriction(m_state.pairs[p], goal));
    };
    for (size_t p : s.pairs) rub(p);
    for (size_t p = s.pairs.size(); p-- > 0;) rub(s.pairs[p]);
    return worst;
}

} // namespace kp
