#include "../SupportGraph.h"
#include <dynamics/time_stepping/IslandNormals.h>

namespace kp {
namespace {

// На сколько скорость сближения точки отстаёт от цели, м/с. u — скорость сближения со знаком вдоль нормали A → B;
// за h разрешено закрыть положительный зазор. Отставание мельче полосы контакта оставляем основному решателю.
Real supportExcess(const SoftContact& contact, size_t point, const StepArray<SolverBody>& states, Real h) {
    const auto row = contact.normalRow(point);
    const auto& a = states[row.a];
    const auto& b = states[row.b];
    const Real u = row.normal.dot(b.v + b.w.cross(row.rB) - a.v - a.w.cross(row.rA));
    return -std::max(row.gap, Real(0)) / h - u;
}
bool lags(Real excess, Real h) { return excess * h > kContactDistance; }

constexpr Real kArmSlack = Real(1e-6); // м: запас плеча на округление

// Сумма модулей координат: не меньше длины вектора.
Real span(Vector3 v) { return abs(v.x) + abs(v.y) + abs(v.z); }

// Движение тела в оценке сверху: скорость центра, м/с, и точки на метр плеча, 1/с; уход центра с начала шага, м, и хорда
// поворота с начала шага на метр плеча, 2 |vec q|.
struct Drift {
    Real speed, spin, shift, chord;
};

// Может ли точка контакта отставать (lags): верхняя граница скорости сближения его точек против полосы контакта.
// Точка тела с плечом r идёт не быстрее |v| + |ω| |r|, поэтому |u| <= |v_a| + |ω_a| |r_a| + |v_b| + |ω_b| |r_b|, а отставание
// не больше |u|: зазор его только уменьшает. Плечо точки контакта многогранников, созданного в позах начала шага, —
// r_a = Q_a c_a + t d, t из [0, 1] (SoftContact::follow): |Q_a c_a| = |c_a| <= armA, d — расхождение точек двух тел с начала
// шага, |d| <= |сдвиг a| + |сдвиг b| + χ_a |c_a| + χ_b |c_b|. Запас вдвое против полосы покрывает округление.
bool mayLag(const IslandNormals::Reach& at, const StepArray<Drift>& drift, Real h) {
    const Drift &a = drift[size_t(at.a)], &b = drift[size_t(at.b)];
    const Real apart = kArmSlack + a.shift + b.shift + a.chord * at.armA + b.chord * at.armB;
    const Real fastest = a.speed + a.spin * (at.armA + apart) + b.speed + b.spin * (at.armB + apart);
    return !(at.armA >= 0 && fastest * h <= kContactDistance / 2); // нечисло в скоростях — проверка по точкам
}

void projectSupport(SoftContact& contact, size_t point, StepArray<SolverBody>& states, Real h) {
    const Real excess = supportExcess(contact, point, states, h);
    if (!lags(excess, h)) return;
    const auto row = contact.normalRow(point);
    const Real response = SolverBody::inverseMassAlong(states[row.a], states[row.b], row.rA, row.rB, row.normal);
    if (response > 0) contact.setNormalImpulse(states, point, row.impulse + excess / response); // Н·с, обеим сторонам
}
} // namespace

IslandNormals::Reach IslandNormals::Reach::of(const ContactPair& pair, Vector3 centreA, Vector3 centreB) {
    Reach reach{pair.a, pair.b, kArmSlack, kArmSlack};
    if (pair.manifold.roundA != 0 || pair.manifold.roundB != 0) return {pair.a, pair.b, -1, -1};
    for (int k = 0; k < pair.manifold.count; ++k) {
        const Vector3 at = Real(0.5) * (pair.manifold.points[size_t(k)].onA + pair.manifold.points[size_t(k)].onB); // как SoftContact::takePoints
        reach.armA = std::max(reach.armA, span(at - centreA) + kArmSlack), reach.armB = std::max(reach.armB, span(at - centreB) + kArmSlack);
    }
    return reach;
}

void IslandNormals::solveSupports(StepArray<SoftContact>& contacts, const StepArray<Reach>& reach, const std::vector<Body>& bodies,
                                 StepArray<SolverBody>& states, Vector3 gravity, Real h) const {
    if (!m_hasLayers) return;
    const StepMemory::Scope scratch;
    StepArray<Drift> drift(states.size());
    for (size_t i = 0; i < states.size(); ++i) {
        const Quaternion& q = states[i].turned;
        drift[i] = {span(states[i].v), span(states[i].w), span(states[i].moved), 2 * span({q.x, q.y, q.z})};
    }
    // Проход меняет скорости только в точках, отстающих от цели. Пока таких нет, он пуст, а граф опор строился бы зря:
    // в стоящей пирамиде из 1 015 кубов это была седьмая часть кадра (С1, 2026-12-03). Точки контакта обходятся, только если
    // его тела движутся так, что отстать точка может (mayLag): обход точек всех контактов стоил 3–4 % кадра пирамиды из 385 кубов.
    const auto lagging = [&](size_t i) {
        if (m_methods[i] != Method::Layered || (i < reach.size() && !mayLag(reach[i], drift, h))) return false;
        for (size_t k = 0; k < contacts[i].pointCount(); ++k)
            if (lags(supportExcess(contacts[i], k, states, h), h)) return true;
        return false;
    };
    bool needed = false;
    for (size_t i = 0; i < contacts.size() && !needed; ++i) needed = lagging(i);
    if (!needed) return;
    const auto collect = [&](SupportGraph& graph) {
        for (size_t i = 0; i < contacts.size(); ++i) {
            if (m_methods[i] != Method::Layered) continue;
            const SoftContact& c = contacts[i];
            for (size_t k = 0; k < c.pointCount(); ++k) {
                const auto row = c.normalRow(k);
                if (row.gap <= kContactDistance) {
                    graph.add(i, row.a, row.b, row.normal);
                    break;
                }
            }
        }
    };
    sweepSupports(bodies, gravity, collect, [&](size_t i, bool reverse) {
        SoftContact& c = contacts[i];
        const size_t count = c.pointCount();
        for (size_t k = 0; k < count; ++k) projectSupport(c, reverse ? count - 1 - k : k, states, h);
    });
}

} // namespace kp
