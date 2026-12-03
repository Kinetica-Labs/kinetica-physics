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

void projectSupport(SoftContact& contact, size_t point, StepArray<SolverBody>& states, Real h) {
    const Real excess = supportExcess(contact, point, states, h);
    if (!lags(excess, h)) return;
    const auto row = contact.normalRow(point);
    const Real response = SolverBody::inverseMassAlong(states[row.a], states[row.b], row.rA, row.rB, row.normal);
    if (response > 0) contact.setNormalImpulse(states, point, row.impulse + excess / response); // Н·с, обеим сторонам
}
} // namespace

void IslandNormals::solveSupports(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies,
                                 StepArray<SolverBody>& states, Vector3 gravity, Real h) const {
    if (!hasLayers_) return;
    // Проход меняет скорости только в точках, отстающих от цели. Пока таких нет, он пуст, а граф опор строился бы зря:
    // в стоящей пирамиде из 1 015 кубов это была седьмая часть кадра (С1, 2026-12-03).
    const auto lagging = [&](size_t i) {
        for (size_t k = 0; methods_[i] == Method::Layered && k < contacts[i].pointCount(); ++k)
            if (lags(supportExcess(contacts[i], k, states, h), h)) return true;
        return false;
    };
    bool needed = false;
    for (size_t i = 0; i < contacts.size() && !needed; ++i) needed = lagging(i);
    if (!needed) return;
    const auto collect = [&](SupportGraph& graph) {
        for (size_t i = 0; i < contacts.size(); ++i) {
            if (methods_[i] != Method::Layered) continue;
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
