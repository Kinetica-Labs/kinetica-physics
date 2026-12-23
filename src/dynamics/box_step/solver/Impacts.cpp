// Удары упругих тел по очереди до подшагов. Подшаги решают все касания разом: в цепочке шаров покоящиеся шары не
// взведены на отскок и слипаются (маятник Ньютона теряет 40 % энергии). Здесь каждый удар — пара тел, как в точном шаге:
// импульс j = −(1 + e)·vₙ / k на точку, затем сближение соседей пересчитывается, и обход повторяется.

#include "ContactConstraint.h"

namespace kp::boxstep {
namespace {

// Скорость сближения точки, м/с: меньше нуля — тела идут навстречу.
float normalSpeed(const Contact& contact, const PointInput<float>& point, const StepArray<BodyState>& states)
{
    const BodyState &a = states[size_t(contact.a())], &b = states[size_t(contact.b())];
    return ((b.v + b.w.cross(point.b)) - (a.v + a.w.cross(point.a))).dot(contact.normal);
}

// Удар в точке, если тела сойдутся за кадр dt быстрее порога threshold. Возвращает, был ли удар.
bool strike(const PairList& list, const Contact& contact, const PointInput<float>& point, StepArray<BodyState>& states, float dt, float threshold)
{
    const float speed = normalSpeed(contact, point, states);
    if (speed >= -threshold || point.separation + speed * dt > 0) return false;
    const F3 n = contact.normal, leverA = point.a.cross(n), leverB = point.b.cross(n);
    const BodySolverData &a = list.data[size_t(contact.a())], &b = list.data[size_t(contact.b())];
    const float k = a.invMass + b.invMass + leverA.dot(a.inverseInertia.apply(leverA)) + leverB.dot(b.inverseInertia.apply(leverB));
    if (!(k > 0)) return false;
    const float impulse = -(1 + contact.restitution) * speed / k;
    BodyState &stateA = states[size_t(contact.a())], &stateB = states[size_t(contact.b())];
    stateA.v = stateA.v - (impulse * a.invMass) * n, stateA.w = stateA.w - impulse * a.inverseInertia.apply(leverA);
    stateB.v = stateB.v + (impulse * b.invMass) * n, stateB.w = stateB.w + impulse * b.inverseInertia.apply(leverB);
    return true;
}

// Точки упругих касаний по порядку номеров.
template<class List, class Act> void eachElastic(List& list, const Act& act)
{
    for (size_t c = 0; c < list.edges.size(); ++c)
        for (size_t i = 0; list.edges[c].bounces && list.edges[c].solved() && i < list.edges[c].points; ++i) act(list.contacts[c], list.contacts[c].points[i]);
}

// Один обход. Возвращает, был ли хоть один удар.
bool sweep(const PairList& list, StepArray<BodyState>& states, float dt, float threshold)
{
    bool struck = false;
    eachElastic(list, [&](const Contact& contact, const PointInput<float>& point) { struck |= strike(list, contact, point, states, dt, threshold); });
    return struck;
}

} // namespace

void propagateImpacts(const PairList& list, StepArray<BodyState>& states, float dt, float threshold, int sweeps)
{
    for (int s = 0; s < sweeps && sweep(list, states, dt, threshold); ++s) {}
}

void armBounce(PairList& list, const StepArray<BodyState>& states)
{
    eachElastic(list, [&](const Contact& contact, PointInput<float>& point) { point.approach = normalSpeed(contact, point, states); });
}

} // namespace kp::boxstep
