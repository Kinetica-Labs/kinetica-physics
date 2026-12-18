// Удары упругих тел по очереди до подшагов. Подшаги решают все касания разом: в цепочке шаров покоящиеся шары не
// взведены на отскок и слипаются (маятник Ньютона теряет 40 % энергии). Здесь каждый удар — пара тел, как в точном шаге:
// импульс j = −(1 + e)·vₙ / k на точку, затем сближение соседей пересчитывается, и обход повторяется.

#include "ContactConstraint.h"

namespace kp::boxstep {
namespace {

struct PointImpact {
    F3 armA, armB;
    float gap;
};

// Скорость сближения точки, м/с: меньше нуля — тела идут навстречу.
float normalSpeed(const ContactConstraint& contact, const PointImpact& point, const StepArray<BodyState>& states)
{
    const BodyState& a = states[contact.a];
    const BodyState& b = states[contact.b];
    return ((b.v + b.w.cross(point.armB)) - (a.v + a.w.cross(point.armA))).dot(contact.patch.normal);
}

// Удар в точке, если тела сойдутся за кадр dt быстрее порога threshold. Возвращает, был ли удар.
bool strike(const ContactConstraint& contact, const PointImpact& point, StepArray<BodyState>& states,
            const StepArray<BodySolverData>& data, float dt, float threshold)
{
    const float speed = normalSpeed(contact, point, states);
    if (speed >= -threshold || point.gap + speed * dt > 0) return false;
    const F3 n = contact.patch.normal;
    const BodySolverData& a = data[contact.a];
    const BodySolverData& b = data[contact.b];
    const F3 leverA = point.armA.cross(n), leverB = point.armB.cross(n);
    const float k = a.invMass + b.invMass + leverA.dot(a.inverseInertia.apply(leverA)) + leverB.dot(b.inverseInertia.apply(leverB));
    if (!(k > 0)) return false;
    const float impulse = -(1 + contact.patch.restitution) * speed / k;
    states[contact.a].v = states[contact.a].v - (impulse * a.invMass) * n;
    states[contact.a].w = states[contact.a].w - impulse * a.inverseInertia.apply(leverA);
    states[contact.b].v = states[contact.b].v + (impulse * b.invMass) * n;
    states[contact.b].w = states[contact.b].w + impulse * b.inverseInertia.apply(leverB);
    return true;
}

// Один обход упругих касаний по порядку номеров. Возвращает, был ли хоть один удар.
bool sweep(PairList& list, StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float dt, float threshold)
{
    bool struck = false;
    for (size_t c = 0; c < list.contacts.size(); ++c) {
        const ContactConstraint& contact = list.contacts[c];
        if (!(contact.patch.restitution > 0)) continue;
        for (int i = 0; i < contact.count; ++i) {
            const PointInput<float> input = contact.point(i);
            struck |= strike(contact, {input.a, input.b, input.separation}, states, data, dt, threshold);
        }
    }
    return struck;
}

} // namespace

void propagateImpacts(PairList& list, StepArray<BodyState>& states, const StepArray<BodySolverData>& data, float dt,
                      float threshold, int sweeps)
{
    bool struck = false;
    for (int s = 0; s < sweeps && sweep(list, states, data, dt, threshold); ++s) struck = true;
    if (!struck) return;
    // Отскок подшагов взводится по сближению до решения: после ударов оно уже другое.
    for (size_t c = 0; c < list.contacts.size(); ++c) {
        ContactConstraint& contact = list.contacts[c];
        if (!(contact.patch.restitution > 0)) continue;
        for (int i = 0; i < contact.count; ++i) {
            const PointInput<float> input = contact.point(i);
            contact.approach[i] = normalSpeed(contact, {input.a, input.b, input.separation}, states);
        }
    }
}

} // namespace kp::boxstep
