// Проход по опорам для случая, который проходы по касаниям решают плохо: тяжёлое тело стоит на лёгком (shock
// propagation, Guendelman, Bridson, Fedkiw 2003). Опора касания — тело, толкающее другое вверх: нормаль
// отклонена от вертикали меньше чем на 45°. Нагрузка тела — его масса плюс доли нагрузок тех, кто на нём
// стоит. Касание идёт в проход, если нагрузка верхнего тела не меньше ratio масс более лёгкого тела пары.
// При ratio = 50, как по умолчанию (settings.supportRatio), тонна на килограммовых кубах проходит, а столбик из
// 20 одинаковых кубов (нагрузка до 20 масс) и висящая цепь — нет. Граф опор строится, только если в кадре
// касаются подвижные тела с отношением масс не меньше ratio.

#include "HeavyOnLight.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr float kSupportSlope = 0.70710678f; // cos 45°

// Граф опор. По касанию: опора и верхнее тело, −1 — касание не опорное. По телу: касания, где оно опора,
// лежат подряд в supportContacts, начиная с номера firstContact (сжатая запись графа, CSR).
struct SupportGraph {
    StepArray<int> lowerBody;
    StepArray<int> upperBody;
    StepArray<int> firstContact;
    StepArray<int> supportContacts;
    StepArray<int> supportCount; // по телу: на скольких опорах оно стоит
};

// Опора пары — нижнее тело. Нормаль идёт от a к b: смотрит вверх — опора a, вниз — b; −1, если нормаль
// отклонена от горизонтали меньше чем на 45°.
int lowerBodyOf(const Contact& contact, Float3 up) {
    const float rise = contact.normal.dot(up);
    if (rise > kSupportSlope) return contact.a();
    if (rise < -kSupportSlope) return contact.b();
    return -1;
}

SupportGraph buildGraph(const ContactList& list, Float3 up) {
    const size_t bodyCount = list.bodyData.size();
    const size_t contactCount = list.contacts.size();
    SupportGraph graph{StepArray<int>(contactCount, -1),
                       StepArray<int>(contactCount, -1),
                       StepArray<int>(bodyCount + 1, 0),
                       {},
                       StepArray<int>(bodyCount, 0)};
    for (size_t i = 0; i < contactCount; ++i) {
        const Contact& contact = list.contacts[i];
        const int lower = lowerBodyOf(contact, up);
        if (lower < 0) continue;
        const int upper = lower == contact.a() ? contact.b() : contact.a();
        if (!(list.bodyData[upper].inverseMass > 0)) continue;
        graph.lowerBody[i] = lower;
        graph.upperBody[i] = upper;
        ++graph.firstContact[lower + 1];
        ++graph.supportCount[upper];
    }
    for (size_t body = 0; body < bodyCount; ++body) graph.firstContact[body + 1] += graph.firstContact[body];
    graph.supportContacts.resize(size_t(graph.firstContact[bodyCount]));
    StepArray<int> next(graph.firstContact.begin(), graph.firstContact.end() - 1);
    for (size_t i = 0; i < contactCount; ++i)
        if (graph.lowerBody[i] >= 0) graph.supportContacts[next[graph.lowerBody[i]]++] = int(i);
    return graph;
}

// Тела в порядке обхода от неподвижных опор вверх по графу, в ширину. depth получает для каждого тела число
// опор до неподвижного тела; у недостижимых остаётся −1.
StepArray<int> orderFromGround(const SupportGraph& graph, const StepArray<BodySolverData>& data,
                               StepArray<int>& depth) {
    StepArray<int> order;
    for (size_t body = 0; body < data.size(); ++body)
        if (!(data[body].inverseMass > 0) && graph.firstContact[body + 1] > graph.firstContact[body]) {
            depth[body] = 0;
            order.push_back(int(body));
        }
    for (size_t index = 0; index < order.size(); ++index) {
        const size_t lower = size_t(order[index]);
        for (int k = graph.firstContact[lower]; k < graph.firstContact[lower + 1]; ++k) {
            const size_t upper = size_t(graph.upperBody[graph.supportContacts[k]]);
            if (depth[upper] >= 0) continue;
            depth[upper] = depth[lower] + 1;
            order.push_back(int(upper));
        }
    }
    return order;
}

// Нагрузка каждого тела, кг: его масса плюс доля нагрузки каждого стоящего на нём, поровну между опорами
// этого тела.
StepArray<float> carriedMasses(const SupportGraph& graph, const StepArray<BodySolverData>& data,
                               const StepArray<int>& order, const StepArray<int>& depth) {
    StepArray<float> masses(data.size(), 0.0f);
    for (size_t index = order.size(); index-- > 0;) {
        const size_t body = size_t(order[index]);
        if (!(data[body].inverseMass > 0)) continue;
        masses[body] = 1 / data[body].inverseMass;
        for (int k = graph.firstContact[body]; k < graph.firstContact[body + 1]; ++k) {
            const size_t upper = size_t(graph.upperBody[graph.supportContacts[k]]);
            if (depth[upper] > depth[body]) masses[body] += masses[upper] / float(graph.supportCount[upper]);
        }
    }
    return masses;
}

// Есть ли касание подвижных тел с отношением масс не меньше ratio. Без него граф не строится: дождь
// одинаковых кубов.
bool hasHeavyOnLight(const ContactList& list, float ratio) {
    return std::any_of(list.edges.begin(), list.edges.end(), [&](const ContactEdge& edge) {
        if (!edge.isActiveA || !edge.isActiveB) return false;
        const float inverseMassA = list.bodyData[edge.a].inverseMass;
        const float inverseMassB = list.bodyData[edge.b].inverseMass;
        return std::max(inverseMassA, inverseMassB) >= ratio * std::min(inverseMassA, inverseMassB);
    });
}

// Гасит скорость сближения верхнего тела с опорой в одной точке, если точка касается и тела сходятся. Опора —
// бесконечной массы: импульс j = −vₙ / (1/m + (r × n)·I⁻¹(r × n)), vₙ — скорость сближения вдоль нормали, r —
// плечо верхнего тела.
void stopApproach(const Contact& contact, const PointInput<float>& point, bool upperIsB, size_t upper,
                  const BodySolverData& body, StepArray<BodyState>& states) {
    if (point.separation > 0) return;
    const BodyState& a = states[contact.a()];
    const BodyState& b = states[contact.b()];
    const Float3 n = contact.normal;
    const float approach = (b.linearVelocity + b.angularVelocity.cross(point.armB) - a.linearVelocity -
                            a.angularVelocity.cross(point.armA))
                               .dot(n);
    if (approach >= 0) return;
    const Float3 armCrossNormal = (upperIsB ? point.armB : point.armA).cross(n);
    const float impulse = (upperIsB ? -approach : approach) /
                          (body.inverseMass + armCrossNormal.dot(body.inverseInertia.apply(armCrossNormal)));
    states[upper].linearVelocity = states[upper].linearVelocity + (body.inverseMass * impulse) * n;
    states[upper].angularVelocity = states[upper].angularVelocity + body.inverseInertia.apply(armCrossNormal * impulse);
}

} // namespace

StepArray<int> planSupports(const ContactList& list, Float3 up, float ratio) {
    StepArray<int> chosen;
    if (!(ratio > 0) || !(up.dot(up) > 0) || !hasHeavyOnLight(list, ratio)) return chosen;
    const StepArray<BodySolverData>& data = list.bodyData;
    const SupportGraph graph = buildGraph(list, up);
    StepArray<int> depth(data.size(), -1);
    const StepArray<int> order = orderFromGround(graph, data, depth);
    const StepArray<float> masses = carriedMasses(graph, data, order, depth);
    for (const int lower : order)
        for (int k = graph.firstContact[lower]; k < graph.firstContact[lower + 1]; ++k) {
            const int contact = graph.supportContacts[k];
            const size_t upper = size_t(graph.upperBody[contact]);
            if (depth[upper] <= depth[lower]) continue;
            const float upperMass = 1 / data[upper].inverseMass;
            const float lowerMass = data[lower].inverseMass > 0 ? 1 / data[lower].inverseMass : upperMass;
            if (masses[upper] >= ratio * std::min(lowerMass, upperMass)) chosen.push_back(contact);
        }
    return chosen;
}

void applySupports(const ContactList& list, const StepArray<int>& supports, StepArray<BodyState>& states, Float3 up) {
    for (const int index : supports) {
        const Contact& contact = list.contacts[index];
        const bool upperIsB = contact.normal.dot(up) > 0;
        const size_t upper = size_t(upperIsB ? contact.b() : contact.a());
        for (size_t i = 0; i < contact.pointCount; ++i)
            stopApproach(contact, contact.points[i], upperIsB, upper, list.bodyData[upper], states);
    }
}

} // namespace kp
