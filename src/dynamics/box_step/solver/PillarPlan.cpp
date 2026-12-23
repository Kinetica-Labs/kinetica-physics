// Какие касания — столбики. Тело стоит на том, кто даёт большую часть его опоры; это видно по импульсам прошлого кадра. Такая опора у тела одна,
// поэтому столбики — деревья без общих тел. Точность нужна столбику, который ещё может устоять; тому, кто уже падает, хватает проходов.

#include "Pillars.h"

#include <algorithm>
#include <cmath>

namespace kp::boxstep {
namespace {

constexpr int kPillar = 8;            // тел друг на друге: качание столбика ниже гасят и проходы
constexpr float kSole = 0.7f;         // доля опоры тела, которую даёт одно тело: оно стоит на нём
constexpr float kSteep = 0.70710678f; // cos 45°: дальше от вертикали нормаль — не опора

// Толчок касания вверх, Н·с за подшаг: плюс — телу b, минус — телу a; steep — касание опорное.
struct Lift {
    float push = 0;
    bool steep = false;
};

// Тело в столбике.
struct Stand {
    float push = 0, most = 0; // вверх его толкают все опоры и главная, Н·с за подшаг
    int under = -1, by = -1;  // тело, на котором оно стоит, и первое касание с ним
    int foot = -1;            // нижнее тело столбика; −1 — столбик не стоит
    int carried = 0;          // тел, которые стоят прямо на нём
    int above = 0, below = 0; // тел столбика над ним и под ним, вместе с ним
    float mass = 0;           // его и всех, кто на нём стоит, кг
    F3 moment{}, momentum{};  // их Σm(x − x тела), кг·м, и Σmv, кг·м/с
    bool tall() const { return under >= 0 && foot >= 0 && above + below >= kPillar; }
};

// Касания пары тел идут подряд: act(первое, за последним) — у каждой пары, которую решают проходы.
template<class Act> void eachPair(const EdgeArray& edges, const StepArray<int>& exact, const Act& act)
{
    for (size_t c = 0, end = 0; c < edges.size(); c = end) {
        for (end = c + 1; end < edges.size() && edges[end].a == edges[c].a && edges[end].b == edges[c].b;) ++end;
        if (edges[c].solved() && (exact.empty() || exact[c] < 0)) act(c, end);
    }
}

// Касания после поиска — в кэшах разных ядер, поэтому и читают их потоки.
StepArray<Lift> liftsOf(const PairList& list, const StepArray<int>& exact, F3 up, const ColorPass& round)
{
    StepArray<Lift> lifts(list.edges.size());
    round.run(FrameStage::lifts, lifts.size(), kParallelContacts, 64, [&](size_t begin, size_t end) {
        for (size_t c = begin; c < end; ++c) {
            if (!list.edges[c].pressed || (!exact.empty() && exact[c] >= 0)) continue;
            const Contact& contact = list.contacts[c];
            const float rise = contact.normal.dot(up);
            for (int k = 0; k < contact.count; ++k) lifts[c].push += contact.load.normal[size_t(k)] * rise;
            lifts[c].steep = std::abs(rise) > kSteep;
        }
    });
    return lifts;
}

StepArray<Stand> findSupports(const PairList& list, const StepArray<Lift>& lifts, const StepArray<int>& exact)
{
    StepArray<Stand> stands(list.data.size());
    eachPair(list.edges, exact, [&](size_t begin, size_t end) {
        const ContactEdge& edge = list.edges[begin];
        Lift all;
        for (size_t c = begin; c < end; ++c) all.push += lifts[c].push, all.steep |= lifts[c].steep;
        const int upper = all.push > 0 ? edge.b : edge.a, lower = all.push > 0 ? edge.a : edge.b;
        if (all.push == 0 || !list.data[size_t(upper)].dynamic) return;
        Stand& on = stands[size_t(upper)];
        const float push = std::abs(all.push);
        on.push += push;
        if (all.steep && push > on.most) on.most = push, on.under = edge.bounces ? -1 : lower, on.by = int(begin); // отскок умеют только проходы
    });
    return stands;
}

// Середина подошвы: плечи от тела и от его опоры.
struct Sole {
    F3 arm{}, support{};
};

// Точки, на которых body стоит на своей опоре: act(плечо от него, плечо от опоры).
template<class Act> void eachArm(const PairList& list, int body, const Stand& stand, const Act& act)
{
    const ContactEdge& first = list.edges[size_t(stand.by)];
    for (size_t c = size_t(stand.by); c < list.edges.size() && list.edges[c].a == first.a && list.edges[c].b == first.b; ++c)
        for (int k = 0; k < list.contacts[c].count; ++k) {
            const PointInput<float>& point = list.contacts[c].points[size_t(k)];
            if (body == first.b) act(point.b, point.a);
            else act(point.a, point.b);
        }
}

Sole soleOf(const PairList& list, int body, const Stand& stand)
{
    Sole sum;
    float count = 0;
    eachArm(list, body, stand, [&](F3 arm, F3 support) { sum = {sum.arm + arm, sum.support + support}, ++count; });
    return {(1 / count) * sum.arm, (1 / count) * sum.support};
}

// Угол, под которым из точки видны другие, — от right к left, ⟂ up. Дошёл до развёрнутого — точка внутри их оболочки.
struct View {
    F3 up, left{}, right{};
    bool any = false, inside = false;

    void add(F3 to)
    {
        if (!any) left = right = to, any = true;
        const float past = up.dot(left.cross(to)), before = up.dot(right.cross(to));
        if (past > 0 && before > 0) left = to;
        else if (past < 0 && before < 0) right = to;
        else inside |= past > before; // за обоими краями
    }
};

// Устоит ли тело со всем, что на нём стоит: внутри ли подошвы точка захвата (Hof 2005, Pratt 2006) — центр масс и путь его скорости за
// √(4h/3g), постоянную времени опрокидывания стержня. Снаружи столбик падает, и удержать его могут только соседи.
bool canStand(const PairList& list, const StepArray<BodyState>& states, int body, const Stand& stand, const Sole& sole, F3 up, float h)
{
    const F3 lever = (1 / stand.mass) * stand.moment - sole.arm;
    const float height = lever.dot(up), gravity = -list.data[size_t(body)].dv.dot(up) / h;
    if (!(height > 0) || !(gravity > 0)) return true;
    const BodyState& low = states[size_t(stand.under)];
    const F3 capture = sole.arm + lever + std::sqrt(4 * height / (3 * gravity)) * ((1 / stand.mass) * stand.momentum - (low.v + low.w.cross(sole.support)));
    View view{up};
    eachArm(list, body, stand, [&](F3 arm, F3) { view.add(arm - capture - (arm - capture).dot(up) * up); });
    return view.inside;
}

// Сверху вниз — что на теле стоит и устоит ли оно само; снизу вверх — сколько тел ниже и стоит ли низ. Кольцо из опор порядка не имеет и
// столбиком не станет.
void measure(const PairList& list, const StepArray<BodyState>& states, F3 up, float h, StepArray<Stand>& stands)
{
    const auto dynamic = [&](int body) { return body >= 0 && list.data[size_t(body)].dynamic; };
    StepArray<int> order;
    for (Stand& each : stands) {
        if (each.most < kSole * each.push) each.under = -1;
        if (dynamic(each.under)) ++stands[size_t(each.under)].carried;
    }
    for (size_t b = 0; b < stands.size(); ++b)
        if (stands[b].push > 0 && !stands[b].carried) order.push_back(int(b));
    for (size_t k = 0; k < order.size(); ++k) {
        const int body = order[k], under = stands[size_t(body)].under;
        Stand& top = stands[size_t(body)];
        const float mass = 1 / list.data[size_t(body)].invMass;
        top.mass += mass, top.momentum = top.momentum + mass * states[size_t(body)].v;
        const Sole sole = under < 0 ? Sole{} : soleOf(list, body, top);
        const bool stays = under < 0 || canStand(list, states, body, top, sole, up, h);
        if (stays) top.foot = body;
        else top.under = -1;
        if (!dynamic(under)) continue;
        Stand& low = stands[size_t(under)];
        if (stays) {
            low.mass += top.mass, low.momentum = low.momentum + top.momentum, low.moment = low.moment + top.moment + top.mass * (sole.support - sole.arm);
            low.above = std::max(low.above, top.above + 1);
        }
        if (--low.carried == 0) order.push_back(under);
    }
    for (size_t k = order.size(); k-- > 0;) {
        Stand& each = stands[size_t(order[k])];
        const Stand* low = dynamic(each.under) ? &stands[size_t(each.under)] : nullptr;
        each.below = 1 + (low ? low->below : 0);
        if (low) each.foot = low->foot;
    }
}

} // namespace

StepArray<int> planPillars(const PairList& list, const StepArray<BodyState>& states, const StepArray<int>& exact, F3 up, float h, const ColorPass& round)
{
    if (!(up.dot(up) > 0)) return {};
    StepArray<Stand> stands = findSupports(list, liftsOf(list, exact, up, round), exact);
    measure(list, states, up, h, stands);
    if (std::none_of(stands.begin(), stands.end(), [](const Stand& each) { return each.tall(); })) return {};
    StepArray<int> keys(list.edges.size(), -1);
    eachPair(list.edges, exact, [&](size_t begin, size_t end) {
        const int a = list.edges[begin].a, b = list.edges[begin].b;
        const Stand &onA = stands[size_t(a)], &onB = stands[size_t(b)];
        const int foot = onB.under == a && onB.tall() ? onB.foot : onA.under == b && onA.tall() ? onA.foot : -1;
        std::fill(keys.begin() + long(begin), keys.begin() + long(end), foot);
    });
    return keys;
}

} // namespace kp::boxstep
