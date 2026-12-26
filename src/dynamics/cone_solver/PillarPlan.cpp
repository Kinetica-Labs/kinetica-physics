// Какие касания складываются в столбики, которые решаются точным блоком (Pillars): высокие и перегруженные.
//
// Тело стоит на том, кто даёт большую часть его опоры; это видно по импульсам прошлого кадра. Такая опора у тела
// одна, поэтому столбики — деревья без общих тел. Точность нужна столбику, который ещё может устоять; тому, кто
// уже падает, хватает проходов. Устоит ли тело со всем, что на нём стоит, решает точка захвата (canStand).

#include "Pillars.hpp"

#include <algorithm>
#include <cmath>

namespace kp {
namespace {

constexpr int kMinPillarBodies = 8;           // тел друг на друге: у более низкого столбика качание гасят и проходы
constexpr float kMainSupportShare = 0.7f;     // доля импульсов вверх от одного тела, с которой тело стоит на нём
constexpr float kSupportCosine = 0.70710678f; // cos 45°: нормаль ближе к вертикали — касание опорное
constexpr size_t kLiftGrain = 64;             // касаний в куске работы потока при подсчёте импульсов

// Импульс касания вверх, Н·с за подшаг: плюс — телу b, минус — телу a.
struct Lift {
    float impulse = 0;
    bool isSupport = false; // нормаль близка к вертикали: касание может держать вес
};

// Тело столбика: на чём оно стоит; суммы — по нему и по всем, кто на нём стоит.
struct PillarBody {
    float upwardImpulse = 0, mainImpulse = 0;  // вверх его толкают все опоры и главная, Н·с за подшаг
    int supportBody = -1, supportContact = -1; // тело, на котором оно стоит, и первое касание с ним
    int footBody = -1;                         // нижнее тело столбика; −1 — столбик не стоит
    int standingOnIt = 0;                      // тел, которые стоят прямо на нём
    int bodiesAbove = 0, bodiesBelow = 0;      // тел в самой длинной цепочке над ним, без него, и под ним, с ним
    float mass = 0;                            // его и всех, кто на нём стоит, кг
    bool isOverloaded = false;                 // эта масса велика рядом с ним самим или с его опорой
    Float3 massMoment{}, momentum{};           // их Σm(x − x тела), кг·м, и Σmv, кг·м/с

    bool isTall() const { return bodiesAbove + bodiesBelow >= kMinPillarBodies; }
    bool needsBlock() const { return supportBody >= 0 && footBody >= 0 && (isTall() || isOverloaded); }
};

// Касание c решает точный решатель: в exact — остров, а не −1.
bool isExact(const StepArray<int>& exact, size_t c) { return !exact.empty() && exact[c] >= 0; }

// Касания пары тел идут подряд: act(первое, за последним) — у каждой пары, которую решают проходы.
template<class Act> void forEachPassPair(const EdgeArray& edges, const StepArray<int>& exact, const Act& act) {
    for (size_t c = 0, end = 0; c < edges.size(); c = end) {
        end = c + 1;
        while (end < edges.size() && edges[end].a == edges[c].a && edges[end].b == edges[c].b) ++end;
        if (edges[c].isActive() && !isExact(exact, c)) act(c, end);
    }
}

// Касания после поиска — в кэшах разных ядер, поэтому и читают их потоки.
StepArray<Lift> liftOfEachContact(const ContactList& list, const StepArray<int>& exact, Float3 up,
                                  const StageRunner& runner) {
    StepArray<Lift> lifts(list.edges.size());
    runner.run(FrameStage::Lifts, lifts.size(), kParallelContacts, kLiftGrain, [&](size_t begin, size_t end) {
        for (size_t c = begin; c < end; ++c) {
            if (!list.edges[c].hadImpulse || isExact(exact, c)) continue;
            const Contact& contact = list.contacts[c];
            const float rise = contact.normal.dot(up);
            for (int k = 0; k < contact.pointCount; ++k) lifts[c].impulse += contact.impulse.normal[k] * rise;
            lifts[c].isSupport = std::abs(rise) > kSupportCosine;
        }
    });
    return lifts;
}

// Опора каждого тела — тот, кто толкает его вверх сильнее всех: по паре тел, чьи касания идут подряд.
StepArray<PillarBody> findSupports(const ContactList& list, const StepArray<Lift>& lifts, const StepArray<int>& exact) {
    StepArray<PillarBody> bodies(list.bodyData.size());
    forEachPassPair(list.edges, exact, [&](size_t begin, size_t end) {
        const ContactEdge& edge = list.edges[begin];
        Lift pair;
        for (size_t c = begin; c < end; ++c) {
            pair.impulse += lifts[c].impulse;
            pair.isSupport |= lifts[c].isSupport;
        }
        const int upper = pair.impulse > 0 ? edge.b : edge.a;
        const int lower = pair.impulse > 0 ? edge.a : edge.b;
        if (pair.impulse == 0 || !list.bodyData[upper].isDynamic) return;

        PillarBody& body = bodies[upper];
        const float impulse = std::abs(pair.impulse);
        body.upwardImpulse += impulse;
        if (pair.isSupport && impulse > body.mainImpulse) {
            body.mainImpulse = impulse;
            body.supportBody = lower;
            body.supportContact = int(begin);
        }
    });
    return bodies;
}

// Середина подошвы: плечи от тела и от его опоры.
struct Sole {
    Float3 armFromBody{}, armFromSupport{};
};

// Точки, на которых body стоит на своей опоре: act(плечо от него, плечо от опоры).
template<class Act> void forEachSolePoint(const ContactList& list, int body, const PillarBody& pillar, const Act& act) {
    const ContactEdge& first = list.edges[pillar.supportContact];
    for (size_t c = size_t(pillar.supportContact);
         c < list.edges.size() && list.edges[c].a == first.a && list.edges[c].b == first.b; ++c) {
        for (int k = 0; k < list.contacts[c].pointCount; ++k) {
            const PointInput<float>& point = list.contacts[c].points[k];
            if (body == first.b)
                act(point.armB, point.armA);
            else
                act(point.armA, point.armB);
        }
    }
}

Sole soleOf(const ContactList& list, int body, const PillarBody& pillar) {
    Sole sum;
    float count = 0;
    forEachSolePoint(list, body, pillar, [&](Float3 arm, Float3 support) {
        sum = {sum.armFromBody + arm, sum.armFromSupport + support};
        ++count;
    });
    return {(1 / count) * sum.armFromBody, (1 / count) * sum.armFromSupport};
}

// Веер направлений из точки на другие точки в плоскости ⟂ up: от right против часовой стрелки, если смотреть
// сверху, до left. Развернулся больше чем на 180° — точка внутри оболочки этих точек.
struct Sector {
    Float3 up, left{}, right{};
    bool hasAny = false, isInside = false;

    void add(Float3 direction) {
        if (!hasAny) {
            left = direction;
            right = direction;
            hasAny = true;
        }
        const float sideOfLeft = up.dot(left.cross(direction)); // плюс — направление левее края
        const float sideOfRight = up.dot(right.cross(direction));
        if (sideOfLeft > 0 && sideOfRight > 0)
            left = direction;
        else if (sideOfLeft < 0 && sideOfRight < 0)
            right = direction;
        else
            isInside |= sideOfLeft > sideOfRight; // направление за обоими краями веера
    }
};

// Устоит ли тело со всем, что на нём стоит: лежит ли точка захвата внутри подошвы (Hof и др. 2005; Pratt и др.
// 2006, capture point). Это центр масс плюс путь его скорости относительно опоры за время опрокидывания:
//   capture = центр масс + tippingTime · relativeVelocity,   tippingTime = √(4 height / 3 gravity),
// постоянная времени стержня высотой 2 height, опрокидывающегося вокруг конца. Снаружи подошвы столбик падает,
// и удержать его могут только соседи.
bool canStand(const ContactList& list, const StepArray<BodyState>& states, int body, const PillarBody& pillar,
              const Sole& sole, Float3 up, float h) {
    const Float3 lever = (1 / pillar.mass) * pillar.massMoment - sole.armFromBody;
    const float height = lever.dot(up);
    const float gravity = -list.bodyData[body].linearGain.dot(up) / h;
    if (!(height > 0) || !(gravity > 0)) return true; // центр масс не выше подошвы или тяжести нет: падать нечему

    const Float3 supportVelocity = pointVelocity(states[pillar.supportBody], sole.armFromSupport);
    const Float3 relativeVelocity = (1 / pillar.mass) * pillar.momentum - supportVelocity;
    const float tippingTime = std::sqrt(4 * height / (3 * gravity));
    const Float3 capture = sole.armFromBody + lever + tippingTime * relativeVelocity;
    Sector sector{up};
    forEachSolePoint(list, body, pillar,
                     [&](Float3 arm, Float3) { sector.add(arm - capture - (arm - capture).dot(up) * up); });
    return sector.isInside;
}

bool isDynamicBody(const ContactList& list, int body) { return body >= 0 && list.bodyData[body].isDynamic; }

// Тело вместе с теми, кто на нём стоит, весит не меньше ratio масс лёгкого тела пары «оно и его опора».
// Кубик в килограмм под тонной: сам он перегружен (1 001 кг на 1 кг), и тонна на нём — тоже (1 000 кг на 1 кг).
bool isOverloaded(const ContactList& list, int body, const PillarBody& pillar, float ratio) {
    if (!(ratio > 0)) return false;
    float inverseMass = list.bodyData[body].inverseMass; // лёгкого тела пары, 1/кг
    if (isDynamicBody(list, pillar.supportBody))
        inverseMass = std::max(inverseMass, list.bodyData[pillar.supportBody].inverseMass);
    return pillar.mass * inverseMass >= ratio;
}

// Тело стоит на главной опоре, если она даёт не меньше kMainSupportShare импульсов вверх, иначе ни на ком.
// Ответ — верхушки столбиков: тела, на которых никто не стоит.
StepArray<int> findTops(const ContactList& list, StepArray<PillarBody>& bodies) {
    for (PillarBody& each : bodies) {
        if (each.mainImpulse < kMainSupportShare * each.upwardImpulse) each.supportBody = -1;
        if (isDynamicBody(list, each.supportBody)) ++bodies[each.supportBody].standingOnIt;
    }
    StepArray<int> tops;
    for (size_t b = 0; b < bodies.size(); ++b)
        if (bodies[b].upwardImpulse > 0 && !bodies[b].standingOnIt) tops.push_back(int(b));
    return tops;
}

// Сверху вниз: тело со всем, что на нём, складывается в опору под ним, если устоит. Опора попадает в order, когда
// на ней не осталось необработанных тел; кольцо из опор порядка не имеет и столбиком не станет.
void accumulateFromTop(const ContactList& list, const StepArray<BodyState>& states, Float3 up, float h, float ratio,
                       StepArray<PillarBody>& bodies, StepArray<int>& order) {
    for (size_t k = 0; k < order.size(); ++k) {
        const int body = order[k];
        const int support = bodies[body].supportBody; // прежняя опора: в order попадёт и если тело не устоит
        PillarBody& top = bodies[body];
        const float mass = 1 / list.bodyData[body].inverseMass;
        top.mass += mass;
        top.momentum = top.momentum + mass * states[body].linearVelocity;

        const Sole sole = support < 0 ? Sole{} : soleOf(list, body, top);
        const bool stays = support < 0 || canStand(list, states, body, top, sole, up, h);
        top.isOverloaded = support >= 0 && isOverloaded(list, body, top, ratio);
        if (stays)
            top.footBody = body;
        else
            top.supportBody = -1;
        if (!isDynamicBody(list, support)) continue;

        PillarBody& low = bodies[support];
        if (stays) {
            low.mass += top.mass;
            low.momentum = low.momentum + top.momentum;
            low.massMoment = low.massMoment + top.massMoment + top.mass * (sole.armFromSupport - sole.armFromBody);
            low.bodiesAbove = std::max(low.bodiesAbove, top.bodiesAbove + 1);
        }
        if (--low.standingOnIt == 0) order.push_back(support);
    }
}

// Снизу вверх: сколько тел в столбике ниже и какое тело его основание.
void countFromBottom(const ContactList& list, StepArray<PillarBody>& bodies, const StepArray<int>& order) {
    for (size_t k = order.size(); k-- > 0;) {
        PillarBody& each = bodies[order[k]];
        const PillarBody* low = isDynamicBody(list, each.supportBody) ? &bodies[each.supportBody] : nullptr;
        each.bodiesBelow = 1 + (low ? low->bodiesBelow : 0);
        if (low) each.footBody = low->footBody;
    }
}

} // namespace

StepArray<int> planPillars(const ContactList& list, const StepArray<BodyState>& states, const StepArray<int>& exact,
                           Float3 up, float h, float supportRatio, const StageRunner& runner) {
    if (!(up.dot(up) > 0)) return {};
    StepArray<PillarBody> bodies = findSupports(list, liftOfEachContact(list, exact, up, runner), exact);
    StepArray<int> order = findTops(list, bodies);
    accumulateFromTop(list, states, up, h, supportRatio, bodies, order);
    countFromBottom(list, bodies, order);
    if (std::none_of(bodies.begin(), bodies.end(), [](const PillarBody& each) { return each.needsBlock(); })) return {};

    StepArray<int> keys(list.edges.size(), -1);
    forEachPassPair(list.edges, exact, [&](size_t begin, size_t end) {
        const int a = list.edges[begin].a;
        const int b = list.edges[begin].b;
        int foot = -1; // нижнее тело столбика, в котором одно из двух тел стоит на другом
        if (bodies[b].supportBody == a && bodies[b].needsBlock())
            foot = bodies[b].footBody;
        else if (bodies[a].supportBody == b && bodies[a].needsBlock())
            foot = bodies[a].footBody;
        std::fill(keys.begin() + long(begin), keys.begin() + long(end), foot);
    });
    return keys;
}

} // namespace kp
