// Какие касания складываются в столбики, которые решаются точным блоком (Pillars): высокие и перегруженные.
//
// Тело стоит на том, кто даёт большую часть его опоры; это видно по импульсам прошлого кадра. Такая опора у тела
// одна, поэтому столбики — деревья без общих тел. Точность нужна столбику, который ещё может устоять; тому, кто
// уже падает, хватает проходов. Устоит ли тело со всем, что на нём стоит, решает точка захвата (canStand).
//
// Тот же обход говорит, в каких островах столбик рушится (findFallingIslands): целиком точно их не решают.

#include "Pillars.hpp"
#include "dynamics/Islands.hpp"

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
    bool isFalling = false;                    // падает с опоры, стоит на том, кто падает, или летит
    Float3 massMoment{}, momentum{};           // их Σm(x − x тела), кг·м, и Σmv, кг·м/с

    bool isTall() const { return bodiesAbove + bodiesBelow >= kMinPillarBodies; }
    bool needsBlock() const {
        return supportBody >= 0 && footBody >= 0 && ((isTall() && !isFalling) || isOverloaded);
    }
};

// Столбики кадра. Тела идут сверху вниз: сначала те, кто стоит, потом тот, на ком они стоят.
struct PillarForest {
    StepArray<PillarBody> bodies; // по номерам тел
    StepArray<int> fromTop;       // номера тел столбиков в этом порядке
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
bool canStand(const ContactPlanInput& input, int body, const PillarBody& pillar, const Sole& sole) {
    const Float3 up = input.up;
    const Float3 lever = (1 / pillar.mass) * pillar.massMoment - sole.armFromBody;
    const float height = lever.dot(up);
    const float gravity = -input.list.bodyData[body].linearGain.dot(up) / input.h;
    if (!(height > 0) || !(gravity > 0)) return true; // центр масс не выше подошвы или тяжести нет: падать нечему

    const Float3 supportVelocity = pointVelocity(input.states[pillar.supportBody], sole.armFromSupport);
    const Float3 relativeVelocity = (1 / pillar.mass) * pillar.momentum - supportVelocity;
    const float tippingTime = std::sqrt(4 * height / (3 * gravity));
    const Float3 capture = sole.armFromBody + lever + tippingTime * relativeVelocity;
    Sector sector{up};
    forEachSolePoint(input.list, body, pillar,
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
// Ответ — верхушки столбиков: тела, на которых никто не стоит. С них начинается обход сверху вниз.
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

// Сверху вниз: тело со всем, что на нём, складывается в опору под ним, если устоит. Опора попадает в fromTop,
// когда на ней не осталось необработанных тел; кольцо из опор порядка не имеет и столбиком не станет.
void accumulateFromTop(const ContactPlanInput& input, PillarForest& forest) {
    const ContactList& list = input.list;
    auto& [bodies, fromTop] = forest;
    for (size_t k = 0; k < fromTop.size(); ++k) {
        const int body = fromTop[k];
        const int support = bodies[body].supportBody; // прежняя опора: в fromTop попадёт и если тело не устоит
        PillarBody& top = bodies[body];
        const float mass = 1 / list.bodyData[body].inverseMass;
        top.mass += mass;
        top.momentum = top.momentum + mass * input.states[body].linearVelocity;

        const Sole sole = support < 0 ? Sole{} : soleOf(list, body, top);
        const bool stays = support < 0 || canStand(input, body, top, sole);
        top.isOverloaded = support >= 0 && isOverloaded(list, body, top, input.supportRatio);
        top.isFalling = !stays;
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
        if (--low.standingOnIt == 0) fromTop.push_back(support);
    }
}

// Острова, которым есть на чём держаться: касание с телом без массы или сочленение; отмечены по ключам.
StepArray<char> findHeldIslands(const ContactPlanInput& input) {
    StepArray<char> held(input.list.bodyData.size(), 0);
    for (const ContactEdge& edge : input.list.edges)
        if (edge.isActive() && !(edge.isActiveA && edge.isActiveB)) held[input.islands.of(edge)] = 1;
    for (const Joint& joint : input.joints)
        if (joint.holds()) held[input.islands.of(joint.a)] = held[input.islands.of(joint.b)] = 1;
    return held;
}

// Снизу вверх: сколько тел в столбике ниже, какое тело его основание и падает ли тело вместе с тем, на чём стоит.
void passUpFromFoot(const ContactPlanInput& input, PillarForest& forest) {
    const StepArray<char> held = findHeldIslands(input);
    for (size_t k = forest.fromTop.size(); k-- > 0;) {
        const int body = forest.fromTop[k];
        PillarBody& each = forest.bodies[body];
        each.isFalling |= !held[input.islands.of(body)]; // весь остров летит
        each.bodiesBelow = 1;
        if (!isDynamicBody(input.list, each.supportBody)) continue;

        const PillarBody& low = forest.bodies[each.supportBody];
        each.bodiesBelow += low.bodiesBelow;
        each.footBody = low.footBody;
        each.isFalling |= low.isFalling;
    }
}

// exact — касания, которые и так решаются точно: столбики складываются из остальных. Без тяжести столбиков нет.
PillarForest findPillars(const ContactPlanInput& input, const StepArray<int>& exact, const StageRunner& runner) {
    if (!(input.up.dot(input.up) > 0)) return {};
    PillarForest forest;
    forest.bodies = findSupports(input.list, liftOfEachContact(input.list, exact, input.up, runner), exact);
    forest.fromTop = findTops(input.list, forest.bodies);
    accumulateFromTop(input, forest);
    passUpFromFoot(input, forest);
    return forest;
}

} // namespace

StepArray<char> findFallingIslands(const ContactPlanInput& input, const StageRunner& runner) {
    const PillarForest forest = findPillars(input, {}, runner);
    StepArray<char> falling(input.list.bodyData.size(), 0);
    for (const int body : forest.fromTop) falling[input.islands.of(body)] |= forest.bodies[body].isFalling;
    return falling;
}

StepArray<int> planPillars(const ContactPlanInput& input, const StepArray<int>& exact, const StageRunner& runner) {
    const ContactList& list = input.list;
    const StepArray<PillarBody> bodies = findPillars(input, exact, runner).bodies;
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
