// Решает, какие острова берёт точный решатель (ConeIslands), а какие остаются проходам.
//
// Проходам остаются острова с сочленениями, у которых заперта не только точка, и с числом точек больше
// maxPoints. Из остальных точный решатель берёт, сколько позволяет бюджет работы (IslandStats::work):
//   1. Спокойный остров, который в прошлом кадре не решали проходы, остаётся у точного решателя: одно разложение
//      не дороже проходов. Бурный или вернувшийся от проходов остров стоит десятков разложений.
//   2. Высокий столбик, пока он может устоять, и остров, где касаются тяжёлое и лёгкое, даже бурные, остаются у
//      него, пока их общая работа не больше kLoadedWork: вес до земли проходы не доносят, а лёгкое тело раздвигают
//      в пол. Рушащийся столбик до земли веса уже не несёт, и проходы считают его в несколько раз быстрее.
//   3. Пока работа прочих островов не больше kSmallSceneWork, точными берутся все.
//   4. Иначе бурные остаются проходам, а спокойные возвращаются от самых спокойных: первый — если его работа не
//      больше kLoneReturnWork, остальные — пока работа вернувшихся не больше kReturnWorkPerContact на касание.

#include "ConeIslands.hpp"
#include "Pillars.hpp"
#include "dynamics/Islands.hpp"
#include "joints/TetherJoint.hpp"

#include <algorithm>

namespace kp {
namespace {

// Скорость точек друг относительно друга в прибавках скорости от тяжести за подшаг: ниже — остров спокоен. Мера
// одна и для ухода, и для возврата: проходы сами раскачивают стопку, и при строгой мере остров не вернулся бы.
constexpr float kCalmSpeed = 4;
// Единиц работы: в малой сцене точны все острова, и удар по трём вложенным вёдрам решается точно.
constexpr float kSmallSceneWork = 96;
// Единиц работы: первый вернувшийся остров вправе стоить больше бюджета возврата, иначе большой не вернулся бы.
constexpr float kLoneReturnWork = 1024;
// Единиц работы на касание кадра: бюджет возврата; больше за раз не берётся, чтобы время кадра не скакало.
constexpr float kReturnWorkPerContact = 1 / 32.0f;
// Единиц работы: все острова, вес которых проходы не доносят, вместе — около одного столбика из тысячи тел.
constexpr float kLoadedWork = 2048;
// Тел на одно касание с опорой: остров, где их больше, — столбик, а не куча; до стольких вес доносят и проходы.
constexpr int kTallBodiesPerSupport = 24;
// (м/с)²: нижняя граница квадрата прибавки скорости, чтобы не делить на нуль у тел без тяжести.
constexpr float kLeastGainSquared = 1e-12f;

// Что известно об острове; его ключ — подвижное тело острова с наименьшим номером.
struct IslandStats {
    float fastestSquared = 0; // наибольший квадрат скорости точек друг относительно друга, как у pointSpeedSquared
    int key = 0, contacts = 0, pressedContacts = 0, bodies = 0;
    int bodyToBodyContacts = 0, groundContacts = 0; // касания двух подвижных тел и касания с телами без массы
    bool wasSolvedByPasses = false;                 // в прошлом кадре его решали проходы
    bool hasHeavyOnLight = false;                   // касаются тела, чьи массы разнятся в supportRatio раз и больше

    bool isCalm() const { return fastestSquared <= kCalmSpeed * kCalmSpeed; }
    // Столбик или висящая цепь: колец из касаний нет, а до опоры в среднем больше kTallBodiesPerSupport тел.
    bool isTower() const {
        return bodyToBodyContacts < bodies && bodies >= kTallBodiesPerSupport * std::max(1, groundContacts);
    }
    // Работа одного шага Ньютона: сборка — по давящим касаниям, разложение Холецкого — по телам. У столбика оно не
    // заполняется, а кольца касаний, как у плоской стены, заполняют его: на тело приходится около √тел.
    float work() const { return float(pressedContacts) + float(bodies) * (isTower() ? 1 : rootOf(float(bodies))); }
};

// Квадрат скорости точки k касания c относительно другого тела, в квадратах прибавки от тяжести за подшаг.
float pointSpeedSquared(const ContactList& list, const StepArray<BodyState>& states, size_t c, size_t k) {
    const Contact& contact = list.contacts[c];
    const BodyState& a = states[contact.a()];
    const BodyState& b = states[contact.b()];
    const Float3 gainA = list.bodyData[contact.a()].linearGain;
    const Float3 gainB = list.bodyData[contact.b()].linearGain;
    const float gainSquared = std::max({gainA.dot(gainA), gainB.dot(gainB), kLeastGainSquared});
    const Float3 speed = relativePointVelocity(a, contact.points[k].armA, b, contact.points[k].armB);
    return speed.dot(speed) / gainSquared;
}

// Квадрат скорости, которую привязь даст телу за подшаг, в той же мере. Рывок виден по ней раньше, чем по скоростям
// тел: груда ещё стоит, но за этот кадр её сломают, и точный решатель искал бы равновесие, которого уже нет.
float pullSpeedSquared(const ContactPlanInput& input, const TetherJoint& tether, int body) {
    const BodySolverData& data = input.list.bodyData[body];
    const float pulled = input.h * data.inverseMass * float(tether.tension());
    return pulled * pulled / std::max(data.linearGain.dot(data.linearGain), kLeastGainSquared);
}

// Касаются ли по ребру edge два подвижных тела, одно из которых не меньше чем в ratio раз тяжелее другого.
bool isHeavyOnLight(const ContactList& list, const ContactEdge& edge, float ratio) {
    if (!(ratio > 0) || !edge.isActiveA || !edge.isActiveB) return false;
    const float inverseMassA = list.bodyData[edge.a].inverseMass;
    const float inverseMassB = list.bodyData[edge.b].inverseMass;
    return std::max(inverseMassA, inverseMassB) >= ratio * std::min(inverseMassA, inverseMassB);
}

// keys — ключ острова каждого касания или −1; результат — по ключам.
StepArray<IslandStats> measureIslands(const ContactPlanInput& input, const StepArray<int>& keys) {
    const ContactList& list = input.list;
    StepArray<IslandStats> stats(list.bodyData.size());
    for (size_t c = 0; c < keys.size(); ++c) {
        if (keys[c] < 0) continue;
        IslandStats& island = stats[keys[c]];
        const size_t lastPoint = size_t(list.contacts[c].pointCount - 1);
        for (const size_t k : {size_t(0), lastPoint}) // крайние точки площадки
            island.fastestSquared = std::max(island.fastestSquared, pointSpeedSquared(list, input.states, c, k));
        const ContactEdge& edge = list.edges[c];
        const bool isBodyToBody = edge.isActiveA && edge.isActiveB;
        island.key = keys[c];
        ++island.contacts;
        island.bodyToBodyContacts += isBodyToBody;
        island.groundContacts += !isBodyToBody;
        island.pressedContacts += edge.hadImpulse;
        island.wasSolvedByPasses |= edge.solvedByPasses;
        island.hasHeavyOnLight |= isHeavyOnLight(list, edge, input.supportRatio);
    }
    for (const Joint& joint : input.joints) {
        if (joint.lineLock() != LineLock::pull) continue;
        for (const int body : {joint.a, joint.b}) {
            if (!list.bodyData[body].isDynamic) continue;
            IslandStats& island = stats[input.islands.of(body)];
            const float pullSquared = pullSpeedSquared(input, static_cast<const TetherJoint&>(joint), body);
            island.fastestSquared = std::max(island.fastestSquared, pullSquared);
        }
    }
    for (size_t body = 0; body < list.bodyData.size(); ++body)
        if (list.bodyData[body].isDynamic && input.islands.hasContacts(int(body)))
            ++stats[input.islands.of(int(body))].bodies;
    return stats;
}

// Острова не для точного решателя: с пружинами, привязями и прочими такими сочленениями или больше maxPoints точек.
// Отмечены по ключам.
StepArray<char> findPassOnlyIslands(const ContactList& list, const JointSet& joints,
                                    const StepArray<PointLockRow>& jointRows, const Islands& islands,
                                    size_t maxPoints) {
    StepArray<char> passOnly(list.bodyData.size(), 0);
    StepArray<unsigned> points(list.bodyData.size(), 0);
    for (const ContactEdge& edge : list.edges) {
        if (!edge.isActive()) continue;
        const size_t island = size_t(islands.of(edge));
        points[island] += edge.pointCount;
        passOnly[island] |= points[island] > maxPoints;
    }
    for (const Joint& joint : joints) {
        if (!joint.holds() || joint.pointLock() || isSolvedByLines(joint)) continue;
        passOnly[islands.of(joint.a)] = 1;
        passOnly[islands.of(joint.b)] = 1;
    }
    for (const PointLockRow& row : jointRows) // касания этой цепочки не сомкнутся
        if (row.isInLinkage) passOnly[islands.of(row.isDynamicA ? row.a : row.b)] = 1;
    return passOnly;
}

// Ключ острова каждого касания или −1: касания нет в решении или остров решают только проходы.
StepArray<int> keyOfEachContact(const EdgeArray& edges, const Islands& islands, const StepArray<char>& passOnly) {
    StepArray<int> keys(edges.size());
    for (size_t c = 0; c < keys.size(); ++c)
        keys[c] = edges[c].isActive() && !passOnly[islands.of(edges[c])] ? islands.of(edges[c]) : -1;
    return keys;
}

// Правила 1–4 из начала файла: отдаёт проходам острова, на которые не хватило бюджета.
void limitByBudget(const ContactPlanInput& input, StepArray<IslandStats> islands, const StageRunner& runner,
                   StepArray<char>& passOnly) {
    StepArray<char> falling; // ищутся, только если в кадре есть бурный столбик
    const auto isStandingTower = [&](const IslandStats& island) {
        if (!island.isTower()) return false;
        if (falling.empty()) falling = findFallingIslands(input, runner);
        return !falling[island.key];
    };
    float loadedWork = 0;
    // Решено без торга: не остров, уже у проходов или остаётся у точного решателя по правилу 1 или 2.
    const auto isSettled = [&](const IslandStats& island) {
        if (!island.contacts || passOnly[island.key] || (!island.wasSolvedByPasses && island.isCalm())) return true;
        const bool isLoaded = island.hasHeavyOnLight || isStandingTower(island);
        const bool fits = isLoaded && loadedWork + island.work() <= kLoadedWork;
        loadedWork += fits ? island.work() : 0;
        return fits;
    };
    islands.erase(std::remove_if(islands.begin(), islands.end(), isSettled), islands.end());

    float asked = 0;
    for (const IslandStats& island : islands) asked += island.work();
    if (asked <= kSmallSceneWork) return;

    std::sort(islands.begin(), islands.end(), [](const IslandStats& a, const IslandStats& b) {
        return std::pair(a.fastestSquared, a.key) < std::pair(b.fastestSquared, b.key);
    });
    const float budget = kReturnWorkPerContact * float(input.list.edges.size());
    float spent = 0;
    for (const IslandStats& island : islands) {
        const float work = island.work();
        if (island.isCalm() && (spent + work <= budget || (spent == 0 && work <= kLoneReturnWork)))
            spent += work;
        else
            passOnly[island.key] = 1;
    }
}

} // namespace

StepArray<int> planConeIslands(const ContactPlanInput& input, StepArray<PointLockRow>& jointRows, size_t maxPoints,
                               const StageRunner& runner) {
    const ContactList& list = input.list;
    const Islands& islands = input.islands;
    StepArray<char> passOnly = findPassOnlyIslands(list, input.joints, jointRows, islands, maxPoints);
    StepArray<int> keys = keyOfEachContact(list.edges, islands, passOnly);
    limitByBudget(input, measureIslands(input, keys), runner, passOnly);

    bool anyExact = false; // острова, отданные проходам, уходят из ответа
    for (int& key : keys) {
        if (key >= 0 && passOnly[key]) key = -1;
        anyExact |= key >= 0;
    }
    for (PointLockRow& row : jointRows) {
        const int island = islands.of(row.isDynamicA ? row.a : row.b);
        if (!row.isLine || passOnly[size_t(island)]) continue;
        row.coneIsland = island;
        anyExact = true;
    }
    if (!anyExact) return {};
    return keys;
}

} // namespace kp
