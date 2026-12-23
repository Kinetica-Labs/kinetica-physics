// Какие острова решаются точно (ConeIslands), а какие — проходами пачек. Отскок и сочленения умеют только проходы. Из прочих точный
// решатель берёт столько, сколько позволяет бюджет: спокойный остров, который он решал и в прошлом кадре, стоит одного разложения — не
// дороже проходов; новый, бурный или вернувшийся от проходов — десятков. Высокий столбик точен и на лету, пока столбиков не больше kTowers:
// проходы его веса не доносят. Пока прыжок остальных стоит не больше kStorm, точно решаются все: удар
// в малой сцене точен. Иначе бурные остаются проходам, а спокойные возвращаются от самых спокойных: первый — с прыжком до kSpike, прочие —
// пока прыжки всех не дороже доли kReturn числа касаний. Сотня столбиков, севших разом, не даёт рывка, а большой остров вернётся, когда
// успокоятся прочие. Спокойствие меряется той же мерой kCalm, что и уход: проходы сами раскачивают стопку, и при более строгой мере остров
// оставался бы у них навсегда.

#include "ConeIslands.h"
#include "../graph/Islands.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

constexpr float kCalm = 4;      // скоростей от тяжести за подшаг: тела в касаниях движутся друг относительно друга медленнее — спокойны
constexpr float kStorm = 96, kSpike = 1024; // Island::work; 96 — удар трёх вложенных вёдер: проходы сдвигали их вбок на 2 см
constexpr float kReturn = 1 / 32.0f;
constexpr float kTowers = 2048; // Island::work: столбик из тысячи тел
constexpr int kTall = 24;       // тел друг на друге: до стольких вес доносят и проходы

struct Island {
    float fastest = 0; // квадрат наибольшей скорости в касаниях, в скоростях от тяжести за подшаг
    int key = 0, contacts = 0, pressed = 0, bodies = 0;
    int links = 0, grounded = 0; // касаний двух подвижных тел и касаний с телами без массы
    bool passed = false; // в прошлом кадре его решали проходы
    bool calm() const { return fastest <= kCalm * kCalm; }
    // Столбик или висящая цепь: колец из касаний нет, а до опоры в среднем больше kTall тел.
    bool tower() const { return links < bodies && bodies >= kTall * std::max(1, grounded); }
    // Работа одного прыжка Ньютона: сборка — по давящим касаниям, разложение — по телам; кольца касаний, как у плоской стены, его заполняют.
    float work() const { return float(pressed) + float(bodies) * (tower() ? 1 : rootOf(float(bodies))); }
};

StepArray<Island> measure(const PairList& list, const StepArray<BodyState>& states, const StepArray<int>& keys, const Islands& touching)
{
    StepArray<Island> islands(list.data.size());
    for (size_t c = 0; c < keys.size(); ++c) {
        if (keys[c] < 0) continue;
        const Contact& contact = list.contacts[c];
        Island& island = islands[size_t(keys[c])];
        const BodyState &a = states[size_t(contact.a())], &b = states[size_t(contact.b())];
        const F3 pullA = list.data[size_t(contact.a())].dv, pullB = list.data[size_t(contact.b())].dv;
        const float weight = std::max({pullA.dot(pullA), pullB.dot(pullB), 1e-12f});
        for (const size_t k : {size_t(0), size_t(contact.count - 1)}) { // первая и последняя точки площадки
            const F3 speed = (b.v + b.w.cross(contact.points[k].b)) - (a.v + a.w.cross(contact.points[k].a));
            island.fastest = std::max(island.fastest, speed.dot(speed) / weight);
        }
        const ContactEdge& edge = list.edges[c];
        const bool link = edge.dynamicA && edge.dynamicB;
        island.key = keys[c], ++island.contacts, island.links += link, island.grounded += !link, island.pressed += edge.pressed, island.passed |= edge.passed;
    }
    for (size_t body = 0; body < list.data.size(); ++body)
        if (list.data[body].dynamic && touching.touched(int(body))) ++islands[size_t(touching.of(int(body)))].bodies;
    return islands;
}

// Острова, которые точно не решаются: с отскоком, сочленениями и больше maxPoints точек.
StepArray<char> onlyPasses(const PairList& list, const JointSet& joints, const Islands& islands, size_t maxPoints)
{
    StepArray<char> passes(list.data.size(), 0);
    StepArray<unsigned> points(list.data.size(), 0);
    for (const ContactEdge& edge : list.edges) {
        if (!edge.solved()) continue;
        const size_t island = size_t(islands.of(edge));
        points[island] += edge.points, passes[island] |= edge.bounces || points[island] > maxPoints;
    }
    for (const Joint& joint : joints)
        if (joint.holds()) passes[size_t(islands.of(joint.a))] = passes[size_t(islands.of(joint.b))] = 1;
    return passes;
}

// Остров каждого касания или −1: его никто не решает, или остров решают только проходы.
StepArray<int> keysOf(const EdgeArray& edges, const Islands& islands, const StepArray<char>& passes)
{
    StepArray<int> keys(edges.size());
    for (size_t c = 0; c < keys.size(); ++c) keys[c] = edges[c].solved() && !passes[size_t(islands.of(edges[c]))] ? islands.of(edges[c]) : -1;
    return keys;
}

void spendBudget(StepArray<Island> islands, size_t contacts, StepArray<char>& passes)
{
    const auto cheap = [&](const Island& island) { return !island.contacts || passes[size_t(island.key)] || (!island.passed && island.calm()); };
    float towers = 0;
    const auto taken = [&](const Island& island) {
        if (cheap(island)) return true;
        const bool fits = island.tower() && towers + island.work() <= kTowers;
        return towers += fits ? island.work() : 0, fits;
    };
    islands.erase(std::remove_if(islands.begin(), islands.end(), taken), islands.end());
    float asked = 0, spent = 0;
    for (const Island& island : islands) asked += island.work();
    if (asked <= kStorm) return;
    std::sort(islands.begin(), islands.end(), [](const Island& a, const Island& b) { return std::pair(a.fastest, a.key) < std::pair(b.fastest, b.key); });
    const float most = kReturn * float(contacts);
    for (const Island& island : islands)
        if (const float work = island.work(); island.calm() && (spent + work <= most || (spent == 0 && work <= kSpike))) spent += work;
        else passes[size_t(island.key)] = 1;
}

} // namespace

StepArray<int> planCones(const PairList& list, const StepArray<BodyState>& states, const JointSet& joints, const Islands& islands, size_t maxPoints)
{
    StepArray<char> passes = onlyPasses(list, joints, islands, maxPoints);
    StepArray<int> keys = keysOf(list.edges, islands, passes);
    spendBudget(measure(list, states, keys, islands), keys.size(), passes);
    bool any = false;
    for (int& key : keys)
        if (key >= 0) key = passes[size_t(key)] ? -1 : key, any |= key >= 0;
    return any ? keys : StepArray<int>{};
}

} // namespace kp::boxstep
