#include "IslandSleep.hpp"

#include "collision/PairFinder.hpp"
#include "math/DisjointSets.hpp"

#include <algorithm>

namespace kp {

void IslandSleep::track(size_t bodies) {
    m_asleep.resize(bodies, 0);
    m_sleepingMass.resize(bodies);
    m_quiet.resize(bodies, 0);
    m_sleepIsland.resize(bodies, -1);
}

int IslandSleep::count() const {
    int count = 0;
    for (char sleeps : m_asleep) count += sleeps;
    return count;
}

void IslandSleep::wakeIsland(std::vector<Body>& bodies, int island) {
    for (size_t i = 0; i < m_asleep.size(); ++i) {
        if (!m_asleep[i] || m_sleepIsland[i] != island) continue;
        bodies[i].mass = m_sleepingMass[i];
        m_asleep[i] = 0;
        m_quiet[i] = 0;
        m_sleepIsland[i] = -1;
    }
}

void IslandSleep::wake(std::vector<Body>& bodies, size_t body) {
    if (asleep(body)) wakeIsland(bodies, m_sleepIsland[body]);
}

void IslandSleep::wakeAll(std::vector<Body>& bodies) {
    for (size_t body = 0; body < m_asleep.size(); ++body) wake(bodies, body);
}

// Будит всех спящих, чей охватывающий шар ближе reach к точке centre.
void IslandSleep::wakeWithin(std::vector<Body>& bodies, Vector3 centre, Real reach) {
    for (size_t i = 0; i < bodies.size(); ++i)
        if (asleep(i) && bodies[i].shape &&
            (bodies[i].position - centre).length() <= reach + bodies[i].boundingRadius())
            wakeIsland(bodies, m_sleepIsland[i]);
}

// Касаний спящих шаг не хранит, поэтому соседи ищутся с запасом, по охватывающим шарам: лишний разбуженный уснёт снова.
void IslandSleep::forgetBody(std::vector<Body>& bodies, size_t body) {
    wake(bodies, body);
    if (bodies[body].shape) wakeWithin(bodies, bodies[body].position, bodies[body].boundingRadius() + kContactDistance);
    if (body < m_quiet.size()) m_quiet[body] = 0;
}

// Движимое тело (isDriven) будит спящих, до которых может дойти за шаг. Пара двух тел без массы
// поиском пар не проверяется, поэтому счёт свой — по охватывающим шарам, с запасом: большая плита будит
// всё вокруг себя, пока движется.
void IslandSleep::wakeNearDriven(std::vector<Body>& bodies, Real dt) {
    for (size_t d = 0; d < bodies.size(); ++d) {
        const Body& driven = bodies[d];
        if (!isDriven(driven) || !driven.shape) continue;
        const Real radius = driven.boundingRadius();
        const Real reach = radius + (driven.drivenVelocity.length() + driven.drivenSpin.length() * radius) * dt +
                           kContactDistance;
        wakeWithin(bodies, driven.position, reach);
    }
}

// Кто будит спящего: касание — то же, что объединяет тела в остров (settle), — или сосед, который движется быстрее
// порога сна и может долететь за кадр: летящий шар будит стопку до удара.
//
// Стоящий сосед с зазором больше kContactDistance не будит. Иначе такая пара засыпала бы двумя островами, и они будили
// бы друг друга по кругу: тела стоят, а сон мигает.
//
// Ищутся только пары со спящим телом: двое бодрствующих никого не будят. Спящее тело — без массы, а пара двух тел без
// массы контакта не даёт. Поэтому, если бодрствующего тела с массой нет, будить некому, и искать нечего.
void IslandSleep::wakeNearMoving(std::vector<Body>& bodies, Vector3 gravity, Real dt) {
    if (std::all_of(bodies.begin(), bodies.end(), [](const Body& body) { return body.hasInfiniteMass(); })) return;
    // Разбуженный будит следующего: удар, который он примет, в том же кадре пойдёт дальше по ряду.
    for (bool isAnyWoken = true; isAnyWoken;) {
        isAnyWoken = false;
        PairFinder finder(bodies, gravity);
        finder.involving = &m_asleep;
        for (const ContactPair& pair : finder.pairs(dt)) {
            const auto wakes = [&](int other) { return pair.inContact() || (!m_asleep[other] && m_quiet[other] == 0); };
            for (const auto& [sleeper, other] : {std::pair{pair.a, pair.b}, std::pair{pair.b, pair.a}}) {
                if (!m_asleep[sleeper] || !wakes(other)) continue;
                wakeIsland(bodies, m_sleepIsland[sleeper]);
                isAnyWoken = true;
            }
        }
    }
}

// Кого пора будить перед шагом. Спящее тело неподвижно, поэтому пара «бодрствующее — спящее»
// находится обычным поиском пар: если за шаг они могут коснуться, остров спящего просыпается.
void IslandSleep::wakeTouched(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
                              bool enabled) {
    if (count() == 0) return;
    if (!enabled || !(gravity == m_sleepGravity)) return wakeAll(bodies);

    for (size_t i = 0; i < bodies.size(); ++i) {
        if (!m_asleep[i]) continue;
        const Body& body = bodies[i];
        const bool isPushed = !isZero(body.linearMomentum) || !isZero(body.angularMomentum) || isForced(body);
        if (isPushed) wakeIsland(bodies, m_sleepIsland[i]);
    }
    for (const Joint& joint : joints) {
        if (!joint.pushes()) continue;
        for (int body : {joint.a, joint.b})
            if (m_asleep[size_t(body)]) wakeIsland(bodies, m_sleepIsland[size_t(body)]);
    }
    wakeNearDriven(bodies, dt);
    wakeNearMoving(bodies, gravity, dt);
}

// Обновляет время покоя каждого тела. Истина — какое-то покоится уже не меньше time.
bool IslandSleep::restingLongEnough(const std::vector<Body>& bodies, Real dt, Real speedLimit, Real time) {
    bool candidate = false;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.hasInfiniteMass()) continue;
        const Real speed = body.linearVelocity().length() +
                           body.angularVelocity().length() * (body.shape ? body.boundingRadius() : Real(0));
        m_quiet[i] = speed < speedLimit ? m_quiet[i] + dt : Real(0);
        candidate = candidate || m_quiet[i] >= time;
    }
    return candidate;
}

// Усыпляет тела островов, которым спать можно: root — корень острова каждого тела, restless —
// пометка в корне острова, которому спать нельзя.
void IslandSleep::putToSleep(std::vector<Body>& bodies, const StepArray<int>& root, const StepArray<char>& restless) {
    std::vector<int> number(bodies.size(), -1);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].hasInfiniteMass() || restless[root[i]]) continue;
        int& slept = number[root[i]];
        if (slept < 0) slept = m_sleptIslands++;
        m_asleep[i] = 1;
        m_sleepIsland[i] = slept;
        m_sleepingMass[i] = bodies[i].mass;
        bodies[i].mass = {};
        bodies[i].linearMomentum = bodies[i].angularMomentum = {};
        bodies[i].drivenVelocity = bodies[i].drivenSpin = {}; // без массы эти поля читаются: спящее тело обязано стоять
    }
}

// Кому пора спать после шага: островам, в которых каждое тело медленнее порога дольше time. Остров с работающим
// приводом не засыпает.
void IslandSleep::settle(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, Real speedLimit,
                         Real time) {
    if (!restingLongEnough(bodies, dt, speedLimit, time)) return;
    DisjointSets islands(bodies.size());
    const auto join = [&](int a, int b) {
        if (!bodies[a].hasInfiniteMass() && !bodies[b].hasInfiniteMass()) islands.unite(a, b);
    };
    const std::vector<ContactPair> touching = PairFinder(bodies, gravity).pairs(0);
    // Остров связывает любая пара, которую решатель держит контактом, а не только та, чей зазор в полосе касания: иначе
    // кубы засыпали бы порознь, и бодрствующий сосед будил бы уснувшего (wakeTouched) каждые sleepTime.
    for (const ContactPair& pair : touching)
        if (pair.inContact() || pair.manifold.count > 0) join(pair.a, pair.b);
    for (const Joint& joint : joints) join(joint.a, joint.b);

    const StepArray<int> root = islands.roots();
    StepArray<char> restless(bodies.size(), 0); // остров, которому спать нельзя, помечен в корне
    for (const Joint& joint : joints)
        if (joint.pushes()) restless[root[bodies[joint.a].hasInfiniteMass() ? joint.b : joint.a]] = 1;
    for (size_t i = 0; i < bodies.size(); ++i)
        if (!bodies[i].hasInfiniteMass() && m_quiet[i] < time) restless[root[i]] = 1;
    putToSleep(bodies, root, restless);
    m_sleepGravity = gravity;
}

} // namespace kp
