#include <world/IslandSleep.h>

#include <collision/PairFinder.h>

#include <algorithm>

namespace kp {

void IslandSleep::track(size_t bodies) {
    m_asleep.resize(bodies, 0), m_sleepingMass.resize(bodies), m_quiet.resize(bodies, 0), m_sleepIsland.resize(bodies, -1);
}

int IslandSleep::count() const {
    int count = 0;
    for (char sleeps : m_asleep) count += sleeps;
    return count;
}

void IslandSleep::wakeIsland(std::vector<Body>& bodies, int island) {
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (!m_asleep[i] || m_sleepIsland[i] != island) continue;
        bodies[i].mass = m_sleepingMass[i];
        m_asleep[i] = 0, m_quiet[i] = 0, m_sleepIsland[i] = -1;
    }
}

void IslandSleep::wake(std::vector<Body>& bodies, size_t body) {
    if (asleep(body)) wakeIsland(bodies, m_sleepIsland[body]);
}

// Движимое тело (isDriven) будит спящих, до которых может дойти за шаг. Пара двух тел без массы
// поиском пар не проверяется, поэтому счёт свой — по охватывающим шарам, с запасом: большая плита будит
// всё вокруг себя, пока движется.
void IslandSleep::wakeNearDriven(std::vector<Body>& bodies, Real dt) {
    for (size_t d = 0; d < bodies.size(); ++d) {
        const Body& driven = bodies[d];
        if (!isDriven(driven) || !driven.shape) continue;
        const Real radius = driven.boundingRadius();
        const Real reach = radius + (driven.drivenVelocity.length() + driven.drivenSpin.length() * radius) * dt + kContactDistance;
        for (size_t i = 0; i < bodies.size(); ++i)
            if (m_asleep[i] && bodies[i].shape && (bodies[i].position - driven.position).length() <= reach + bodies[i].boundingRadius()) wakeIsland(bodies, m_sleepIsland[i]);
    }
}

// Кого пора будить перед шагом. Спящее тело неподвижно, поэтому пара «бодрствующее — спящее»
// находится обычным поиском пар: если за шаг они могут коснуться, остров спящего просыпается.
void IslandSleep::wakeTouched(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, bool enabled) {
    bool any = false;
    for (char sleeps : m_asleep) any = any || sleeps;
    if (!any) return;
    const bool everyone = !enabled || !(gravity.x == m_sleepGravity.x && gravity.y == m_sleepGravity.y && gravity.z == m_sleepGravity.z);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (!m_asleep[i]) continue;
        const Body& body = bodies[i];
        const bool pushed = body.linearMomentum.dot(body.linearMomentum) + body.angularMomentum.dot(body.angularMomentum) > 0 || isForced(body);
        if (everyone || pushed) wakeIsland(bodies, m_sleepIsland[i]);
    }
    for (const Joint& joint : joints) {
        if (!joint.pushes()) continue;
        for (int body : {joint.a, joint.b})
            if (m_asleep[size_t(body)]) wakeIsland(bodies, m_sleepIsland[size_t(body)]);
    }
    wakeNearDriven(bodies, dt);
    // Спящего будит касание (то же, что объединяет тела в остров, settle) или сосед, который
    // движется быстрее порога сна и может долететь за кадр: летящий шар будит стопку до удара.
    // Стоящий сосед с зазором больше kContactDistance не будит: такие пары засыпали двумя островами
    // и будили друг друга по кругу — соседи мигали сном каждые полсекунды, хотя стояли. Ищутся только пары
    // со спящим телом: пара двух бодрствующих не будит никого, а пробуждение в цикле сна не добавляет.
    // Спящее тело — без массы, а пара двух тел без массы контакта не даёт: без бодрствующего тела с массой будить некому,
    // и дерево брусков всех тел не строится (спящая пирамида из 385 кубов: треть кадра).
    if (std::all_of(bodies.begin(), bodies.end(), [](const Body& body) { return body.isStatic(); })) return;
    PairFinder finder(bodies, gravity);
    finder.involving = &m_asleep;
    for (const ContactPair& pair : finder.pairs(dt)) {
        const auto wakes = [&](int other) { return pair.inContact() || (!m_asleep[size_t(other)] && m_quiet[size_t(other)] == 0); };
        if (m_asleep[size_t(pair.a)] && wakes(pair.b)) wakeIsland(bodies, m_sleepIsland[size_t(pair.a)]);
        if (m_asleep[size_t(pair.b)] && wakes(pair.a)) wakeIsland(bodies, m_sleepIsland[size_t(pair.b)]);
    }
}

// Кому пора спать после шага: острова бодрствующих тел, в которых каждое тело медленнее порога
// дольше time. Остров с работающим приводом не засыпает.
// Время покоя каждого тела; true — какое-то покоится уже не меньше time.
bool IslandSleep::restingLongEnough(const std::vector<Body>& bodies, Real dt, Real speedLimit, Real time) {
    bool candidate = false;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.isStatic()) continue;
        const Real speed = body.linearVelocity().length() + body.angularVelocity().length() * (body.shape ? body.boundingRadius() : Real(0));
        m_quiet[i] = speed < speedLimit ? m_quiet[i] + dt : Real(0);
        candidate = candidate || m_quiet[i] >= time;
    }
    return candidate;
}

// Усыпляет тела островов, которым спать можно: top — корень острова каждого тела, restless —
// пометка в корне острова, которому спать нельзя.
void IslandSleep::putToSleep(std::vector<Body>& bodies, const std::vector<int>& top, const std::vector<char>& restless) {
    std::vector<int> number(bodies.size(), -1);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].isStatic() || restless[size_t(top[i])]) continue;
        int& slept = number[size_t(top[i])];
        if (slept < 0) slept = m_sleptIslands++;
        m_asleep[i] = 1, m_sleepIsland[i] = slept, m_sleepingMass[i] = bodies[i].mass;
        bodies[i].mass = {};
        bodies[i].linearMomentum = bodies[i].angularMomentum = {};
        bodies[i].drivenVelocity = bodies[i].drivenSpin = {}; // без массы эти поля читаются: спящее тело обязано стоять
    }
}

void IslandSleep::settle(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, Real speedLimit, Real time,
                         const std::vector<ContactPair>* touching) {
    if (!restingLongEnough(bodies, dt, speedLimit, time)) return;
    std::vector<int> island(bodies.size());
    for (size_t i = 0; i < island.size(); ++i) island[i] = int(i);
    const auto root = [&](int body) {
        while (island[size_t(body)] != body) body = island[size_t(body)] = island[size_t(island[size_t(body)])];
        return body;
    };
    const auto join = [&](int x, int y) {
        if (bodies[size_t(x)].isStatic() || bodies[size_t(y)].isStatic()) return;
        const int a = root(x), b = root(y);
        island[size_t(std::max(a, b))] = std::min(a, b);
    };
    // Поиск пар заново стоил трети кадра кучи из 64 составных тел: он идёт каждый кадр, пока хоть одно тело покоится дольше time.
    const std::vector<ContactPair> found = touching ? std::vector<ContactPair>() : PairFinder(bodies, gravity).pairs(0);
    // Остров связывает пара, которую решатель держит контактом, как граф касаний Box3D: точки в списке или переиспользованная
    // площадка шага как Box3D (recycledIndex, её точки в списке не лежат), — не только зазор в полосе касания. Зазор
    // переиспользованной площадки — оценка по якорям (в куче 0,79 мм при свежем нуле), и кубы засыпали порознь, а
    // бодрствующий сосед будил уснувшего касанием (wakeTouched) каждые sleepTime.
    for (const ContactPair& pair : touching ? *touching : found)
        if (pair.inContact() || pair.manifold.count > 0 || pair.recycledIndex >= 0) join(pair.a, pair.b);
    std::vector<char> restless(bodies.size(), 0); // остров, которому спать нельзя, помечен в корне
    for (const Joint& joint : joints) {
        join(joint.a, joint.b);
        if (joint.pushes()) restless[size_t(root(bodies[size_t(joint.a)].isStatic() ? joint.b : joint.a))] = 1;
    }
    std::vector<int> top(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        top[i] = root(int(i));
        if (bodies[i].isStatic()) continue;
        if (restless[i] && top[i] != int(i)) restless[size_t(top[i])] = 1;
        if (m_quiet[i] < time) restless[size_t(top[i])] = 1;
    }
    putToSleep(bodies, top, restless);
    m_sleepGravity = gravity;
}

} // namespace kp
