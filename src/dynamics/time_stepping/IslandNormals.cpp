#include <math/StepMemory.h>
#include <dynamics/time_stepping/IslandNormals.h>
#include "SoftGrip.h"

#include <dynamics/event_driven/ActiveSet.h>

#include <math/WorkerPool.h>

#include <algorithm>

namespace kp {

namespace {

constexpr int kEntering = 4;                // сколько самых нарушенных точек пары тел входит в набор за круг
constexpr Real kViolated = Real(1e-6);      // м/с: сближение сверх цели, с которого точка считается нарушенной
constexpr char kOutside = 0, kWorking = 1, kEntered = 2; // точка вне рабочего набора, в нём, только что вошла
constexpr size_t kParallelRows = 256;       // меньше точек дешевле решить в одном потоке, чем будить остальные

void appendSpring(SpringContacts::Islands& groups, int& slot, size_t c) {
    if (slot < 0) slot = int(groups.size()), groups.emplace_back();
    groups[size_t(slot)].push_back(c);
}

// Свободные скорости: убираем отклик уже приложенных импульсов, включая диагональную регуляризацию.
void subtractWarmStart(ContactSystem& system, const StepArray<Real>& impulse, StepArray<Real>& free) {
    const size_t total = impulse.size();
    system.diagonal.assign(total, 0), system.soft.assign(total, 0);
    for (size_t i = 0; i < total; ++i) {
        system.rows.push_back(i), system.order.push_back(i);
        for (const ContactSystem::Entry& entry : system.matrix[i]) {
            if (entry.column == i) system.diagonal[i] = entry.value;
            free[i] -= entry.value * impulse[entry.column];
        }
        free[i] -= kProximal * system.diagonal[i] * impulse[i];
    }
}

// Σ λ u по точкам равна Δp · v: ноль, когда импульсы держат тела на месте, и M pushSpeed² у тел, вытолкнутых с наибольшей скоростью.
// Больше двух таких — импульсы бросают тела, и островок начинает с нуля. Проход трения без опоры снимает и накопленное трение.
template <class Island>
void startOverIfThrown(const Island& island, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, Real pushSpeed) {
    Real given = 0, mass = 0;
    for (const auto& at : island.rows) {
        const SoftContact::NormalRow row = contacts[at.contact].normalRow(at.point);
        const SolverBody &a = states[size_t(row.a)], &b = states[size_t(row.b)];
        given += row.impulse * row.normal.dot(b.v + b.w.cross(row.rB) - a.v - a.w.cross(row.rA));
    }
    for (const int body : island.members)
        if (states[size_t(body)].inverseMass != 0) mass += 1 / states[size_t(body)].inverseMass;
    if (given <= 2 * mass * pushSpeed * pushSpeed) return;
    for (const auto& at : island.rows) contacts[at.contact].setNormalImpulse(states, at.point, 0);
    for (const auto& at : island.rows) if (at.point == 0) contacts[at.contact].solveFriction(states, 0, 0);
}

// Сочленения решаются между тёплым стартом и нормалями и видят скорости, которые дал тёплый старт. Когда площадку заклиненного тела
// нашли заново, часть точек сменила номера, их импульсы пропали, а оставшиеся бросают тело: привязь отвечала на этот бросок ударом,
// который нормали уже не снимали. Без сочленений бросок снимают сами нормали, а кучам начинать с нуля хуже и дороже.
template <class Islands>
void dropThrowing(const Islands& islands, const JointSet& joints, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, Real pushSpeed) {
    StepArray<char> jointed(states.size(), 0); // подвижные тела с сочленением
    for (const Joint& joint : joints)
        for (const int body : {joint.a, joint.b}) jointed[size_t(body)] = states[size_t(body)].inverseMass != 0;
    for (const auto& island : islands)
        if (std::any_of(island.members.begin(), island.members.end(), [&](int body) { return jointed[size_t(body)]; })) startOverIfThrown(island, contacts, states, pushSpeed);
}

} // namespace

int IslandNormals::Island::localBody(int body, const std::vector<Body>& world, StepArray<int>& place) {
    const Body& source = world[size_t(body)];
    if (!source.isStatic() && place[size_t(body)] >= 0) return place[size_t(body)];
    if (source.isStatic())
        for (size_t k = 0; k < members.size(); ++k)
            if (members[k] == body) return int(k);
    Body slim;
    slim.mass = source.mass;
    slim.orientation = source.orientation;
    const int index = int(members.size());
    members.push_back(body);
    bodies.push_back(slim);
    if (!source.isStatic()) place[size_t(body)] = index;
    return index;
}

// Островки — объединением тел, связанных контактами; неподвижное тело островков не связывает и
// получает место в каждом островке, которого касается.
void IslandNormals::choose(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies) {
    StepArray<int> root(bodies.size()), count(bodies.size(), 0), islandOf(bodies.size(), -1), place(bodies.size(), -1);
    for (size_t i = 0; i < root.size(); ++i) root[i] = int(i);
    const auto find = [&](int i) {
        while (root[size_t(i)] != i) i = root[size_t(i)] = root[size_t(root[size_t(i)])];
        return i;
    };
    const auto top = [&](const SoftContact::NormalRow& row) { return find(bodies[size_t(row.a)].isStatic() ? row.b : row.a); };
    for (const SoftContact& contact : contacts) {
        const SoftContact::NormalRow row = contact.normalRow(0);
        if (!bodies[size_t(row.a)].isStatic() && !bodies[size_t(row.b)].isStatic()) root[size_t(std::max(find(row.a), find(row.b)))] = std::min(find(row.a), find(row.b));
    }
    for (const SoftContact& contact : contacts) count[size_t(top(contact.normalRow(0)))] += int(contact.pointCount());
    StepArray<size_t> freedoms(bodies.size(), 0);
    for (size_t i = 0; i < bodies.size(); ++i)
        if (!bodies[i].isStatic()) freedoms[size_t(find(int(i)))] += 6;
    m_methods.assign(contacts.size(), Method::Together), m_islands.clear();
    SpringContacts::Islands groups;
    m_hasLayers = false, m_springPairs = 0;
    for (size_t c = 0; c < contacts.size(); ++c) {
        const SoftContact::NormalRow row = contacts[c].normalRow(0);
        const size_t leader = size_t(top(row));
        if (count[leader] > m_rowLimit) {
            // Обход по слоям нужен при большом числе степеней свободы самого острова.
            const bool large = freedoms[leader] > size_t(std::max(0, m_rowLimit));
            m_methods[c] = large ? Method::Layered : Method::Pairwise;
            m_hasLayers |= large, ++m_springPairs;
            if (large && m_separateFriction) appendSpring(groups, islandOf[leader], c);
            continue;
        }
        if (islandOf[leader] < 0) islandOf[leader] = int(m_islands.size()), m_islands.emplace_back();
        Island& island = m_islands[size_t(islandOf[leader])];
        const int a = island.localBody(row.a, bodies, place), b = island.localBody(row.b, bodies, place);
        for (size_t k = 0; k < contacts[c].pointCount(); ++k) island.rows.push_back({c, k, a, b});
        const Real first = bodies[size_t(row.a)].mass.inverseMass, second = bodies[size_t(row.b)].mass.inverseMass;
        if (first > 0 && second > 0) island.spread = std::max(island.spread, std::max(first, second) / std::min(first, second));
    }
    for (Island& island : m_islands) island.working.assign(island.rows.size(), kOutside);
    if (!groups.empty() || !springs.empty()) springs.build(contacts, bodies, groups);
}

void IslandNormals::warmStart(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, const JointSet& joints, Real pushSpeed) {
    if (m_methods.size() != contacts.size()) choose(contacts, bodies);
    if (!springs.empty()) springs.warmStart(contacts, states);
    if (springs.size() < contacts.size()) levels.each(contacts, states, [&](size_t c) {
        if (!springs.holds(c)) contacts[c].warmStart(states);
    });
    if (!joints.empty()) dropThrowing(m_islands, joints, contacts, states, pushSpeed);
}

void IslandNormals::rub(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, Real h, Real rollingArm, bool follow) {
    if (!springs.empty()) springs.solveFriction(contacts, states, h);
    if (springs.size() < contacts.size()) levels.each(contacts, states, [&](size_t c) {
        if (follow) contacts[c].follow(states);
        if (!springs.holds(c)) contacts[c].solveFriction(states, h, rollingArm);
    });
}

void IslandNormals::grip(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, bool withBias, Real h, Real pushSpeed, Real ratio) {
    const auto uneven = [&](const Island& island) { return island.spread >= ratio; };
    if (ratio <= 0 || !m_separateFriction || m_methods.size() != contacts.size() || std::none_of(m_islands.begin(), m_islands.end(), uneven)) return;
    const Pass pass{withBias, h, pushSpeed};
    WorkerPool::shared().run(m_islands.size(), [&](size_t k) {
        Island& island = m_islands[k];
        if (!uneven(island)) return;
        StepArray<SoftGrip::Row> rows;
        for (const Row& at : island.rows) rows.push_back({at.contact, at.point, at.a, at.b, excess(contacts[at.contact].normalRow(at.point), states, pass)});
        SoftGrip grip(contacts, states, rows, withBias ? -h / 2 : h / 2);
        if (!grip.slides()) return;
        for (size_t i = 0; i < island.members.size(); ++i) island.bodies[i].orientation = bodies[size_t(island.members[i])].orientation;
        grip.solve(island.bodies, m_iterations);
    });
}

// Скорость вдоль нормали точки сверх цели; отрицательная — условие v_n ≥ цель нарушено.
Real IslandNormals::excess(const SoftContact::NormalRow& row, const StepArray<SolverBody>& states, const Pass& pass) const {
    const SolverBody &a = states[size_t(row.a)], &b = states[size_t(row.b)];
    const Real speed = row.normal.dot(b.v + b.w.cross(row.rB) - a.v - a.w.cross(row.rA));
    const Real goal = row.gap > 0 ? -row.gap / pass.h : pass.withBias ? std::min(-m_biasRate * row.gap, pass.pushSpeed) : Real(0);
    return speed - goal;
}

// Островки не связаны: каждый пишет только в свои контакты и свои подвижные тела, поэтому решаются
// заданиями пула потоков, и ответ от числа потоков не зависит.
void IslandNormals::solve(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, bool withBias, Real h, Real pushSpeed,
                          const StepArray<char>* moving) {
    if (m_methods.size() != contacts.size()) choose(contacts, bodies);
    const auto stirs = [&](int body) { return !moving || (*moving)[size_t(body)]; };
    if (!springs.empty()) springs.solveNormals(contacts, states, withBias, h, pushSpeed, moving);
    if (springs.size() < m_springPairs) levels.each(contacts, states, [&](size_t c) {
        if (m_methods[c] != Method::Together && !springs.holds(c) && (stirs(contacts[c].normalRow(0).a) || stirs(contacts[c].normalRow(0).b))) contacts[c].solveNormals(states, withBias, h, pushSpeed);
    });
    const Pass pass{withBias, h, pushSpeed};
    size_t rows = 0;
    for (const Island& island : m_islands) rows += island.rows.size();
    const auto one = [&](size_t k) {
        if (std::any_of(m_islands[k].members.begin(), m_islands[k].members.end(), stirs)) solveIsland(m_islands[k], contacts, bodies, states, pass);
    };
    if (rows < kParallelRows) for (size_t k = 0; k < m_islands.size(); ++k) one(k);
    else WorkerPool::shared().run(m_islands.size(), one);
}

// Рабочий набор расширяется, пока вне его есть нарушенные точки. На выходе это решение полной
// задачи: у точки вне набора λ = 0 и v_n ≥ цель, у точек набора дополнительность даёт ActiveSet.
void IslandNormals::solveIsland(Island& island, StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, const Pass& pass) const {
    // Импульсы уже приложены. При дополнительности текущих скоростей поправка равна нулю.
    constexpr Real speedTolerance = Real(1e-10); // м/с для точек под нагрузкой
    const auto balanced = [&] {
        return std::all_of(island.rows.begin(), island.rows.end(), [&](const Row& at) {
            const auto row = contacts[at.contact].normalRow(at.point);
            const Real residual = excess(row, states, pass);
            return row.impulse > 0 ? abs(residual) <= speedTolerance : row.impulse == 0 && residual >= -kViolated;
        });
    };
    // Прежнее разложение посчитано по прежним позам; годится ли его ответ, решает та же проверка по нынешним.
    if (balanced() || (island.kept && reuse(island, contacts, states, pass) && balanced())) return;
    for (size_t k = 0; k < island.members.size(); ++k) island.bodies[k].orientation = bodies[size_t(island.members[k])].orientation;
    for (size_t r = 0; r < island.rows.size(); ++r) island.working[r] = contacts[island.rows[r].contact].normalRow(island.rows[r].point).impulse > 0 ? kWorking : kOutside;
    // Предел — на всё решение островка: каждому расширению набора достаётся его остаток.
    int spent = 0;
    do spent += solveWorking(island, contacts, states, pass, std::max(0, m_iterations - spent));
    while ((m_iterations == 0 || spent < m_iterations) && extend(island, contacts, states, pass));
}

// Неизвестные — полные импульсы точек набора: из скорости вычитается вклад уже накопленных, A λ_прежн.
// Добавка kProximal (ActiveSet) держит ответ у прежнего: у четырёх точек на грани матрица
// вырожденная, и без неё силу между ними можно распределить как угодно.
int IslandNormals::solveWorking(Island& island, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Pass& pass, int allowed) const {
    const size_t total = island.working.size() - size_t(std::count(island.working.begin(), island.working.end(), kOutside));
    if (total == 0) return 0;
    ContactSystem system;
    system.lines.reserve(total);
    system.rows.reserve(total);
    system.order.reserve(total);
    StepArray<size_t>& listed = island.listed;
    StepArray<Real> impulse, free;
    StepArray<char> pressing;
    listed.clear(), listed.reserve(total);
    impulse.reserve(total);
    free.reserve(total);
    pressing.reserve(total);
    for (size_t r = 0; r < island.rows.size(); ++r) {
        if (island.working[r] == kOutside) continue;
        const Row& at = island.rows[r];
        const SoftContact::NormalRow row = contacts[at.contact].normalRow(at.point);
        system.lines.push_back({at.a, at.b, row.normal, row.rA.cross(row.normal), row.rB.cross(row.normal)});
        listed.push_back(r), impulse.push_back(row.impulse), free.push_back(excess(row, states, pass));
        pressing.push_back(row.impulse > 0 || island.working[r] == kEntered), island.working[r] = kWorking;
    }
    system.matrix = ContactSystem::responseMatrix(island.bodies, system.lines);
    subtractWarmStart(system, impulse, free);
    const std::vector<Bond> noBonds;
    StepArray<char> noBondSet;
    StepArray<Real> force(total);
    ActiveSet set(island.bodies, system, noBonds, pressing, noBondSet);
    island.factor = SetFactor(total);
    set.iterations = allowed, set.start = &impulse, set.kept = &island.factor;
    set.solve(StepArray<char>(total, 1), free, force);
    island.kept = true;
    for (size_t i = 0; i < total; ++i) {
        contacts[island.rows[listed[i]].contact].setNormalImpulse(states, island.rows[listed[i]].point, std::max(Real(0), force[i]));
        island.kept &= island.factor.holds(i) == (force[i] > 0);
    }
    return set.spent();
}

// (A + ε D) δ = −(v_n − цель) на давящих точках, λ = λ_прежн + δ — то же уравнение, что решает solveWorking: A λ_прежн
// он вычитает из свободной скорости, здесь оно уже в скоростях. Матрица — прежних поз; ошибка от этого — доля
// малой поправки δ, а не всего импульса, и solveIsland проверяет ответ по нынешним позам.
bool IslandNormals::reuse(Island& island, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Pass& pass) const {
    const size_t total = island.listed.size();
    StepArray<Real> impulse(total), free(total), step(total);
    size_t pressing = 0, held = 0;
    for (const Row& at : island.rows) pressing += contacts[at.contact].normalRow(at.point).impulse > 0;
    for (size_t i = 0; i < total; ++i) {
        const Row& at = island.rows[island.listed[i]];
        const SoftContact::NormalRow row = contacts[at.contact].normalRow(at.point);
        if (island.factor.holds(i) != (row.impulse > 0)) return false;
        held += row.impulse > 0, impulse[i] = row.impulse, free[i] = excess(row, states, pass);
    }
    if (held != pressing) return false;
    island.factor.solve(free, step);
    for (size_t i = 0; i < total; ++i)
        if (impulse[i] > 0 && !(impulse[i] + step[i] > 0)) return false;
    for (size_t i = 0; i < total; ++i)
        if (impulse[i] > 0) contacts[island.rows[island.listed[i]].contact].setNormalImpulse(states, island.rows[island.listed[i]].point, impulse[i] + step[i]);
    return true;
}

// В набор входят самые нарушенные точки вне его — не больше kEntering на пару тел: у составных тел
// на пару приходятся сотни точек, а независимых условий между двумя телами шесть. false — нарушенных нет.
bool IslandNormals::extend(Island& island, const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states, const Pass& pass) const {
    bool entered = false;
    StepArray<std::pair<Real, size_t>> violated;
    for (size_t first = 0, last = 0; first < island.rows.size(); first = last) {
        violated.clear();
        for (; last < island.rows.size(); ++last) {
            const Row& at = island.rows[last];
            if (at.a != island.rows[first].a || at.b != island.rows[first].b) break;
            if (island.working[last] != kOutside) continue;
            const Real over = excess(contacts[at.contact].normalRow(at.point), states, pass);
            if (over < -kViolated) violated.push_back({over, last});
        }
        std::sort(violated.begin(), violated.end());
        for (size_t k = 0; k < violated.size() && k < size_t(kEntering); ++k) island.working[violated[k].second] = kEntered, entered = true;
    }
    return entered;
}

} // namespace kp
