#include "SpringPacket.h"
#include <array>

namespace kp {
namespace {

// Уровни ContactLevels, дополнительно разбитые по числу точек. У всех пар одного
// уровня нет общих записываемых тел. Пустых полос нет, остаток идёт по одной паре.
using Buckets = std::array<size_t, 4>;
StepArray<Buckets> groupPairs(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies,
                              const StepArray<size_t>& pairs, StepArray<size_t>& order, StepArray<size_t>& after) {
    StepArray<size_t> level;
    StepArray<Buckets> sizes;
    level.reserve(pairs.size());
    for (size_t c : pairs) {
        const auto row = contacts[c].normalRow(0);
        const size_t a = size_t(row.a), b = size_t(row.b);
        const size_t depth = std::max(bodies[a].isStatic() ? 0 : after[a], bodies[b].isStatic() ? 0 : after[b]);
        after[a] = after[b] = depth + 1;
        if (depth == sizes.size()) sizes.emplace_back();
        ++sizes[depth][contacts[c].pointCount()-1];
        level.push_back(depth);
    }
    auto offset = sizes;
    size_t at = 0;
    for (auto& row : offset) for (auto& slot : row) {
        const size_t n = slot;
        slot = at, at += n;
    }
    order.resize(pairs.size());
    for (size_t i = 0; i < pairs.size(); ++i)
        order[offset[level[i]][contacts[pairs[i]].pointCount()-1]++] = pairs[i];
    return sizes;
}

// Из прохода возвращаем только приращение. Если импульсов не было, скорость в Real
// сохраняется целиком, включая младшие разряды и знак нуля.
void update(Vector3& v, spring::Vec<1> next, Vector3 frame = {}) {
    const auto add = [](Real& x, Fast value, Real origin) {
        const Fast old = Fast(x - origin);
        if (value != old) x += Real(value) - Real(old);
    };
    add(v.x, next.x, frame.x), add(v.y, next.y, frame.y), add(v.z, next.z, frame.z);
}
} // namespace

SpringContacts::SpringContacts() = default;
SpringContacts::~SpringContacts() = default;

void SpringContacts::build(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const Islands& islands) {
    m_ranges.clear(), m_order.clear(), m_single.clear(), m_wide.clear(), m_members.clear();
    m_count = 0;
    if (islands.empty()) return;
    const spring::FlushDenormals flush;
    StepArray<size_t> after(bodies.size(), 0);
    for (const auto& pairs : islands) {
        if (pairs.size() < 8) continue;
        const size_t first = m_members.size();
        append(contacts, bodies, pairs, after);
        if (first == m_members.size()) continue;
        const auto support = std::find_if(m_members.begin() + first, m_members.end(), [&](size_t i) { return bodies[i].isStatic(); });
        const size_t reference = support != m_members.end() ? *support : m_members[first];
        m_ranges.push_back({m_members.size(), m_order.size(), reference});
    }
    if (empty()) return;
    m_velocity.resize(bodies.size());
    m_refresh = true;
}

// Полосы считаем и без AVX2: выбор точности не должен зависеть от набора команд.
// У цепочки из одиночных пар упаковка съедает выигрыш. Порог — половина пар острова.
void SpringContacts::append(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies,
                            const StepArray<size_t>& pairs, StepArray<size_t>& after) {
    for (size_t c : pairs) if (contacts[c].pointCount() > 4) return;
    StepArray<size_t> order;
    const auto sizes = groupPairs(contacts, bodies, pairs, order, after);
    size_t packs = 0;
    for (const auto& row : sizes) for (size_t n : row) packs += n / 8;
    if (packs * 16 < pairs.size()) return;
    if (empty()) m_packed.assign(contacts.size(), 0);
    m_count += pairs.size();
    for (size_t c : pairs) {
        m_packed[c] = 1;
        const auto row = contacts[c].normalRow(0);
        for (size_t id : {size_t(row.a), size_t(row.b)}) if (after[id]) {
            m_members.push_back(id), after[id] = 0;
        }
    }
#ifndef __AVX2__
    packs = 0;
#endif
#ifdef __AVX2__
    static_assert(alignof(SpringPacket<8>) == 32); // память по выравниванию даёт StepAllocator
#endif
    if (empty()) {
        m_wide.reserve(packs), m_single.reserve(pairs.size()-8*packs), m_order.reserve(pairs.size()-7*packs);
    }
    size_t at = 0;
    for (const auto& row : sizes) for (size_t n : row) {
        addGroups(contacts, order.data()+at, n);
        at += n;
    }
}

void SpringContacts::addGroups(const StepArray<SoftContact>& contacts, const size_t* order, size_t n) {
#ifdef __AVX2__
    for (; n >= 8; n -= 8, order += 8) {
        m_order.push_back({m_wide.size(), true});
        m_wide.emplace_back().init(contacts, order);
    }
#endif
    for (; n > 0; --n, ++order) {
        m_order.push_back({m_single.size(), false});
        m_single.emplace_back().init(contacts, order);
    }
}

// Одна система отсчёта на остров. Вычитаем её скорость в Real до сужения:
// Fast(1024 − 0,001) − Fast(1024) теряет 2,34 % сближения. В разности
// скоростей точек общий перенос сокращается. Оси мировые, м/с и рад/с.
template<class Job> void SpringContacts::apply(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Job& job) {
    const spring::FlushDenormals flush;
    const auto run = [&](auto& packet) {
        if (m_refresh) packet.refresh(contacts, states);
        packet.run(m_velocity, job);
    };
    size_t first = 0, group = 0;
    for (const Range& range : m_ranges) {
        const Vector3 frame = states[range.reference].v;
        for (size_t k = first; k < range.bodyEnd; ++k) {
            const size_t i = m_members[k];
            m_velocity[i].v.set(0, states[i].v - frame), m_velocity[i].w.set(0, states[i].w);
        }
        for (; group < range.groupEnd; ++group) {
            const Group& item = m_order[group];
#ifdef __AVX2__
            if (item.wide) run(m_wide[item.offset]);
            else
#endif
                run(m_single[item.offset]);
        }
        for (; first < range.bodyEnd; ++first) {
            const size_t i = m_members[first];
            if (states[i].inverseMass == 0) continue;
            update(states[i].v, m_velocity[i].v, frame), update(states[i].w, m_velocity[i].w);
        }
    }
    m_refresh = false;
}

void SpringContacts::warmStart(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states) {
    apply(contacts, states, [](auto& packet) { return packet.warmStart(); });
}

void SpringContacts::solveNormals(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, bool bias, Real h, Real pushSpeed, const StepArray<char>* moving) {
    apply(contacts, states, [&](auto& packet) {
        const auto use = packet.enabled(moving);
        if (!spring::any(use)) return false;
        switch (packet.count) {
        case 1: return packet.template normals<1>(contacts, bias, Fast(h), Fast(pushSpeed), use);
        case 2: return packet.template normals<2>(contacts, bias, Fast(h), Fast(pushSpeed), use);
        case 3: return packet.template normals<3>(contacts, bias, Fast(h), Fast(pushSpeed), use);
        default: return packet.template normals<4>(contacts, bias, Fast(h), Fast(pushSpeed), use);
        }
    });
}

void SpringContacts::solveFriction(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, Real h) {
    apply(contacts, states, [&](auto& packet) { return packet.solveFriction(contacts, Fast(h)); });
}
} // namespace kp
