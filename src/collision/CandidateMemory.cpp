#include <collision/CandidateMemory.h>

#include <algorithm>

namespace kp {

// Нынешний брусок тела лежит внутри прежнего, drift + reach − reach₀ <= slack (шапка CandidateMemory.h), и прежний
// не раздут: запас не больше kShrink нужных нынешней скорости.
bool CandidateMemory::inside(const Body& body, const Origin& was, Real reach) const {
    if (was.slack > kShrink * slackFor(reach)) return false;
    // 2 sin(θ/2) — удвоенная длина векторной части кватерниона поворота с постройки бруска.
    const Quaternion turn = body.orientation * was.orientation.conjugate();
    const Real drift = (body.position - was.position).length() + 2 * Vector3{turn.x, turn.y, turn.z}.length() * body.boundingRadius();
    return drift + reach - was.reach <= was.slack;
}

// Брусок тела по нынешней позе — в дерево.
void CandidateMemory::place(int body, const Body& state, Real reach, const FatBounds& fat) {
    Origin& origin = m_origin[size_t(body)];
    origin = {state.position, state.orientation, state.shape.get(), reach, slackFor(reach), {}, -1};
    origin.box = fat(body, origin.slack);
    origin.leaf = m_tree.insert(origin.box, body);
}

void CandidateMemory::rebuild(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat) {
    m_tree = DynamicTree();
    m_tree.reserve(int(bodies.size()));
    m_origin.assign(bodies.size(), {});
    for (size_t i = 0; i < bodies.size(); ++i)
        if (bodies[i].shape) place(int(i), bodies[i], reach[i], fat);
    m_candidates.clear();
    m_tree.queryPairs([&](int a, int b) { m_candidates.emplace_back(std::min(a, b), std::max(a, b)); });
    std::sort(m_candidates.begin(), m_candidates.end());
}

// Если вышли оба, записывает меньший номер. До конца запросов дерево уже не меняется.
void CandidateMemory::queryMoved(const StepArray<int>& moved, QueryJobs jobs, StepArray<Pair>& fresh) const {
    const auto query = [&](int i, StepArray<Pair>& pairs) {
        m_tree.query(m_origin[size_t(i)].box, [&](int j) {
            if (j != i && (!m_moved[size_t(j)] || i < j)) pairs.emplace_back(std::min(i, j), std::max(i, j));
        });
    };
    constexpr size_t grain=16, minimum=128;
    if (!jobs || moved.size()<minimum) {
        for (int i : moved) query(i,fresh);
        return;
    }
    StepArray<StepArray<Pair>> blocks((moved.size()+grain-1)/grain);
    jobs(blocks.size(),[&](size_t block) {
        const size_t end=std::min((block+1)*grain,moved.size());
        for (size_t k=block*grain;k<end;++k) query(moved[k],blocks[block]);
    });
    size_t count=0;
    for (const auto& block : blocks) count+=block.size();
    fresh.reserve(count);
    for (const auto& block : blocks) fresh.insert(fresh.end(),block.begin(),block.end());
}

// Прежние и новые пары упорядочены и не пересекаются, поэтому сливаются без повторов.
void CandidateMemory::repair(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat,
                             const StepArray<int>& moved, QueryJobs jobs) {
    m_moved.assign(bodies.size(), 0);
    for (const int i : moved) m_moved[size_t(i)] = 1, m_tree.remove(m_origin[size_t(i)].leaf), place(i, bodies[size_t(i)], reach[size_t(i)], fat);
    StepArray<Pair> fresh;
    queryMoved(moved,jobs,fresh);
    std::sort(fresh.begin(), fresh.end());
    m_kept.clear();
    for (const Pair& pair : m_candidates)
        if (!m_moved[size_t(pair.first)] && !m_moved[size_t(pair.second)]) m_kept.push_back(pair);
    m_candidates.resize(m_kept.size() + fresh.size());
    std::merge(m_kept.begin(), m_kept.end(), fresh.begin(), fresh.end(), m_candidates.begin());
}

const std::vector<CandidateMemory::Pair>& CandidateMemory::update(const std::vector<Body>& bodies, const StepArray<Real>& reach,
                                                                const FatBounds& fat, bool* changed, QueryJobs jobs) {
    if (changed) *changed = true;
    if (m_origin.size() != bodies.size()) return rebuild(bodies, reach, fat), m_candidates;
    StepArray<int> moved;
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].shape.get() != m_origin[i].shape) return rebuild(bodies, reach, fat), m_candidates;
        if (bodies[i].shape && !inside(bodies[i], m_origin[i], reach[i])) moved.push_back(int(i));
    }
    if (!moved.empty()) repair(bodies, reach, fat, moved, jobs);
    if (changed) *changed = !moved.empty();
    return m_candidates;
}

} // namespace kp
