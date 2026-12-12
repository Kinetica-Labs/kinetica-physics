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
    Origin& origin = origin_[size_t(body)];
    origin = {state.position, state.orientation, state.shape.get(), reach, slackFor(reach), {}, -1};
    origin.box = fat(body, origin.slack);
    origin.leaf = tree_.insert(origin.box, body);
}

void CandidateMemory::rebuild(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat) {
    tree_ = DynamicTree();
    tree_.reserve(int(bodies.size()));
    origin_.assign(bodies.size(), {});
    for (size_t i = 0; i < bodies.size(); ++i)
        if (bodies[i].shape) place(int(i), bodies[i], reach[i], fat);
    candidates_.clear();
    tree_.queryPairs([&](int a, int b) { candidates_.emplace_back(std::min(a, b), std::max(a, b)); });
    std::sort(candidates_.begin(), candidates_.end());
}

// Вышедшие тела — в дерево заново; их пары — запросом, у пары двух вышедших — от меньшего номера. Остальные пары
// прежние; оба списка упорядочены и не пересекаются, поэтому сливаются без повторов.
void CandidateMemory::repair(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat, const StepArray<int>& moved) {
    moved_.assign(bodies.size(), 0);
    for (const int i : moved) moved_[size_t(i)] = 1, tree_.remove(origin_[size_t(i)].leaf), place(i, bodies[size_t(i)], reach[size_t(i)], fat);
    StepArray<Pair> fresh;
    for (const int i : moved)
        tree_.query(origin_[size_t(i)].box, [&](int j) {
            if (j != i && (!moved_[size_t(j)] || i < j)) fresh.emplace_back(std::min(i, j), std::max(i, j));
        });
    std::sort(fresh.begin(), fresh.end());
    kept_.clear();
    for (const Pair& pair : candidates_)
        if (!moved_[size_t(pair.first)] && !moved_[size_t(pair.second)]) kept_.push_back(pair);
    candidates_.resize(kept_.size() + fresh.size());
    std::merge(kept_.begin(), kept_.end(), fresh.begin(), fresh.end(), candidates_.begin());
}

const std::vector<CandidateMemory::Pair>& CandidateMemory::update(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat, bool* changed) {
    if (changed) *changed = true;
    if (origin_.size() != bodies.size()) return rebuild(bodies, reach, fat), candidates_;
    StepArray<int> moved;
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].shape.get() != origin_[i].shape) return rebuild(bodies, reach, fat), candidates_;
        if (bodies[i].shape && !inside(bodies[i], origin_[i], reach[i])) moved.push_back(int(i));
    }
    if (!moved.empty()) repair(bodies, reach, fat, moved);
    if (changed) *changed = !moved.empty();
    return candidates_;
}

} // namespace kp
