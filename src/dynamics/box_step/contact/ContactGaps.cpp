// Точки перенесённых площадок для приборов. Решателю они не нужны — ему хватает зазоров, — поэтому мировые точки
// строятся только по запросу наблюдателя, из поз начала кадра.

#include <dynamics/box_step/BoxStep.h>
#include "../threads/FloatEnvironment.h"

#include <algorithm>
#include <stdexcept>

namespace kp {

void RecycledContactGaps::begin(const std::vector<Body>& bodies, size_t slots)
{
    m_current.resize(slots);
    m_observed = slots == 0;
    if (m_observed) return;
    if (!m_readers) m_readers = std::make_shared<std::mutex>();
    const auto floatMode = boxstep::FloatControl::read();
    m_control = {floatMode.control, floatMode.flags};
    m_poses.resize(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) m_poses[i] = {bodies[i].position, bodies[i].orientation};
}

// Дописывает точки в перенесённые пары без точек. Память и пары отсортированы по ключу — проход один.
// Режим чисел — тот, в котором шёл кадр, чтобы точки совпали с теми, что видел решатель.
void RecycledContactGaps::observe(const std::vector<ContactMemory>& memories, std::vector<ContactPair>& pairs) const
{
    if (!m_readers) return;
    const std::lock_guard<std::mutex> lock(*m_readers);
    if (m_observed) return;
    const boxstep::ScopedFloatControl frameMode({m_control[0], m_control[1]});
    size_t slot = 0;
    for (ContactPair& pair : pairs) {
        if (pair.recycledIndex < 0 || pair.manifold.count) continue;
        const PairFinder::Key key{pair.a, pair.b, pair.partA, pair.partB};
        while (slot < memories.size() && memories[slot].key < key) ++slot;
        if (slot == memories.size() || memories[slot].key != key) throw std::logic_error("missing recycled manifold");

        const ContactMemory& memory = memories[slot];
        const ManifoldAnchors& anchors = memory.anchors;
        const Transform& poseA = m_poses[pair.a];
        const Transform& poseB = m_poses[pair.b];
        const auto turnA = poseA.orientation * anchors.reference.turnA.conjugate();
        const auto turnB = poseB.orientation * anchors.reference.turnB.conjugate();
        for (int i = 0; i < memory.count; ++i) {
            const Vector3 half = (0.5 * anchors.gap[i]) * anchors.normal;
            pair.manifold.add({poseA.position + turnA.rotate(anchors.a[i]) - half, poseB.position + turnB.rotate(anchors.b[i]) + half,
                               at(size_t(pair.recycledIndex))[i], memory.features[i]});
        }
    }
    m_observed = true;
}

} // namespace kp
