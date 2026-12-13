#pragma once
// При касании совпадающих рёбер возможны разные нормали. Запоминаем показанную площадку
// каждой пары тел. Существование пары проверяем в текущих позах, в том числе при отрыве.
#include <collision/PairFinder.h>
#include <debug/DebugGeometry.h>
#include <algorithm>
#include <map>

class ContactOverlay {
public:
    void clear() { m_world = nullptr; }

    const kp::DebugGeometry& sample(const kp::World& world, bool raw = false) {
        if (m_world != &world || m_observed.size() != world.bodies().size()) {
            m_pairs.clear();
            m_observed.clear();
            m_markers = {};
            m_world = &world;
        }
        if (raw) {
            m_raw.points.clear();
            m_raw.lines.clear();
            m_raw.addContactMarkers(world);
            return m_raw;
        }
        const auto& bodies = world.bodies();
        if (m_observed.size() == bodies.size() &&
            std::equal(m_observed.begin(), m_observed.end(), bodies.begin(),
                       [](const Pose& saved, const kp::Body& body) { return saved.identical(Pose(body)); }))
            return m_markers;
        m_observed.clear();
        for (const auto& body : bodies) m_observed.emplace_back(body);
        update(world);
        return m_markers;
    }

private:
    struct Pose {
        kp::Transform transform;
        const kp::ConvexShape* shape = nullptr;
        const std::vector<kp::Body::Part>* parts = nullptr;
        kp::Real radius = 0;
        bool fixed = false;

        Pose() = default;
        explicit Pose(const kp::Body& b) : transform(b.pose()), shape(b.shape.get()), parts(b.parts.get()),
                                           radius(shape ? shape->boundingRadius() : 0), fixed(b.isStatic()) {}
        bool sameShape(const Pose& b) const { return shape == b.shape && parts == b.parts && radius == b.radius && fixed == b.fixed; }
        bool identical(const Pose& b) const {
            const auto p = transform.position - b.transform.position;
            const auto a = transform.orientation, q = b.transform.orientation;
            return sameShape(b) && p.x == 0 && p.y == 0 && p.z == 0 &&
                   a.w == q.w && a.x == q.x && a.y == q.y && a.z == q.z;
        }
        bool near(const Pose& b) const {
            // |Δp| + 2 R sin(θ/2) ограничивает смещение любой точки формы.
            // 0,1 мкм на тело, в 1000 раз меньше полосы касания. Отсчёт от последнего выбора стрелок.
            constexpr kp::Real tolerance = kp::kContactDistance / 1000;
            const auto turn = transform.orientation * b.transform.orientation.conjugate();
            const auto chord = 2 * radius * kp::Vector3{turn.x, turn.y, turn.z}.length();
            return sameShape(b) && (transform.position - b.transform.position).length() + chord <= tolerance;
        }
    };

    struct Patch {
        Pose a, b;
        kp::DebugGeometry markers;
        bool present = false, redraw = false;
    };
    void update(const kp::World& world) {
        for (auto& item : m_pairs) item.second.present = false;
        for (const auto& contact : kp::PairFinder(world.bodies(), world.gravity).pairs(0)) {
            if (!contact.inContact() || contact.manifold.count == 0) continue;
            auto& patch = m_pairs[{contact.a, contact.b}];
            if (!patch.present) {
                const auto& a = m_observed[size_t(contact.a)];
                const auto& b = m_observed[size_t(contact.b)];
                patch.redraw = patch.markers.points.empty() || !patch.a.near(a) || !patch.b.near(b);
                if (patch.redraw) {
                    patch.a = a;
                    patch.b = b;
                    patch.markers.points.clear();
                    patch.markers.lines.clear();
                }
                patch.present = true;
            }
            if (patch.redraw) patch.markers.add(contact.manifold);
        }
        m_markers.points.clear();
        m_markers.lines.clear();
        for (auto it = m_pairs.begin(); it != m_pairs.end();) {
            if (!it->second.present) {
                it = m_pairs.erase(it);
                continue;
            }
            const auto& patch = it->second.markers;
            m_markers.points.insert(m_markers.points.end(), patch.points.begin(), patch.points.end());
            m_markers.lines.insert(m_markers.lines.end(), patch.lines.begin(), patch.lines.end());
            ++it;
        }
    }
    const kp::World* m_world = nullptr;
    std::vector<Pose> m_observed;
    std::map<std::pair<int, int>, Patch> m_pairs;
    kp::DebugGeometry m_markers, m_raw;
};
