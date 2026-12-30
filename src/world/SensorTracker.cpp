#include "SensorTracker.hpp"

#include "collision/SceneQuery.hpp"

#include <algorithm>
#include <iterator>
#include <tuple>

namespace kp {
namespace {

bool isBefore(const SensorTracker::Visit& x, const SensorTracker::Visit& y) {
    const auto key = [](const SensorTracker::Visit& visit) {
        return std::make_tuple(int(visit.first), int(visit.second), visit.first.generation(),
                               visit.second.generation());
    };
    return key(x) < key(y);
}

// Подвижные тела внутри датчика. Составной датчик замечает любой своей частью.
void addVisitors(const World& world, const Body& sensor, BodyId id, std::vector<SensorTracker::Visit>& visits) {
    for (int p = 0; p < sensor.partCount(); ++p) {
        const Body part = sensor.part(p);
        for (const int place : overlapShape(world.bodies(), *part.shape, part.shapePose(), &sensor)) {
            const BodyId visitor = world.idAt(place);
            const Body& body = world.body(visitor);
            if (!body.hasInfiniteMass() || isDriven(body) || world.asleep(visitor)) visits.emplace_back(id, visitor);
        }
    }
}

} // namespace

SensorTracker::Changes SensorTracker::finishStep(const World& world) {
    std::vector<Visit> now;
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        const Body& body = world.bodies()[i];
        if (body.filter.isSensor && body.shape) addVisitors(world, body, world.idAt(int(i)), now);
    }
    std::sort(now.begin(), now.end(), isBefore);
    now.erase(std::unique(now.begin(), now.end()), now.end());

    Changes changes;
    std::set_difference(now.begin(), now.end(), m_last.begin(), m_last.end(), std::back_inserter(changes.entered),
                        isBefore);
    std::set_difference(m_last.begin(), m_last.end(), now.begin(), now.end(), std::back_inserter(changes.left),
                        isBefore);
    m_last = std::move(now);
    return changes;
}

} // namespace kp
