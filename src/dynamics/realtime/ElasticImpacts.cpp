#include "ElasticImpacts.h"

#include "body/PoseIntegration.h"
#include "dynamics/impacts/ImpactSequence.h"

#include <algorithm>

namespace kp {

void ElasticImpacts::strike() {
    const ImpactSequence impacts({m_frame.contacts, m_frame.states, m_frame.joints, m_frame.step, m_frame.dt});
    m_isMoved.resize(m_frame.states.size(), 0);
    for (size_t i = 0; i < m_isMoved.size(); ++i) m_isMoved[i] = impacts.isStruck(i);
    // Тело на сочленении остаётся на месте: связь потянула бы его назад.
    for (const Joint& joint : m_frame.joints) m_isMoved[size_t(joint.a)] = m_isMoved[size_t(joint.b)] = 0;

    moveContacts(impacts);
    moveBodies(impacts);
}

// Точки касания переставленных тел. В новом начале кадра тела на деле не были, и там они могут стоять друг в друге.
// Решатель принял бы это за глубину и вытолкнул их, поэтому зазор не берётся меньше прежнего или нуля.
void ElasticImpacts::moveContacts(const ImpactSequence& impacts) {
    ContactList& list = m_frame.contacts;
    for (size_t c = 0; c < list.edges.size(); ++c) {
        if (!isMoved(size_t(list.edges[c].a)) && !isMoved(size_t(list.edges[c].b))) continue;
        Contact& contact = list.contacts[c];
        m_contacts.push_back({c, contact.points});
        std::array<PointInput<float>, 4> moved = contact.points;
        const FlyingPairs::Instant frameStart = impacts.flying().instantAt(contact, 0);
        for (size_t k = 0; k < contact.pointCount; ++k) {
            const FlyingPairs::PointMotion motion = impacts.flying().motionAt(contact, k, frameStart);
            const float shallowest = std::min(0.0f, contact.points[k].separation);
            moved[k].armA = toFloat(motion.armA);
            moved[k].armB = toFloat(motion.armB);
            moved[k].separation = std::max(shallowest, float(motion.separation));
        }
        contact.points = moved;
    }
}

void ElasticImpacts::moveBodies(const ImpactSequence& impacts) {
    for (size_t i = 0; i < m_isMoved.size(); ++i) {
        if (!impacts.isStruck(i)) continue;
        const FreeFlight& flight = impacts.flying().flight(int(i));
        m_frame.states[i].linearVelocity = toFloat(flight.velocity);
        m_frame.states[i].angularVelocity = toFloat(flight.spin);
        if (!isMoved(i)) continue;

        Body& body = m_frame.bodies[i];
        m_bodies.push_back({i, body.position, body.orientation, toFloat(flight.shift), toFloat(flight.turn)});
        body.position += flight.shift;
        body.orientation = (flight.turn * body.orientation).unit();
        const bool isTouching = m_frame.bodyData[i].isTouching;
        m_frame.bodyData[i] = makeSolverData(body, m_frame.gravity, m_frame.step.h);
        m_frame.bodyData[i].isTouching = isTouching;
    }
}

void ElasticImpacts::restoreFrameStart() {
    for (const MovedBody& moved : m_bodies) {
        Body& body = m_frame.bodies[moved.index];
        body.position = moved.position;
        body.orientation = moved.orientation;
        BodyState& state = m_frame.states[moved.index];
        state.deltaPosition = moved.shift + state.deltaPosition;
        state.deltaRotation = normalized(product(state.deltaRotation, moved.turn));
    }
    for (const MovedContact& moved : m_contacts) m_frame.contacts.contacts[moved.index].points = moved.points;
}

} // namespace kp
