#include "FrameData.hpp"

#include "body/PoseIntegration.hpp"
#include "dynamics/Integrator.hpp"
#include "dynamics/Islands.hpp"
#include "dynamics/RestingIslands.hpp"

#include <algorithm>

namespace kp {
namespace {

SubstepSettings substepSettings(const StepSettings& settings, float h) {
    SubstepSettings step;
    step.h = h;
    step.inverseH = 1.0f / h;
    step.pushSpeed = float(settings.pushSpeed);
    step.bounceSpeed = float(settings.bounceSpeed);
    step.rollingResistance = float(settings.rollingResistance);
    step.jointHz = float(settings.jointHertz);
    step.jointDamping = float(settings.jointDamping);
    step.relaxIterations = std::max(1, settings.relaxIterations);
    step.impactSweeps = std::max(0, settings.impactSweeps);
    return step;
}

} // namespace

FrameData::FrameData(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt,
                     const StepSettings& settings, const StageObserver& observer, ContactSearch::FrameContacts& found)
    : bodies(bodies),
      joints(joints),
      settings(settings),
      observer(observer),
      gravity(gravity),
      dt(dt),
      substeps(std::max(1, settings.substeps)),
      maxSpin(0.25f * float(kPi) / float(dt)),
      step(substepSettings(settings, float(dt) / float(substeps))),
      states(bodies.size()),
      bodyData(bodies.size()),
      contacts{found.contacts, found.edges, bodyData} {
    if (gravity.lengthSquare() > 0) up = toFloat((-1 / gravity.length()) * gravity);
}

// Скорости берутся сразу в разумных пределах. Лёгкое тело от взрыва получает десятки тысяч м/с и сотни тысяч рад/с, а
// касания, трение и гироскопический момент возводят их в квадрат и в четвёртую степень: во float это переполнение и
// «не число» раньше, чем тело сдвинулось бы. Удар пули остаётся настоящим: она медленнее kFastestImpact.
void FrameData::readVelocities(StageRunner runner) {
    constexpr float kFastestImpact = 4000.0f; // м/с
    runner.run(FrameStage::States, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            BodyState& state = states[i];
            state.linearVelocity = toFloat(bodies[i].linearVelocity());
            state.angularVelocity = toFloat(bodies[i].angularVelocity());
            state.deltaRotation.scalarPart = 1;
            capSpeed(state.linearVelocity, kFastestImpact);
            capSpeed(state.angularVelocity, kFastestSpin);
        }
    });
}

// Может ли хоть одна точка касания сомкнуться за время duration, с. Лёгкое звено натянутой цепи разворачивается быстрее
// кадра, поэтому важна величина относительной скорости, а не её направление в начале кадра; запас — на её рост.
static bool mayCloseWithin(const Contact& contact, const StepArray<BodyState>& states, float duration) {
    constexpr float kSpeedReserve = 1.5f;
    const BodyState& a = states[contact.a()];
    const BodyState& b = states[contact.b()];
    for (int k = 0; k < contact.pointCount; ++k) {
        const auto& point = contact.points[k];
        const Float3 apart = relativePointVelocity(a, point.armA, b, point.armB);
        if (point.separation < 0) return true;
        const float reach = kSpeedReserve * duration;
        if (point.separation * point.separation < reach * reach * apart.dot(apart)) return true;
    }
    return false;
}

void FrameData::setBodyData(const Islands& islands, const RestingIslands& resting, StageRunner runner) {
    runner.run(FrameStage::Properties, bodies.size(), kParallelBodies, 32, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            BodySolverData& data = bodyData[i];
            if (resting.hasResting() && resting.isResting(int(i))) {
                states[i] = {};
                states[i].deltaRotation.scalarPart = 1;
                data.linearDampingFactor = data.angularDampingFactor = 1;
                continue;
            }
            data = makeSolverData(bodies[i], gravity, step.h);
            data.isFlying = data.isDynamic && !islands.hasContacts(int(i));
        }
    });

    if (joints.size() > 0) markTouchingIslands(islands);

    // Летит тело без касаний и сочленений: решатель его не трогает, и сдвиг за подшаг берётся по параболе.
    // Отпущенная привязь ничего не держит, и полёту она не помеха.
    for (const Joint& joint : joints) {
        if (!joint.holds()) continue;
        bodyData[joint.a].isFlying = false;
        bodyData[joint.b].isFlying = false;
    }

    // Воздух (Body::airDrag) входит средней за кадр силой: у летящего тела скорость конца кадра выходит точной.
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        if (body.airDrag == 0 || !bodyData[i].isDynamic) continue;
        const Vector3 pull = gravity + body.mass.inverseMass * body.force;
        const Vector3 lost = bodyData[i].isFlying ? flyThroughAir(body, pull, dt).gain - dt * pull
                                                  : slowedByAir(body, body.linearVelocity(), dt);
        bodyData[i].linearGain = bodyData[i].linearGain + toFloat((Real(1) / substeps) * lost);
    }
}

// Касание с зазором, который за кадр не закроется, на тела не действует: цепочка сочленений считается без него. У двух
// звеньев судить об этом заранее нельзя: натяжение за кадр сводит и те, что стояли друг против друга, — поэтому рядом
// значит касаются.
void FrameData::markTouchingIslands(const Islands& islands) {
    StepArray<char> isLinked(bodies.size(), 0);
    for (const Joint& joint : joints) isLinked[joint.a] = isLinked[joint.b] = 1;

    StepArray<char> isTouching(bodies.size(), 0);
    for (size_t c = 0; c < contacts.edges.size(); ++c) {
        const ContactEdge& edge = contacts.edges[c];
        if (!edge.isActive()) continue;
        const bool areBothLinks = isLinked[edge.a] && isLinked[edge.b];
        if (areBothLinks || edge.hadImpulse || mayCloseWithin(contacts.contacts[c], states, float(dt)))
            isTouching[islands.of(edge)] = 1;
    }
    for (size_t i = 0; i < bodies.size(); ++i) bodyData[i].isTouching = isTouching[islands.of(int(i))];
}

} // namespace kp
