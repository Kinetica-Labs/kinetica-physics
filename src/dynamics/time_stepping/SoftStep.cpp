#include <math/StepMemory.h>
#include <dynamics/time_stepping/SoftStep.h>
#include "EquilibriumStep.h"
#include "PreparedNormals.h"
#include "StepForces.h"
#include "StepKinematics.h"

#include <dynamics/time_stepping/IslandNormals.h>
#include <dynamics/time_stepping/FrictionIslands.h>
#include <dynamics/time_stepping/DirectJoints.h>
#include <dynamics/time_stepping/MissedContacts.h>
#include <dynamics/time_stepping/PairReach.h>
#include <dynamics/time_stepping/SoftContact.h>
#include <dynamics/time_stepping/SoftJoint.h>
#include <dynamics/Integrator.h>
#include <math/WorkerPool.h>

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Состояния тел для решателя на начало кадра. У тела без массы отклик нулевой, а скорости — заданные
// (Body::drivenVelocity): у неподвижного это нули.
StepArray<SolverBody> solverBodiesOf(const std::vector<Body>& bodies) {
    StepArray<SolverBody> states(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        const Body& body = bodies[i];
        states[i].v = body.linearVelocity(), states[i].w = body.angularVelocity();
        if (body.isStatic()) continue;
        states[i].inverseMass = body.mass.inverseMass;
        states[i].inverseInertia = inverseInertiaInWorld(body);
    }
    return states;
}

// Контакт пары; у пары с неподвижным телом мягкость своя (staticSoft), как у Box3D.
struct ContactMaker {
    const std::vector<Body>& bodies;
    const StepArray<SolverBody>& states;
    Softness soft, staticSoft;
    Real h;
    bool fourPoints;

    // tracked — у круглых тел контакт заново ищет ближайшие точки внутри шага (SoftContact::follow).
    // known — силы пары с прошлого шага; у контакта, найденного посреди шага, их нет: тёплый старт
    // его импульсов к телам не прикладывал.
    SoftContact make(const ContactPair& pair, bool tracked, Span<ContactForces::Entry> known = {}) const {
        const bool fixed = bodies[size_t(pair.a)].isStatic() || bodies[size_t(pair.b)].isStatic();
        return SoftContact(pair, bodies, states, fixed ? staticSoft : soft, known, h, fourPoints, tracked);
    }
    // Контакты пар, у которых есть точки; owner — номер пары каждого контакта.
    StepArray<SoftContact> all(const std::vector<ContactPair>& pairs, const ContactForces& memory, StepArray<size_t>& owner) const {
        StepArray<SoftContact> contacts;
        contacts.reserve(pairs.size()), owner.reserve(pairs.size());
        const ContactForces::Entry* next = memory.begin();
        for (size_t p = 0; p < pairs.size(); ++p) {
            const ContactPair& pair = pairs[p];
            if (pair.manifold.count == 0 || (bodies[size_t(pair.a)].isStatic() && bodies[size_t(pair.b)].isStatic())) continue;
            const Span<ContactForces::Entry> known = memory.of({pair.a, pair.b, 0, pair.partA, pair.partB}, next);
            next = known.end();
            contacts.push_back(make(pair, true, known)), owner.push_back(p);
        }
        return contacts;
    }
};

// Наибольшая глубина, на которую вошли точки контакта, м; ноль — ни одна не вошла.
Real deepestOf(const SoftContact& contact) {
    Real depth = 0;
    for (size_t k = 0; k < contact.pointCount(); ++k) depth = std::max(depth, -contact.normalRow(k).gap);
    return depth;
}

using step_motion::momentumOf;

// job(i) для count независимых заданий: каждое пишет только в своё место, поэтому ответ от числа потоков
// не зависит. Раздаются пулу кусками — поток читает память подряд; малое число дешевле сделать на месте.
template <class Job> void eachOf(size_t count, const Job& job) {
    constexpr size_t kChunk = 32, kParallelChunks = 8;
    const size_t chunks = (count + kChunk - 1) / kChunk;
    if (chunks < kParallelChunks) {
        for (size_t i = 0; i < count; ++i) job(i);
        return;
    }
    WorkerPool::shared().run(chunks, [&](size_t k) {
        for (size_t i = k * kChunk; i < std::min(count, (k + 1) * kChunk); ++i) job(i);
    });
}

// Тела в движении внутри шага. origin и facing — позы начала кадра: от них считаются сдвиг и поворот,
// по которым контакт знает нынешний зазор. Позы и скорости перед последним сдвигом запоминаются:
// к ним шаг возвращается, если сдвиг приходится повторить (MissedContacts).
struct Moving {
    using Pose = step_motion::Pose;
    std::vector<Body>& bodies;
    StepArray<SolverBody>& states;
    StepArray<Pose> origin, before;
    StepArray<SolverBody> statesBefore;
    // Охватывающие радиусы подвижных тел — один раз за шаг: радиус лежит в форме, за указателем, и читать
    // его у каждого тела каждый подшаг значило ждать память. У неподвижного тела формы может не быть.
    StepArray<Real> radius;

    Moving(std::vector<Body>& all, StepArray<SolverBody>& solved) : bodies(all), states(solved), radius(all.size(), 0) {
        origin = poses();
        for (size_t i = 0; i < bodies.size(); ++i)
            if (states[i].inverseMass != 0 || (isDriven(bodies[i]) && bodies[i].shape)) radius[i] = bodies[i].boundingRadius();
    }
    // Какие тела движутся: скорость точки тела больше speed. Выталкивание вдавленных тел разгоняет их и в
    // покое: тогда второе решение нормалей нужно, чтобы снять эту скорость (без него тела, вдавленные на
    // 10 см, разлетались на 1,7 м/с).
    StepArray<char> stirred(Real speed) const {
        StepArray<char> fast(states.size(), 0);
        for (size_t i = 0; i < states.size(); ++i) fast[i] = (states[i].inverseMass != 0 || isDriven(bodies[i])) && states[i].v.length() + states[i].w.length() * radius[i] > speed;
        return fast;
    }
    StepArray<Pose> poses() const {
        StepArray<Pose> now(bodies.size());
        for (size_t i = 0; i < bodies.size(); ++i) now[i] = {bodies[i].position, bodies[i].angularMomentum, bodies[i].orientation};
        return now;
    }
    // Тела сдвигаются с найденными скоростями (step_motion::advanceBody — та же функция, что на видеокарте).
    void advanceFixed(Real h) {
        eachOf(bodies.size(), [&](size_t i) { step_motion::advanceBody(bodies[i], states[i], origin[i], h); });
    }
    void advance(Real h) {
        before = poses(), statesBefore = states;
        advanceFixed(h);
    }
    // Скорости решателя — в импульсы тел: по ним считают досягаемость PairReach и PairFinder.
    void sync() {
        for (size_t i = 0; i < bodies.size(); ++i)
            if (states[i].inverseMass != 0) bodies[i].linearMomentum = (1 / states[i].inverseMass) * states[i].v, bodies[i].angularMomentum = momentumOf(bodies[i], states[i].w);
    }
    void undo() {
        states = statesBefore;
        for (size_t i = 0; i < bodies.size(); ++i) bodies[i].position = before[i].position, bodies[i].angularMomentum = before[i].angularMomentum, bodies[i].orientation = before[i].orientation;
    }
};

// Связи сочленений по нынешним позам тел: запертые свободы — одной системой (DirectJoints),
// остальные — мягкими связями по одной. Строятся заново после каждого сдвига тел: проход без
// поправки идёт уже по новому положению, и следующий подшаг начинает с тех же связей. Половина
// импульса связи приходится на старое направление, половина — на новое; если оба прохода вести по
// старому, скорость каждый подшаг срезается на косинус поворота, и маятник теряет 2,5 % энергии в секунду.
struct JointRows {
    StepArray<SoftJoint> links;
    DirectJoints locked;
    std::vector<Bond> bonds;

    void build(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<SolverBody>& states, std::vector<std::vector<Real>>& memory, bool direct) {
        links.clear(), locked.clear();
        if (joints.size() != 0) bonds.reserve(6); // три поступательные и три вращательные связи
        for (size_t j = 0; j < joints.size(); ++j) {
            joints[j].writeBonds(bodies, bodies, bonds);
            if (memory[j].size() != bonds.size()) memory[j].assign(bonds.size(), 0);
            for (size_t k = 0; k < bonds.size(); ++k) {
                const Bond& bond = bonds[k];
                if (direct && !bond.soft && !bond.oneSided && (!bond.driven || bond.strength == std::numeric_limits<Real>::infinity())) {
                    locked.add(bond, &memory[j][k]);
                    continue;
                }
                const SoftJoint link(&bond, 1, states, &memory[j][k]);
                if (link.responds()) links.push_back(link);
            }
        }
        locked.assemble(states);
    }
    void warmStart(StepArray<SolverBody>& states) const {
        locked.warmStart(states);
        for (const SoftJoint& link : links) link.warmStart(states);
    }
    void solve(StepArray<SolverBody>& states, bool withBias, Real correction, Real h, const Softness& soft, Real pushSpeed) {
        locked.solve(states, withBias ? correction : 0, h);
        for (SoftJoint& link : links) link.solve(states, withBias, h, soft, pushSpeed);
    }
};

constexpr int kRechecks = 3; // сколько раз подшаг повторяет сдвиг, найдя пропущенные контакты

// Контакты шага и то, что пополняет их по ходу: пропущенные точки пар списка (MissedContacts) и
// пары, которых в списке не было (PairReach).
struct LiveContacts {
    StepArray<SoftContact>& contacts;
    IslandNormals& normals;
    MissedContacts& missed;
    PairReach& reach;
    const ContactMaker& maker;
    const JointSet& joints;
    Real pushSpeed, bounceSpeed, boundary;
    const StageObserver& observer;
    Vector3 gravity;
    bool supports;
    bool bounces; // есть ли тело с отскоком: без него проход отскока по контактам не нужен

    // true — какое-то тело выходит за досягаемость списка пар, и нашлись новые пары с точками контакта.
    bool discover(Moving& moving, Real h, Real remaining) {
        moving.sync();
        bool added = false;
        if (reach.exceeded(moving.bodies, h)) {
            for (const ContactPair& pair : reach.discover(moving.bodies, joints, remaining, boundary, h / remaining)) {
                missed.adopt(pair, moving.bodies, pair.manifold.count > 0);
                if (pair.manifold.count > 0) contacts.push_back(maker.make(pair, true)), added = true;
            }
        }
        if (reach.band > 0 && missed.activate(contacts, moving.bodies, moving.states, h, [&](const ContactPair& p) { return maker.make(p, true); })) added = true;
        return added;
    }
    // Нормали с поправкой положения и отскок точек, принявших удар.
    void impact(Moving& moving, Real h) {
        normals.solve(contacts, moving.bodies, moving.states, true, h, pushSpeed);
        if (!bounces) return;
        for (SoftContact& contact : contacts) contact.bounce(moving.states, bounceSpeed);
    }
    // После сдвига снимаем скорость выталкивания. Нулевой порог включает все тела.
    void relaxNormals(Moving& moving, Real h, Real restSpeed) {
        if (restSpeed == 0) {
            normals.solve(contacts, moving.bodies, moving.states, false, h, pushSpeed);
            return;
        }
        const auto stirred = moving.stirred(restSpeed);
        if (std::find(stirred.begin(), stirred.end(), 1) != stirred.end())
            normals.solve(contacts, moving.bodies, moving.states, false, h, pushSpeed, restSpeed > 0 ? &stirred : nullptr);
    }
    // Нормали с поправкой положения и сдвиг тел на h; remaining — время до конца обновления. Сдвиг
    // пробный: если после него нашлись пропущенные контакты, тела возвращаются и нормали решаются
    // снова, уже с ними.
    void solveAndMove(Moving& moving, Real h, Real remaining) {
        const MissedContacts::Maker untracked = [&](const ContactPair& pair) { return maker.make(pair, false); };
        for (int round = 0;; ++round) {
            impact(moving, h), notify(observer, StepStage::Normals);
            for (int k = 0; k < kRechecks && discover(moving, h, remaining); ++k) impact(moving, h);
            notify(observer, StepStage::Recheck);
            if (supports) normals.solveSupports(contacts, moving.bodies, moving.states, gravity, h);
            missed.forget(), moving.advance(h);
            StepArray<Real> depth(contacts.size());
            eachOf(contacts.size(), [&](size_t c) {
                SoftContact::prefetch(contacts, moving.states, c + SoftContact::kNear, c + SoftContact::kFar);
                if (reach.band <= 0) depth[c] = deepestOf(contacts[c]);
                contacts[c].follow(moving.states);
                if (reach.band > 0) depth[c] = deepestOf(contacts[c]);
            });
            for (size_t c = 0; c < contacts.size(); ++c) missed.note(c, depth[c]);
            notify(observer, StepStage::Motion);
            const size_t known = contacts.size();
            const bool found = round != kRechecks && missed.find(contacts, moving.bodies, moving.states, h, untracked);
            notify(observer, StepStage::Recheck);
            if (!found) break;
            moving.undo();
            eachOf(contacts.size(), [&](size_t c) { contacts[c].follow(moving.states); });
            for (size_t c = known; c < contacts.size(); ++c) contacts[c].matchTrial(moving.states, h);
        }
        reach.spend();
    }
};

void advanceChecked(const SoftStep& settings, Moving& moving, StepArray<SoftContact>& contacts, const ContactMaker& maker, const JointSet& joints,
                    JointRows& rows, std::vector<std::vector<Real>>& jointMemory, const Softness& jointSoft, MissedContacts& missed, PairReach& reach,
                    Vector3 gravity, Real h, Real biasRate, bool shockPropagation) {
    auto& states = moving.states;
    IslandNormals normals(settings.directContactRows, biasRate, settings.directIterations);
    LiveContacts live{contacts, normals, missed, reach, maker, joints, settings.pushSpeed, settings.bounceSpeed, settings.edgeSlop, settings.observer, gravity, shockPropagation,
                      std::any_of(moving.bodies.begin(), moving.bodies.end(), [](const Body& body) { return body.restitution != 0; })};
    notify(settings.observer, StepStage::Contacts);
    for (int substep = 0; substep < settings.substeps; ++substep) {
        step_motion::applyForces(states, moving.bodies, gravity, h);
        // Тёплый старт: накопленные импульсы прикладываются к новым скоростям.
        rows.warmStart(states);
        normals.levels.each(contacts, states, [&](size_t c) { contacts[c].warmStart(states); });
        notify(settings.observer, StepStage::WarmStart);
        rows.solve(states, true, settings.jointCorrection, h, jointSoft, settings.pushSpeed), notify(settings.observer, StepStage::Joints);
        live.solveAndMove(moving, h, (settings.substeps - substep) * h);
        rows.build(joints, moving.bodies, states, jointMemory, settings.directJoints);
        rows.solve(states, false, settings.jointCorrection, h, jointSoft, settings.pushSpeed), notify(settings.observer, StepStage::Joints);
        live.relaxNormals(moving, h, settings.restSpeed), notify(settings.observer, StepStage::Normals);
        if (settings.coupledFriction) solveFrictionIslands(contacts, states, rows.locked, rows.links, normals.levels, h, settings.rollingResistance);
        else normals.levels.each(contacts, states, [&](size_t c) { contacts[c].solveFriction(states, settings.rollingResistance); });
        notify(settings.observer, StepStage::Friction);
    }
}

// Постоянное число проходов для режима с упреждающей полосой. Сочленения
// сохраняют два решения по старой и новой позе, как в обычном шаге.
void advancePrepared(const SoftStep& settings, Moving& moving, StepArray<SoftContact>& contacts, const JointSet& joints,
                     JointRows& rows, std::vector<std::vector<Real>>& jointMemory, const Softness& jointSoft, Vector3 gravity, Real h) {
    PreparedNormals normals(contacts, moving.states);
    notify(settings.observer, StepStage::Contacts);
    for (int substep = 0; substep < settings.substeps; ++substep) {
        step_motion::applyForces(moving.states, moving.bodies, gravity, h);
        rows.warmStart(moving.states);
        for (auto& contact : contacts) contact.warmStart(moving.states);
        notify(settings.observer, StepStage::WarmStart);
        rows.solve(moving.states, true, settings.jointCorrection, h, jointSoft, settings.pushSpeed), notify(settings.observer, StepStage::Joints);
        normals.solve(moving.states, h, settings.pushSpeed, true);
        for (auto& contact : contacts) contact.bounce(moving.states, settings.bounceSpeed);
        notify(settings.observer, StepStage::Normals);
        moving.advanceFixed(h), normals.follow(moving.states), notify(settings.observer, StepStage::Motion);
        rows.build(joints, moving.bodies, moving.states, jointMemory, settings.directJoints);
        rows.solve(moving.states, false, settings.jointCorrection, h, jointSoft, settings.pushSpeed), notify(settings.observer, StepStage::Joints);
        normals.solve(moving.states, h, settings.pushSpeed, false), notify(settings.observer, StepStage::Normals);
        for (auto& contact : contacts) contact.solveFriction(moving.states, settings.rollingResistance);
        notify(settings.observer, StepStage::Friction);
    }
}

// Конец шага: скорости решателя — в импульсы тел, накопленные импульсы контактов — в память.
void finish(std::vector<Body>& bodies, const StepArray<SolverBody>& states, const StepArray<SoftContact>& contacts, ContactForces& memory, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i)
        if (states[i].inverseMass != 0) bodies[i].linearMomentum = (1 / states[i].inverseMass) * states[i].v, bodies[i].angularMomentum = momentumOf(bodies[i], states[i].w);
    memory.clear();
    for (const SoftContact& contact : contacts) contact.remember(memory, h);
}

} // namespace

void SoftStep::step(std::vector<Body>& bodies, const std::vector<ContactPair>& pairs, const JointSet& joints, Vector3 gravity, Real dt, ContactForces& contactMemory,
                    std::vector<std::vector<Real>>& jointMemory, bool shockPropagation) const {
    const Real h = dt / substeps;
    const Real hertz = std::min(contactHertz, Real(0.125) / h);
    const Softness soft = Softness::make(hertz, contactDamping, h), staticSoft = Softness::make(2 * hertz, contactDamping / 2, h);
    const Softness jointSoft = Softness::make(std::min(jointHertz, Real(0.25) / h), jointDamping, h);
    for (const Joint& joint : joints) joint.applyDrive(bodies, dt);
    StepArray<SolverBody> states = solverBodiesOf(bodies);
    if (reuseEquilibrium && advanceIfBalanced(*this, bodies, pairs, joints, gravity, h, contactMemory, jointMemory, states)) return;
    const ContactMaker maker{bodies, states, soft, staticSoft, h, fourContactPoints};
    StepArray<size_t> owner;
    StepArray<SoftContact> contacts = maker.all(pairs, contactMemory, owner);
    Moving moving(bodies, states);
    jointMemory.resize(joints.size());
    JointRows rows;
    rows.build(joints, bodies, states, jointMemory, directJoints);
    if (speculativeDistance > 0 && !coupledFriction) {
        // Горизонт списка — весь интервал. Готовим пересекаемые опорные плоскости один раз.
        const auto pending = [](const ContactPair& p) { return p.manifold.count == 0 && p.manifold.normal.lengthSquare() > 0; };
        if (std::any_of(pairs.begin(), pairs.end(), pending)) {
            MissedContacts missed(pairs, bodies, std::move(owner), recheckDepth, edgeSlop, speculativeDistance);
            missed.activate(contacts, bodies, states, dt, [&](const ContactPair& p) { return maker.make(p, true); });
        }
        advancePrepared(*this, moving, contacts, joints, rows, jointMemory, jointSoft, gravity, h);
    } else {
        MissedContacts missed(pairs, bodies, std::move(owner), recheckDepth, edgeSlop, speculativeDistance);
        PairReach reach(bodies, pairs, gravity, dt, recheckDepth / 2);
        reach.band = speculativeDistance;
        advanceChecked(*this, moving, contacts, maker, joints, rows, jointMemory, jointSoft, missed, reach, gravity, h, soft.biasRate, shockPropagation);
    }
    finish(bodies, states, contacts, contactMemory, h), notify(observer, StepStage::Memory);
}

} // namespace kp
