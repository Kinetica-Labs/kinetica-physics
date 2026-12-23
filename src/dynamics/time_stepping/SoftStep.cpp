#include <math/StepMemory.h>
#include <dynamics/time_stepping/SoftStep.h>
#include "EquilibriumStep.h"
#include "Impacts.h"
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

    const Softness& softOf(const ContactPair& pair) const { return bodies[size_t(pair.a)].isStatic() || bodies[size_t(pair.b)].isStatic() ? staticSoft : soft; }
    // Контакт, найденный посреди шага: сил с прошлого шага у него нет — тёплый старт его импульсов к телам не прикладывал.
    // tracked — у круглых тел контакт заново ищет ближайшие точки внутри шага (SoftContact::follow).
    SoftContact make(const ContactPair& pair, bool tracked) const { return SoftContact(pair, bodies, states, softOf(pair), {}, h, fourPoints, tracked); }
    // Контакты пар, у которых есть точки, с силами пары с прошлого шага; owner — номер пары каждого контакта, arms — его плечи
    // для проверки опор (IslandNormals::Reach). Контакт строится сразу на своём месте: копия стоила 712 байт на пару.
    StepArray<SoftContact> all(const std::vector<ContactPair>& pairs, const ContactForces& memory, StepArray<size_t>& owner, StepArray<IslandNormals::Reach>& arms) const {
        StepArray<SoftContact> contacts;
        contacts.reserve(pairs.size()), owner.reserve(pairs.size()), arms.reserve(pairs.size());
        const ContactForces::Entry* next = memory.begin();
        for (size_t p = 0; p < pairs.size(); ++p) {
            const ContactPair& pair = pairs[p];
            if (pair.manifold.count == 0 || (bodies[size_t(pair.a)].isStatic() && bodies[size_t(pair.b)].isStatic())) continue;
            const Span<ContactForces::Entry> known = memory.of({pair.a, pair.b, 0, pair.partA, pair.partB}, next);
            next = known.end();
            contacts.emplace_back(pair, bodies, states, softOf(pair), known, h, fourPoints, true), owner.push_back(p);
            arms.push_back(IslandNormals::Reach::of(pair, bodies[size_t(pair.a)].position, bodies[size_t(pair.b)].position));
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
constexpr size_t kChunk = 32, kParallelChunks = 8;
template <class Job> void eachOf(size_t count, const Job& job) {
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
    void advance(Real h) {
        before = poses(), statesBefore = states;
        eachOf(bodies.size(), [&](size_t i) { step_motion::advanceBody(bodies[i], states[i], origin[i], h); });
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
    // Свободы — привод, пружина, предел, трение — до запертых связей, как b3SolveRevoluteJoint у Box3D: последним идёт прямое
    // решение, и скорости подшага держат точку сочленения. В обратном порядке привод с конечной силой раскачивал плечо.
    void solve(StepArray<SolverBody>& states, bool withBias, Real correction, Real h, const Softness& soft, Real pushSpeed) {
        for (SoftJoint& link : links) link.solve(states, withBias, h, soft, pushSpeed);
        locked.solve(states, withBias ? correction : 0, h);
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
    int impactSweeps;
    Real supportRatio;
    const StepArray<IslandNormals::Reach>& arms;
    bool stale = false; // после последнего сдвига тел контакты за ними ещё не шли (SoftContact::follow)

    // true — какое-то тело выходит за досягаемость списка пар, и нашлись новые пары с точками контакта.
    bool discover(Moving& moving, Real h, Real remaining) {
        moving.sync();
        if (!reach.exceeded(moving.bodies, h)) return false;
        bool added = false;
        for (const ContactPair& pair : reach.discover(moving.bodies, joints, remaining, boundary)) {
            missed.adopt(pair, moving.bodies, pair.manifold.count > 0);
            if (pair.manifold.count > 0) contacts.push_back(maker.make(pair, true)), added = true;
        }
        return added;
    }
    // Удары упругих пар — перед каждым решением нормалей: оно останавливает и тела, которые сойдутся лишь за следующий подшаг, а
    // отскок остановленной пары терялся, если на этом кончалось обновление контактов.
    void strikeInTurn(Moving& moving, Real h) {
        if (bounces) Impacts{h, bounceSpeed, impactSweeps}.propagate(contacts, moving.states);
    }
    // Трение, которое не держит проход по парам, — вместе с опорой и до сдвига тел: иначе рывок уносит лёгкое тело раньше, чем
    // трение его остановит, а накопленный импульс толкает обратно.
    void grip(Moving& moving, bool withBias, Real h) {
        normals.grip(contacts, moving.bodies, moving.states, withBias, h, pushSpeed, supportRatio);
    }
    // Нормали с поправкой положения и отскок точек, принявших удар.
    void impact(Moving& moving, Real h) {
        strikeInTurn(moving, h);
        normals.solve(contacts, moving.bodies, moving.states, true, h, pushSpeed);
        grip(moving, true, h);
        if (!bounces) return;
        for (SoftContact& contact : contacts) contact.bounce(moving.states, bounceSpeed);
    }
    // Контакты идут за телами, если после сдвига ещё не шли.
    void catchUp(Moving& moving) {
        if (stale) eachOf(contacts.size(), [&](size_t c) { SoftContact::prefetch(contacts, moving.states, c + SoftContact::kNear, c + SoftContact::kFar), contacts[c].follow(moving.states); });
        stale = false;
    }
    // После сдвига снимаем скорость выталкивания. Нулевой порог включает все тела.
    void relaxNormals(Moving& moving, Real h, Real restSpeed) {
        if (restSpeed == 0) {
            catchUp(moving), strikeInTurn(moving, h), normals.solve(contacts, moving.bodies, moving.states, false, h, pushSpeed);
            return;
        }
        const auto stirred = moving.stirred(restSpeed);
        if (std::find(stirred.begin(), stirred.end(), 1) != stirred.end())
            catchUp(moving), strikeInTurn(moving, h), normals.solve(contacts, moving.bodies, moving.states, false, h, pushSpeed, restSpeed > 0 ? &stirred : nullptr);
    }
    // Трение пар. Контакт, который после сдвига ещё не шёл за телами, идёт за ними здесь же, перед своим трением: follow читает
    // только сдвиги и повороты тел и пишет в свой контакт, трение их не меняет, поэтому ответ тот же, что у двух проходов, а
    // память контактов читается один раз. Так идёт проход одним потоком; потоками follow идёт своим проходом, как прежде.
    void rub(Moving& moving, Real h, Real rollingArm) {
        const bool together = stale && normals.springs.empty() && (WorkerPool::shared().threads() == 1 || (contacts.size() + kChunk - 1) / kChunk < kParallelChunks);
        if (!together) catchUp(moving);
        stale = false;
        normals.rub(contacts, moving.states, h, rollingArm, together);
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
            if (supports) normals.solveSupports(contacts, arms, moving.bodies, moving.states, gravity, h);
            moving.advance(h), normals.springs.moved();
            // Пропущенным контактам взяться неоткуда (последний круг или MissedContacts::calm): перепроверки нет, и за телами
            // контакты пойдут позже — перед вторым решением нормалей (catchUp) или одним проходом с трением (rub).
            stale = round == kRechecks || missed.calm(moving.states, h);
            if (!stale) followAndNote(moving);
            notify(observer, StepStage::Motion);
            const size_t known = contacts.size();
            const bool found = !stale && missed.find(contacts, moving.bodies, untracked);
            notify(observer, StepStage::Recheck);
            if (!found) break;
            moving.undo();
            eachOf(contacts.size(), [&](size_t c) { contacts[c].follow(moving.states); });
            for (size_t c = known; c < contacts.size(); ++c) contacts[c].matchTrial(moving.states, h);
        }
        reach.spend();
    }
    // Контакты идут за телами; глубина каждой пары до этого — перепроверке (MissedContacts::note).
    void followAndNote(Moving& moving) {
        missed.forget();
        StepArray<Real> depth(contacts.size()); // глубина до пересчёта: её записывает общий проход ниже
        eachOf(contacts.size(), [&](size_t c) { SoftContact::prefetch(contacts, moving.states, c + SoftContact::kNear, c + SoftContact::kFar), depth[c] = deepestOf(contacts[c]), contacts[c].follow(moving.states); });
        for (size_t c = 0; c < contacts.size(); ++c) missed.note(c, depth[c]);
    }
};

// Конец шага: скорости решателя — в импульсы тел, накопленные импульсы контактов — в память.
void finish(std::vector<Body>& bodies, const StepArray<SolverBody>& states, const StepArray<SoftContact>& contacts, ContactForces& memory, Real h) {
    for (size_t i = 0; i < bodies.size(); ++i)
        if (states[i].inverseMass != 0) bodies[i].linearMomentum = (1 / states[i].inverseMass) * states[i].v, bodies[i].angularMomentum = momentumOf(bodies[i], states[i].w);
    memory.clear();
    for (const SoftContact& contact : contacts) contact.remember(memory, h);
    memory.order();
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
    StepArray<IslandNormals::Reach> arms;
    StepArray<SoftContact> contacts = maker.all(pairs, contactMemory, owner, arms);
    MissedContacts missed(pairs, bodies, owner, recheckDepth, edgeSlop);
    PairReach reach(bodies, pairs, gravity, dt, recheckDepth / 2);
    Moving moving(bodies, states);
    jointMemory.resize(joints.size());
    JointRows rows;
    rows.build(joints, bodies, states, jointMemory, directJoints);
    IslandNormals normals(directContactRows, soft.biasRate, directIterations, rollingResistance, coupledFriction);
    LiveContacts live{contacts, normals, missed, reach, maker, joints, pushSpeed, bounceSpeed, edgeSlop, observer, gravity, shockPropagation,
                      std::any_of(bodies.begin(), bodies.end(), [](const Body& body) { return body.restitution != 0; }), impactSweeps, supportRatio, arms};
    notify(observer, StepStage::Contacts);
    for (int substep = 0; substep < substeps; ++substep) {
        step_motion::applyForces(states, bodies, gravity, h);
        // Тёплый старт: накопленные импульсы прикладываются к новым скоростям.
        rows.warmStart(states);
        normals.warmStart(contacts, bodies, states, joints, pushSpeed);
        notify(observer, StepStage::WarmStart);
        rows.solve(states, true, jointCorrection, h, jointSoft, pushSpeed), notify(observer, StepStage::Joints);
        live.solveAndMove(moving, h, (substeps - substep) * h);
        rows.build(joints, bodies, states, jointMemory, directJoints);
        rows.solve(states, false, jointCorrection, h, jointSoft, pushSpeed), notify(observer, StepStage::Joints);
        live.relaxNormals(moving, h, restSpeed), notify(observer, StepStage::Normals);
        if (coupledFriction) live.catchUp(moving), solveFrictionIslands(contacts, states, rows.locked, rows.links, normals.levels, h, rollingResistance);
        else live.rub(moving, h, rollingResistance), live.grip(moving, false, h);
        notify(observer, StepStage::Friction);
    }
    finish(bodies, states, contacts, contactMemory, h), notify(observer, StepStage::Memory);
}

} // namespace kp
