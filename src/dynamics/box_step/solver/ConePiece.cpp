#include "ConePiece.h"
#include "../body/PoseIntegration.h"
#include "../contact/GripSpread.h"
#include "../lanes/ContactMath.h"
#include "../../time_stepping/ConeMath.h"

#include <algorithm>
#include <limits>

namespace kp::boxstep {
namespace {

using Twist = ConeSolver::Twist;

constexpr Real kPushFrom = Real(1.1) * kRestDepth; // м: мельче тела не раздвигаются
constexpr Real kDrift = Real(1e-4); // доля плеча: точки прошли дальше — зазоры и плечи сверяются с позами; плечо ушло дальше — оно ставится заново
constexpr Real kStill = Real(1e-5); // доля скорости от тяжести за кадр: остров медленнее — стоит
constexpr int kMost = 30, kLeast = 3; // шагов Ньютона за толчок: не больше — у малого куска, не меньше — у острова
constexpr size_t kWork = 3600;      // шагов Ньютона × тел за кадр: кадр ломающегося столбика ограничен
constexpr int kPatience = 2;        // отменённых толчков за кадр: дальше в задаче — все точки куска

// Касание со своими осями: точки и импульсы, которые оно держало в прошлом кадре.
struct HeldPatch {
    Vector3 axes[3];
    Lanes3 armA, armB, impulse;
    Lanes gap{}, live{}, y{}, z{}; // y, z — места точек вдоль касательных
    Real middleY = 0, middleZ = 0;
};

void fill(Lanes (&to)[3], const Symmetric<float>& s)
{
    to[0] = Lanes{s.xx, s.xy, s.xz, 0}, to[1] = Lanes{s.xy, s.yy, s.yz, 0}, to[2] = Lanes{s.xz, s.yz, s.zz, 0};
}

ConeBody bodyOf(const BodySolverData& data, const BodyState& state)
{
    ConeBody body;
    body.mass = 1 / Real(data.invMass);
    const Symmetric<float>& s = data.inverseInertia;
    fill(body.inverseInertia, s);
    const Matrix3x3 inertia = Matrix3x3{{{s.xx, s.xy, s.xz}, {s.xy, s.yy, s.yz}, {s.xz, s.yz, s.zz}}}.inverse();
    for (int k = 0; k < 3; ++k) body.inertia[k] = packed(inertia.rows[k]);
    body.velocity = {packed(real(state.v)), packed(real(state.w))};
    body.gain = {packed(real(data.dv)), packed(real(data.dw))}, body.damp = {all(data.dampV), all(data.dampW)};
    return body;
}

Lanes along(Vector3 axis, const Lanes3& arm) { return axis.x * arm.x + axis.y * arm.y + axis.z * arm.z; }

// Трение касания с прошлого кадра — его точкам. У одной нагруженной точки плеча нет, и момент ей не передать.
void giveGrip(const Contact& contact, HeldPatch& to)
{
    const Real total = sum(to.impulse.x);
    if (!(total > 0)) return;
    const Vector3 rub = real(contact.load.tangent);
    const Grip grip{rub.dot(to.axes[1]), rub.dot(to.axes[2]), contact.load.twist};
    const Lanes share = to.impulse.x * (1 / total);
    const Real middleY = sum(share * to.y), middleZ = sum(share * to.z);
    const Lanes y = to.y - middleY, z = to.z - middleZ, reach = y * y + z * z;
    const Real twist = grip.twist - ((middleY - to.middleY) * grip.z - (middleZ - to.middleZ) * grip.y);
    const GripReply reply = spreadGrip({share, y, z, contact.friction * total, sum(share * reach) > Real(1e-6) * sum(to.live * reach)}, {grip.y, grip.z, twist});
    to.impulse.y = reply.y, to.impulse.z = reply.z;
}

HeldPatch patchOf(const Contact& contact)
{
    HeldPatch to;
    // Оси — заново в двойной точности: жёсткость 1/ε раздувает перекос осей float (1e-7) до тысячных долей веса — импульс терялся.
    const Vector3 given = real(contact.normal), normal = (1 / given.length()) * given, t1 = tangentOf(normal);
    to.axes[0] = normal, to.axes[1] = t1.cross(normal), to.axes[2] = t1;
    for (int k = 0; k < contact.count; ++k) {
        const PointInput<float>& point = contact.points[size_t(k)];
        to.armA.x[k] = point.a.x, to.armA.y[k] = point.a.y, to.armA.z[k] = point.a.z;
        to.armB.x[k] = point.b.x, to.armB.y[k] = point.b.y, to.armB.z[k] = point.b.z;
        to.gap[k] = point.separation, to.live[k] = 1, to.impulse.x[k] = contact.load.normal[size_t(k)];
    }
    // Вес точки в центре касания — как у пачек (prepareMasses).
    const Lanes weight = to.live * kp::smaller(all(1), kp::larger(all(Real(1e-10)), 2 - to.gap / Real(0.02)));
    to.y = along(to.axes[1], to.armA), to.z = along(to.axes[2], to.armA);
    to.middleY = sum(weight * to.y) / sum(weight), to.middleZ = sum(weight * to.z) / sum(weight);
    giveGrip(contact, to);
    return to;
}

// Сдвиг и поворот тела на travel, м и рад, — как advancePose за подшаг.
void movePose(BodyState& state, const Twist& travel)
{
    state.deltaPosition = state.deltaPosition + narrow(unpacked(travel.linear));
    const auto change = product<float>({narrow(unpacked(Real(0.5) * travel.angular)), 0}, state.deltaRotation);
    state.deltaRotation = normalized<float>({state.deltaRotation.v + change.v, state.deltaRotation.w + change.w});
}

// На сколько плечи ушли с поворотом тела от начала кадра: R r − r = 2 (w t + v × t), t = v × r.
Lanes3 turnOf(const BodyState& state, const Lanes3& arm)
{
    const Lanes3 v = wide(packed(real(state.deltaRotation.v))), t = cross(v, arm);
    return all(2) * (all(state.deltaRotation.w) * t + cross(v, t));
}

} // namespace

bool ConePiece::run(const Piece& piece)
{
    m_piece = piece, m_cancelled = 0;
    build();
    const int substeps = m_frame.substeps, most = std::max(kLeast, stepsFor(substeps + 1));
    const auto step = [&](size_t i) { return all(m_frame.h) * m_solver.bodies()[i].velocity; };
    Real moved = 0; // м: путь самой быстрой точки за кадр
    for (int s = 0; s <= substeps;) {
        remember();
        if (const int idle = m_solver.coast(s, substeps)) {
            if (joined(size_t(s), true, [&](size_t i) { return m_solver.travel(i); })) continue;
            glide(1), moved += m_solver.passed(), s += idle;
            continue;
        }
        const bool moves = s < substeps;
        const Real part = s == 0 || !moves ? Real(0.5) : Real(1);
        if (m_path + m_solver.passed() / 2 > kDrift * m_size) follow();
        if (m_gyro) precess(part * m_frame.h);
        if (!moves && m_solver.lasts()) {
            limitSpeeds();
            if (m_watched) record(m_frame.ahead(), step); // мост сверяется с обоими кусками
            break;
        }
        m_solver.solve(part, moves, most);
        limitSpeeds();
        if (joined(moves ? size_t(s) : m_frame.ahead(), moves, step)) continue;
        if (moves) move(), moved += m_solver.passed();
        ++s;
    }
    // После последнего толчка: до следующего кадра разложение больше не понадобится.
    if (m_solver.deepest() < -kPushFrom) pushOut(most);
    const Real slowest = kStill * weightRate() * m_frame.time(); // м/с
    const bool held = !m_places.empty() && m_carriers.empty(); // стоит только то, что держит неподвижная опора
    const bool still = held && moved <= slowest * m_frame.time() && m_solver.passed() <= slowest * m_frame.h;
    finish(still), storeLoads();
    return still;
}

int ConePiece::stepsFor(int kicks) const { return std::min(kMost, std::max(1, int(kWork / (size_t(kicks) * count())))); }

void ConePiece::open(const Piece& piece)
{
    m_piece = piece;
    build();
    for (ConeBody& body : m_solver.bodies()) body.damp = {all(1), all(1)}; // затухание — в общем подшаге
}

void ConePiece::lend()
{
    if (m_path + m_solver.passed() / 2 > kDrift * m_size) m_solver.gather(), follow();
    const StepArray<Twist>& change = m_solver.change();
    for (size_t i = 0; i < count(); ++i) {
        BodyState& state = m_frame.states[bodyAt(i)];
        state.v = state.v + narrow(unpacked(change[i].linear)), state.w = state.w + narrow(unpacked(change[i].angular));
    }
}

void ConePiece::settle()
{
    const StepArray<Twist>& change = m_solver.change();
    for (size_t i = 0; i < count(); ++i) {
        const BodyState& state = m_frame.states[bodyAt(i)];
        ConeBody& body = m_solver.bodies()[i];
        body.velocity = Twist{packed(real(state.v)), packed(real(state.w))} - change[i] - body.gain; // силы и импульсы толчок прибавит сам
    }
    if (!m_solver.coastOnce(1, true)) m_solver.solve(1, true, stepsFor(m_frame.substeps));
    finish(false), drive();
}

void ConePiece::close()
{
    m_solver.gather();
    if (m_solver.deepest() < -kPushFrom) pushOut(stepsFor(m_frame.substeps));
    storeLoads();
}

void ConePiece::build()
{
    m_solver.clear(), m_inertia.clear(), m_places.clear(), m_carriers.clear(), m_gyro = false, m_watched = m_island.bridged();
    const size_t links = m_piece.linkEnd - m_piece.link;
    m_places.reserve(links), m_solver.patches().reserve(links);
    for (size_t i = 0; i < count(); ++i) addBody(bodyAt(i));
    for (size_t i = m_piece.link; i < m_piece.linkEnd; ++i) {
        const Link& link = m_island.links[i];
        if (link.taken) addPoints(int(i), link.taken, !m_frame.list.edges[size_t(link.contact)].pressed);
        m_watched |= link.open() != 0;
    }
    if (m_watched) // этап, который накат пройдёт разом, останется нулевым
        for (size_t stage = 0; stage < m_frame.stages(); ++stage)
            for (size_t i = 0; i < count(); ++i) m_island.move(stage, memberAt(i)) = {};
    if (m_frame.longer > 1) lengthen();
    assemble();
    // Ведомое тело могло повернуться: сверка — с первого подшага.
    m_path = m_carriers.empty() ? Real(0) : std::numeric_limits<Real>::infinity();
}

void ConePiece::addBody(size_t body)
{
    const BodySolverData& data = m_frame.list.data[body];
    const ConeBody& added = m_solver.bodies().emplace_back(bodyOf(data, m_frame.states[body]));
    Inertia& kept = m_inertia.emplace_back();
    for (int k = 0; k < 3; ++k) kept.own[k] = added.inertia[k], kept.inverse[k] = added.inverseInertia[k];
    m_gyro |= data.gyro;
}

void ConePiece::lengthen()
{
    const Real times = m_frame.longer;
    for (ConeBody& body : m_solver.bodies()) {
        body.gain = all(times) * body.gain;
        body.damp = {1 / (1 + times * (1 / body.damp.linear - 1)), 1 / (1 + times * (1 / body.damp.angular - 1))};
    }
    for (ConePatch& patch : m_solver.patches()) patch.impulse = all(times) * patch.impulse;
}

void ConePiece::assemble()
{
    for (size_t i = 0; i < m_places.size(); ++i) carry(m_places[i], m_solver.patches()[i].armA, m_solver.patches()[i].armB, m_solver.patches()[i]);
    m_solver.build(m_frame.h), m_size = std::numeric_limits<Real>::infinity();
    for (const ConeBody& body : m_solver.bodies()) m_size = std::min(m_size, body.radius > 0 ? body.radius : m_size);
}

// Точки points касания — в задачу: к точкам той же пары тел, пока в записи есть место.
void ConePiece::addPoints(int link, unsigned points, bool fresh)
{
    const Contact& contact = contactOf(link);
    const HeldPatch from = patchOf(contact);
    // Точка уходит по телу, по которому катится; закреплённая на обоих или ни на одном — по обоим, обратно массам.
    const Real massA = m_frame.list.data[size_t(contact.a())].invMass, massB = m_frame.list.data[size_t(contact.b())].invMass;
    const Real share = contact.pinnedA == contact.pinnedB ? massA / (massA + massB) : contact.pinnedA ? Real(0) : Real(1);
    for (int k = 0; k < contact.count; ++k) {
        if (!(points >> k & 1)) continue;
        if (m_places.empty() || m_places.back().a != contact.a() || m_places.back().b != contact.b() || m_solver.patches().back().count == 4) addRecord(m_island.links[size_t(link)]);
        Place& place = m_places.back();
        ConePatch& to = m_solver.patches().back();
        const int at = to.count++;
        const auto copy = [&](const Lanes3& source, Lanes3& target) { target.x[at] = source.x[k], target.y[at] = source.y[k], target.z[at] = source.z[k]; };
        for (int axis = 0; axis < 3; ++axis) to.axes[axis].x[at] = from.axes[axis].x, to.axes[axis].y[at] = from.axes[axis].y, to.axes[axis].z[at] = from.axes[axis].z;
        copy(from.armA, to.armA), copy(from.armB, to.armB), copy(from.impulse, to.impulse), copy(from.armA, place.armA), copy(from.armB, place.armB);
        to.gap[at] = place.gap[at] = from.gap[k], to.friction[at] = contact.friction, to.fresh[at] = fresh;
        to.pinnedA[at] = contact.pinnedA, to.pinnedB[at] = contact.pinnedB;
        place.live[at] = 1, place.share[at] = share, place.middleY[at] = from.middleY, place.middleZ[at] = from.middleZ;
        place.link[at] = link, place.point[at] = k;
    }
}

void ConePiece::addRecord(const Link& link)
{
    const Contact& contact = m_frame.list.contacts[size_t(link.contact)];
    ConePatch& patch = m_solver.patches().emplace_back();
    Place& place = m_places.emplace_back();
    place.a = contact.a(), place.b = contact.b(), place.carrierA = carrierOf(place.a), place.carrierB = carrierOf(place.b);
    patch.a = link.a < 0 ? -1 : m_island.members[size_t(link.a)].place, patch.b = link.b < 0 ? -1 : m_island.members[size_t(link.b)].place;
}

// Скорости — от самого тела: его состояние тем временем двигает общий подшаг.
int ConePiece::carrierOf(int body)
{
    const Body& from = m_frame.bodies[size_t(body)];
    if (!isDriven(from)) return -1;
    BodyState& carrier = m_carriers.emplace_back();
    carrier.v = narrow(from.linearVelocity()), carrier.w = narrow(from.angularVelocity()), carrier.deltaRotation.w = 1;
    return int(m_carriers.size()) - 1;
}

void ConePiece::remember()
{
    if (!m_watched) return;
    m_before.resize(count());
    for (size_t i = 0; i < count(); ++i) m_before[i] = m_solver.bodies()[i].velocity;
}

template<class MoveOf> void ConePiece::record(size_t stage, const MoveOf& moveOf)
{
    for (size_t i = 0; i < count(); ++i) {
        const Twist travel = moveOf(i);
        m_island.move(stage, memberAt(i)) = {__builtin_convertvector(travel.linear, Quad), __builtin_convertvector(travel.angular, Quad)};
    }
}

// Сошлись ли точки вне задачи за толчок, после которого тела сдвинуты на moveOf, м и рад: сошлись — толчок отменён, и они в задаче. stays —
// сдвиг не примерка.
template<class MoveOf> bool ConePiece::joined(size_t stage, bool stays, const MoveOf& moveOf)
{
    if (!m_watched) return false;
    record(stage, moveOf);
    if (!m_island.meet(m_piece, stage, 0)) {
        if (stays) m_island.advance(m_piece);
        return false;
    }
    const bool every = ++m_cancelled > kPatience;
    for (size_t i = m_piece.link; i < m_piece.linkEnd; ++i) {
        Link& link = m_island.links[i];
        if (const unsigned added = every ? link.open() : link.late) addPoints(int(i), added, true), link.taken |= added;
    }
    for (size_t i = 0; i < count(); ++i) m_solver.bodies()[i].velocity = m_before[i];
    assemble(), m_path = std::numeric_limits<Real>::infinity();
    return true;
}

// Скорость и ускорение точек от движения тел без массы.
void ConePiece::carry(const Place& place, const Lanes3& armA, const Lanes3& armB, ConePatch& to) const
{
    if (place.carrierA < 0 && place.carrierB < 0) return;
    to.carry = to.pull = Lanes3{};
    const auto add = [&](int carrier, const Lanes3& arm, const Lanes& sign, const Lanes& pinned) {
        if (carrier < 0) return;
        const BodyState& body = m_carriers[size_t(carrier)];
        const Lanes3 turn = wide(packed(real(body.w))), round = cross(turn, arm);
        to.carry = to.carry + sign * toAxes(to, wide(packed(real(body.v))) + round);
        to.pull = to.pull + sign * pinned * toAxes(to, cross(turn, round));
    };
    add(place.carrierA, armA, -place.live, to.pinnedA), add(place.carrierB, armB, place.live, to.pinnedB);
}

// Зазоры — по позам тел: поворот меняет их вторым порядком, и сложенные скорости этого не видят. Касание идёт за телами: сдвиг
// пары к середине подшага делится обратно массам, и дальше kDrift плеча они ставятся заново.
void ConePiece::follow()
{
    m_path = m_carriers.empty() ? Real(0) : std::numeric_limits<Real>::infinity();
    bool arms = false;
    for (size_t i = 0; i < m_places.size(); ++i) {
        Place& place = m_places[i];
        ConePatch& patch = m_solver.patches()[i];
        const BodyState &a = stateOf(place.a, place.carrierA), &b = stateOf(place.b, place.carrierB);
        const Lanes3 turnA = patch.pinnedA * turnOf(a, place.armA), turnB = patch.pinnedB * turnOf(b, place.armB), &normal = patch.axes[0];
        const Lanes3 slip = place.live * (wide(packed(real(b.deltaPosition - a.deltaPosition))) + (turnB - turnA));
        const Lanes away = dot(normal, slip);
        const Lanes3 rub = slip - away * normal;
        patch.gap = place.gap + away;
        // Точка поворачивается с телами; их проскальзывание делится обратно массам, круглое тело держит её под центром. Точка у тел общая
        // и стоит посередине зазора: он закрылся — она на обеих поверхностях, и трение пары моментов не создаёт.
        const Lanes3 closed = (Real(0.5) * away) * normal;
        const Lanes3 armA = place.armA + turnA + (1 - place.share) * rub + closed, armB = place.armB + turnB - place.share * rub - closed;
        const Lanes3 goneA = armA - patch.armA, goneB = armB - patch.armB;
        const Lanes gone = kp::larger(all(size_t(patch.a) < count()) * dot(goneA, goneA), all(size_t(patch.b) < count()) * dot(goneB, goneB));
        if (largest(place.live * gone) > kDrift * kDrift * m_size * m_size) patch.armA = armA, patch.armB = armB, arms = true;
        carry(place, armA, armB, patch);
    }
    if (arms) turnInertia();
    m_solver.moved(arms);
}

// Инерция поворачивается с телом, R I Rᵀ: иначе импульс, данный посреди кадра, меняет момент тела не на r × λ.
void ConePiece::turnInertia()
{
    for (size_t i = 0; i < count(); ++i) {
        const auto& q = m_frame.states[bodyAt(i)].deltaRotation;
        const Quaternion turn{q.w, q.v.x, q.v.y, q.v.z};
        const Lanes axes[3] = {packed(turn.rotate({1, 0, 0})), packed(turn.rotate({0, 1, 0})), packed(turn.rotate({0, 0, 1}))};
        const auto turned = [&](const Lanes (&from)[3], Lanes (&to)[3]) {
            const Lanes across[3] = {blend(axes, from[0]), blend(axes, from[1]), blend(axes, from[2])};
            for (int k = 0; k < 3; ++k) to[k] = all(axes[0][k]) * across[0] + all(axes[1][k]) * across[1] + all(axes[2][k]) * across[2];
        };
        ConeBody& body = m_solver.bodies()[i];
        turned(m_inertia[i].own, body.inertia), turned(m_inertia[i].inverse, body.inverseInertia);
    }
}

// Гироскопический момент — как у остальных тел (integrateVelocity), до сил подшага.
void ConePiece::precess(Real time)
{
    for (size_t i = 0; i < count(); ++i) {
        const size_t body = bodyAt(i);
        if (!m_frame.list.data[body].gyro) continue;
        BodySolverData free = m_frame.list.data[body];
        free.dv = free.dw = {}, free.dampV = free.dampW = 1, free.flight = false;
        BodyState state = m_frame.states[body];
        state.w = narrow(unpacked(m_solver.bodies()[i].velocity.angular));
        integrateVelocity(state, free, m_frame.bodies[body], float(time));
        m_solver.bodies()[i].velocity.angular = packed(real(state.w));
    }
}

void ConePiece::limitSpeeds()
{
    for (size_t i = 0; i < count(); ++i) {
        Twist& v = m_solver.bodies()[i].velocity;
        const Real linear = sum(v.linear * v.linear), angular = sum(v.angular * v.angular);
        const Real spin = spinLimit(m_frame.list.data[bodyAt(i)], m_frame.maxSpin);
        if (linear > Real(kMaxLinearSpeed) * kMaxLinearSpeed) v.linear *= Real(kMaxLinearSpeed) / sqrt(linear);
        if (angular > spin * spin) v.angular *= spin / sqrt(angular);
    }
}

void ConePiece::glide(Real share)
{
    for (size_t i = 0; i < count(); ++i) movePose(m_frame.states[bodyAt(i)], all(share) * m_solver.travel(i));
    m_path += m_solver.passed();
}

void ConePiece::move()
{
    for (size_t i = 0; i < count(); ++i) movePose(m_frame.states[bodyAt(i)], all(m_frame.h) * m_solver.bodies()[i].velocity);
    drive();
}

void ConePiece::drive()
{
    for (BodyState& carrier : m_carriers) integratePosition(carrier, float(m_frame.h), std::numeric_limits<float>::infinity());
    m_path += m_solver.passed();
}

void ConePiece::pushOut(int most)
{
    m_solver.part({kRestDepth, m_frame.step.pushSpeed * m_frame.time()}, most);
    if (!m_watched) return glide(1);
    record(m_frame.parting(), [&](size_t i) { return m_solver.travel(i); });
    const float share = m_island.share(m_piece, m_frame.parting());
    record(m_frame.parting(), [&](size_t i) { return all(share) * m_solver.travel(i); });
    glide(share);
}

// Наибольшая прибавка скорости от внешних сил, м/с².
Real ConePiece::weightRate()
{
    Real most = 0;
    for (const ConeBody& body : m_solver.bodies()) most = std::max(most, sum(body.gain.linear * body.gain.linear));
    return sqrt(most) / m_frame.h;
}

void ConePiece::finish(bool still)
{
    for (size_t i = 0; i < count(); ++i) {
        BodyState& state = m_frame.states[bodyAt(i)];
        const Twist& v = m_solver.bodies()[i].velocity;
        state.v = narrow(unpacked(v.linear)), state.w = narrow(unpacked(v.angular));
        if (still) state = BodyState{}, state.deltaRotation.w = 1;
    }
}

// Импульсы точек — касаниям: опора — по точкам, трение — силой и моментом вокруг нормали.
void ConePiece::storeLoads()
{
    m_rubs.assign(m_piece.linkEnd - m_piece.link, Rub{});
    for (size_t i = 0; i < m_places.size(); ++i) {
        const Place& place = m_places[i];
        const ConePatch& patch = m_solver.patches()[i];
        const Lanes3 impulse = all(1 / m_frame.longer) * patch.impulse, arm = toAxes(patch, place.armA); // в касании — за подшаг кадра
        const Lanes3 rub = impulse.y * patch.axes[1] + impulse.z * patch.axes[2];
        const Lanes twist = (arm.y - place.middleY) * impulse.z - (arm.z - place.middleZ) * impulse.y;
        for (int k = 0; k < patch.count; ++k) {
            contactOf(place.link[k]).load.normal[size_t(place.point[k])] = float(impulse.x[k]);
            Rub& to = m_rubs[size_t(place.link[k]) - m_piece.link];
            to.force += Vector3{rub.x[k], rub.y[k], rub.z[k]}, to.twist += twist[k];
        }
    }
    for (size_t i = m_piece.link; i < m_piece.linkEnd; ++i)
        if (const Rub& rub = m_rubs[i - m_piece.link]; m_island.links[i].taken) contactOf(int(i)).load.tangent = narrow(rub.force), contactOf(int(i)).load.twist = float(rub.twist);
}

} // namespace kp::boxstep
