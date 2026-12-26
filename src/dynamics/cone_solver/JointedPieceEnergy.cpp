#include "JointedPieceEnergy.hpp"

#include "ConeMath.hpp"
#include "body/PoseIntegration.hpp"
#include "dynamics/linkage/LinkageEnergy.hpp"

#include <algorithm>

namespace kp {
namespace {

// ½ m v² + ½ ω · I ω, Дж. Инерция — настоящая, а не поднятая натяжением.
Real kineticEnergy(const Body& body, Quaternion orientation, Vector3 velocity, Vector3 spin) {
    const Vector3 local = orientation.rotateInverse(spin);
    const Vector3 inverse = body.mass.inverseInertia;
    const auto turning = [](Real rate, Real inverseMoment) {
        return inverseMoment > 0 ? rate * rate / inverseMoment : 0;
    };
    return (velocity.dot(velocity) / body.mass.inverseMass + turning(local.x, inverse.x) + turning(local.y, inverse.y) +
            turning(local.z, inverse.z)) / 2;
}

// Энергия куска за кадр, Дж.
struct EnergyBalance {
    Real before = 0, after = 0, work = 0;
    Real scale = 0; // силы кадра на длине сочленений: масштаб энергии, когда скорости малы
};

EnergyBalance balanceOf(const ConeFrame& frame, const IslandGraph& island, const Piece& piece,
                        const StepArray<ConeBody>& solved) {
    EnergyBalance balance;
    Real pull = 0;
    for (size_t i = 0; i < piece.bodyCount(); ++i) {
        const size_t index = size_t(island.members[island.memberOf(piece, i)].body);
        const Body& body = frame.bodies[index];
        const BodyState& state = frame.states[index];
        const ConeBody& end = solved[i];
        const Vector3 velocity = toReal(state.linearVelocity);
        const Vector3 spin = toReal(state.angularVelocity);
        const Vector3 endVelocity = unpacked(end.velocity.linear);
        const Vector3 endSpin = unpacked(end.velocity.angular);
        const FloatRotation turned = product(state.deltaRotation, toFloat(body.orientation));
        const Quaternion endPose{turned.scalarPart, turned.vectorPart.x, turned.vectorPart.y, turned.vectorPart.z};
        const Vector3 force = (end.mass / frame.h) * unpacked(end.gain.linear);
        const Vector3 torque = (1 / frame.h) * unpacked(combineRows(end.inertia, end.gain.angular));
        balance.before += kineticEnergy(body, body.orientation, velocity, spin);
        balance.after += kineticEnergy(body, endPose, endVelocity, endSpin);
        balance.work += force.dot(toReal(state.deltaPosition)) + frame.duration() / 2 * torque.dot(spin + endSpin);
        pull += force.length();
    }
    Real length = 0;
    for (size_t j = piece.jointBegin; j < piece.jointEnd; ++j) {
        const PointLockRow& row = (*frame.jointRows)[island.joints[j].row];
        length += toReal(row.armA).length() * row.isDynamicA + toReal(row.armB).length() * row.isDynamicB;
    }
    balance.scale = pull * length;
    return balance;
}

// Что держит кусок извне: ничего, неподвижное тело или тело, которое движется само и потому совершает работу.
enum class Anchor { none, fixed, driven };

Anchor anchorOf(const ConeFrame& frame, const IslandGraph& island, const Piece& piece) {
    Anchor anchor = Anchor::none;
    const auto see = [&](int memberA, int a, int memberB, int b) {
        if (memberA >= 0 && memberB >= 0) return;
        const bool moves = isDriven(frame.bodies[size_t(memberA < 0 ? a : b)]);
        anchor = std::max(anchor, moves ? Anchor::driven : Anchor::fixed);
    };
    for (size_t j = piece.jointBegin; j < piece.jointEnd; ++j) {
        const PointLockRow& row = (*frame.jointRows)[island.joints[j].row];
        see(island.joints[j].a, row.a, island.joints[j].b, row.b);
        if (row.isPowered) anchor = Anchor::driven; // привод совершает работу
    }
    for (size_t e = piece.edgeBegin; e < piece.edgeEnd; ++e) {
        const Contact& contact = frame.list.contacts[island.edges[e].contact];
        see(island.edges[e].a, contact.a(), island.edges[e].b, contact.b());
    }
    return anchor;
}

// Касаются ли друг друга тела самого куска: звенья цепи между собой, а не звено и пол.
bool hasInnerContact(const IslandGraph& island, const Piece& piece) {
    for (size_t e = piece.edgeBegin; e < piece.edgeEnd; ++e)
        if (island.edges[e].a >= 0 && island.edges[e].b >= 0) return true;
    return false;
}

// Прибавляет change, Дж, движению относительно опоры, а у летящего куска — относительно центра масс. Общий множитель
// ни сочленений, ни касаний не нарушает.
void changeEnergy(StepArray<ConeBody>& bodies, bool isFlying, Real energy, Real change) {
    Real mass = 0;
    Lanes momentum{};
    for (const ConeBody& body : bodies) {
        if (!isFlying) break;
        mass += body.mass;
        momentum += body.mass * body.velocity.linear;
    }
    const Lanes common = mass > 0 ? (1 / mass) * momentum : Lanes{};
    const Real relative = energy - mass * sum(common * common) / 2;
    const Real kept = relative > 0 && relative + change > 0 ? sqrt(1 + change / relative) : 0;
    for (ConeBody& body : bodies) {
        body.velocity.linear = kept * body.velocity.linear + (1 - kept) * common;
        body.velocity.angular *= kept;
    }
}

} // namespace

void correctEnergy(const ConeFrame& frame, const IslandGraph& island, const Piece& piece, const OutsideWork& outside,
                   StepArray<ConeBody>& solved) {
    const Anchor anchor = anchorOf(frame, island, piece);
    if (anchor == Anchor::driven) return;

    const EnergyBalance balance = balanceOf(frame, island, piece, solved);
    Real carried = 0; // прибыль прошлых кадров
    for (size_t j = piece.jointBegin; j < piece.jointEnd; ++j)
        carried += Real((*frame.jointRows)[island.joints[j].row].gainedEnergy);
    const Real gained = carried + balance.after - balance.before - balance.work - outside.energy;
    const Real most = kMostGainedEnergy * (balance.before + balance.scale);
    const Real least = std::min(carried, Real(0));
    const Real wanted = std::max(least, std::min(gained, most));
    // Теряет энергию хлёст: лёгкие звенья крутятся быстрее, чем видит подшаг. Если звенья сталкиваются, она погасла бы
    // в их ударах, и возвращать её грузу нельзя.
    const bool returnsLoss = outside.isWhole && !hasInnerContact(island, piece);
    if (gained > most || (returnsLoss && gained < least))
        changeEnergy(solved, anchor == Anchor::none, balance.after, wanted - gained);
    const Real kept = wanted / Real(piece.jointEnd - piece.jointBegin);
    for (size_t j = piece.jointBegin; j < piece.jointEnd; ++j)
        (*frame.jointRows)[island.joints[j].row].gainedEnergy = float(kept);
}

} // namespace kp
