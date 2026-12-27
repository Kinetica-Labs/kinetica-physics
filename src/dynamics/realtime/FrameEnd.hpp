#pragma once
// Конец кадра основного шага: состояния тел из решателя записываются в Body. Путь быстрых тел сначала
// проверяется на удар (ContactSearch::sweepFraction): дошедшее до препятствия тело останавливается там, а
// вместе с ним — те, кого оно толкает, и те, кто связан с ним сочленением.

#include "dynamics/sequential_impulse/ContactList.hpp"
#include "collision/ContactSearch.hpp"

namespace kp {

struct FrameEnd {
    const ContactList& contactList;
    const JointSet& joints;
    const ContactSearch& contactSearch;
    StepArray<BodyState>& states;
    std::vector<Body>& bodies;
    Float3 gravityDt; // прибавка скорости от тяжести за кадр, м/с

    void run() const;

private:
    using Obstacle = ContactSearch::Obstacle;
    using BodyMove = ContactSearch::BodyMove;
    // Связи между быстрыми телами: касания, за ними сочленения. Конец связи c — число 2c для её первого тела
    // и 2c + 1 для второго; first — первый конец каждого тела (−1 — нет), next — следующий конец того же
    // тела.
    struct Links {
        StepArray<int> first, next;
    };

    void writeSlowBodies(StepArray<unsigned char>& isFast, StepArray<Obstacle>& obstacleKinds,
                         StepArray<BodyMove>& moves) const;
    StepArray<int> firstContactOfBodies() const;
    StepArray<int> mechanismOfBodies() const;
    StepArray<Real> impactFractions(const StepArray<int>& fastBodies, const StepArray<unsigned char>& isFast,
                                    const StepArray<Obstacle>& obstacleKinds, const StepArray<BodyMove>& moves) const;
    void stopFollowers(StepArray<Real>& fraction, const StepArray<int>& fastBodies,
                       const StepArray<unsigned char>& isFast, ContactSearch::Obstacles obstacles,
                       const StepArray<BodyMove>& moves) const;
    // reach — через сколько тел остановка перестаёт передаваться дальше.
    void stopNeighbours(StepArray<Real>& fraction, const StepArray<unsigned char>& isFast, int reach) const;
    Links fastLinks(const StepArray<unsigned char>& isFast) const;
    int bodyAtOtherEnd(int linkEnd) const;
    Real allowedFraction(const Contact& contact, int stopped, Real at) const;
};

} // namespace kp
