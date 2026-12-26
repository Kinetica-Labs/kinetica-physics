#pragma once
// Сон островов в точном шаге; у основного сон свой (RestingIslands).
// Остров — тела, связанные касанием или сочленением. Спящее тело на время сна
// неподвижно: масса убрана и хранится здесь, импульсы обнулены.

#include "body/Body.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

#include <vector>

namespace kp {

class IslandSleep {
public:
    void track(size_t bodies);
    bool asleep(size_t body) const { return body < m_asleep.size() && m_asleep[body]; }
    // Масса, которая вернётся спящему телу при пробуждении.
    const MassProperties& mass(size_t body) const { return m_sleepingMass[body]; }
    int count() const;
    void wake(std::vector<Body>& bodies, size_t body);
    void wakeAll(std::vector<Body>& bodies);
    // Тело уходит из мира: просыпаются его остров и все, кому оно могло быть опорой.
    void forgetBody(std::vector<Body>& bodies, size_t body);
    void wakeTouched(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, bool enabled);
    void settle(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, Real speedLimit,
                Real time);

private:
    void wakeIsland(std::vector<Body>& bodies, int island);
    void wakeWithin(std::vector<Body>& bodies, Vector3 centre, Real reach);
    void wakeNearMoving(std::vector<Body>& bodies, Vector3 gravity, Real dt);
    void wakeNearDriven(std::vector<Body>& bodies, Real dt);
    bool restingLongEnough(const std::vector<Body>& bodies, Real dt, Real speedLimit, Real time);
    void putToSleep(std::vector<Body>& bodies, const StepArray<int>& root, const StepArray<char>& restless);

    // Спит ли тело, его масса на время сна, сколько оно уже медленнее порога и остров, с
    // которым оно уснуло.
    std::vector<char> m_asleep;
    std::vector<MassProperties> m_sleepingMass;
    std::vector<Real> m_quiet;
    std::vector<int> m_sleepIsland;
    int m_sleptIslands = 0;
    Vector3 m_sleepGravity;
};

} // namespace kp
