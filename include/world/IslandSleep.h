#pragma once
// Сон островов в точном и быстром шагах; у шага как Box3D сон свой (RestingIslands). Остров — тела, связанные
// касанием или сочленением. Спящее тело на время сна неподвижно: масса убрана и хранится здесь, импульсы обнулены.

#include <body/Body.h>
#include <collision/ContactPair.h>
#include <joints/JointSet.h>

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
    void wakeTouched(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, bool enabled);
    // touching — пары последнего поиска шага (касания острова, как граф контактов Box3D); nullptr — искать заново.
    void settle(std::vector<Body>& bodies, const JointSet& joints, Vector3 gravity, Real dt, Real speedLimit, Real time,
                const std::vector<ContactPair>* touching = nullptr);

private:
    void wakeIsland(std::vector<Body>& bodies, int island);
    void wakeNearDriven(std::vector<Body>& bodies, Real dt);
    bool restingLongEnough(const std::vector<Body>& bodies, Real dt, Real speedLimit, Real time);
    void putToSleep(std::vector<Body>& bodies, const std::vector<int>& top, const std::vector<char>& restless);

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
