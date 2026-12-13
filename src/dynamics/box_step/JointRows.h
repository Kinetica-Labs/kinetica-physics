#pragma once
// Сочленения в шаге M. С запертой точкой — шаровое, шарнир, жёсткое — своим ядром, как у Box3D (PointJoints);
// прочие — строками быстрого шага K (SoftJoint), которые строятся по нынешним позам и заново после каждого сдвига тел.

#include "PointJoints.h"

#include <algorithm>

namespace kp::boxstep {

class JointRows {
public:
    JointRows(const JointSet& joints, const std::vector<Body>& bodies, const StepArray<BodySolverData>& data,
              std::vector<std::vector<Real>>& memory)
        : joints_(joints), memory_(memory), points_(joints, bodies, data, memory, rest_)
    {
        memory.resize(joints.size());
        if (rest_.empty()) return;
        posed_ = bodies;
        scratch_.resize(bodies.size());
        for (const size_t j : rest_) members_.push_back(joints[j].a), members_.push_back(joints[j].b);
        std::sort(members_.begin(), members_.end());
        members_.erase(std::unique(members_.begin(), members_.end()), members_.end());
        for (const int b : members_) {
            scratch_[size_t(b)].inverseMass = bodies[size_t(b)].mass.inverseMass;
            scratch_[size_t(b)].inverseInertia = inverseInertiaInWorld(bodies[size_t(b)]);
        }
        build();
    }

    // Позы сочленённых тел — начало кадра плюс сдвиг решателя (publish), связи — заново по ним.
    void follow(const std::vector<Body>& bodies, const StepArray<BodyState>& states)
    {
        if (members_.empty()) return;
        for (const int b : members_) {
            Body& body = posed_[size_t(b)];
            body = bodies[size_t(b)];
            publish(body, states[size_t(b)]);
            scratch_[size_t(b)].inverseInertia = inverseInertiaInWorld(body);
        }
        build();
    }

    void apply(StepArray<BodyState>& states, Pass pass, const Step& step)
    {
        if (pass == Pass::warm) points_.warmStart(states);
        else points_.solve(states, step, pass == Pass::push);
        if (links_.empty()) return;
        for (const int b : members_) scratch_[size_t(b)].v = real(states[size_t(b)].v), scratch_[size_t(b)].w = real(states[size_t(b)].w);
        const auto softness = Softness::make(std::min(step.jointHz, 0.25f * step.invH), step.jointDamping, step.h);
        for (SoftJoint& link : links_) {
            if (pass == Pass::warm) link.warmStart(scratch_);
            else link.solve(scratch_, pass == Pass::push, step.h, softness, step.pushSpeed);
        }
        for (const int b : members_) states[size_t(b)].v = narrow(scratch_[size_t(b)].v), states[size_t(b)].w = narrow(scratch_[size_t(b)].w);
    }

    void store() const { points_.store(memory_); }

private:
    void build()
    {
        links_.clear();
        for (const size_t j : rest_) {
            joints_[j].writeBonds(posed_, posed_, bonds_);
            if (memory_[j].size() != bonds_.size()) memory_[j].assign(bonds_.size(), 0);
            for (size_t k = 0; k < bonds_.size(); ++k)
                if (!bonds_[k].idle) links_.emplace_back(&bonds_[k], 1, scratch_, &memory_[j][k]);
        }
    }

    const JointSet& joints_;
    std::vector<std::vector<Real>>& memory_;
    std::vector<size_t> rest_;           // сочленения не с запертой точкой — строками K
    PointJoints points_;
    std::vector<Body> posed_;            // тела по позам решателя — только сочленённые (members_) обновляются после сдвига
    std::vector<int> members_;
    std::vector<Bond> bonds_;
    StepArray<SoftJoint> links_;
    StepArray<SolverBody> scratch_;      // скорости и инерция сочленённых тел в типах K
};

} // namespace kp::boxstep
