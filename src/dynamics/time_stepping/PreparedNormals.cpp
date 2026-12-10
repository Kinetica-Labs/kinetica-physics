#include "PreparedNormals.h"

#include <algorithm>

namespace kp {

PreparedNormals::PreparedNormals(StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states) : contacts_(contacts) {
    size_t count = 0;
    for (const SoftContact& c : contacts) count += c.pointCount();
    rows_.reserve(count);
    for (const SoftContact& c : contacts) {
        const SolverBody &a = states[size_t(c.a_)], &b = states[size_t(c.b_)];
        for (const auto& point : c.points_) {
            const Vector3 armA = point.rA.cross(c.normal_), armB = point.rB.cross(c.normal_);
            const Vector3 spinA = a.spinFrom(armA), spinB = b.spinFrom(armB);
            const Real inverse = a.inverseMass + b.inverseMass + armA.dot(spinA) + armB.dot(spinB);
            rows_.push_back({armA, armB, spinA, spinB, inverse > 0 ? 1 / inverse : 0});
        }
    }
}

// Последовательная проекция: Δλ в Н·с из эффективной массы (кг) и скорости
// нарушения (м/с). После каждой точки следующая видит уже изменённые скорости.
void PreparedNormals::solve(StepArray<SolverBody>& states, Real h, Real pushSpeed, bool withBias) {
    size_t at = 0;
    for (SoftContact& c : contacts_) {
        SolverBody &a = states[size_t(c.a_)], &b = states[size_t(c.b_)];
        const Real inverseMass = a.inverseMass + b.inverseMass;
        Real linear = c.normal_.dot(b.v - a.v), total = 0;
        for (auto& point : c.points_) {
            const Row& r = rows_[at++];
            const bool spring = withBias && point.gap <= 0;
            const Real scale = spring ? c.soft_.massScale : 1;
            const Real bias = point.gap > 0 ? point.gap / h : spring ? std::max(scale * c.soft_.biasRate * point.gap, -pushSpeed) : 0;
            const Real velocity = linear + r.armB.dot(b.w) - r.armA.dot(a.w);
            const Real change = std::max(-point.impulse, -r.mass * (scale * velocity + bias) - (spring ? c.soft_.impulseScale * point.impulse : 0));
            if (change == 0) continue;
            point.impulse += change, total += change, linear += inverseMass * change;
            if (a.inverseMass != 0) a.w -= change * r.spinA;
            if (b.inverseMass != 0) b.w += change * r.spinB;
        }
        if (a.inverseMass != 0) a.v -= (a.inverseMass * total) * c.normal_;
        if (b.inverseMass != 0) b.v += (b.inverseMass * total) * c.normal_;
    }
}

// Проекция конечного поворота плеча: n·(Rr−r) = (Rᵀn−n)·r, м.
// Для скруглённой формы поворачивается плечо ядра. Радиус остаётся вдоль n.
void PreparedNormals::follow(const StepArray<SolverBody>& states) {
    for (SoftContact& c : contacts_) {
        const SolverBody &a = states[size_t(c.a_)], &b = states[size_t(c.b_)];
        const Vector3 turnA = a.turned.rotateInverse(c.normal_) - c.normal_, turnB = b.turned.rotateInverse(c.normal_) - c.normal_;
        const Real shift = c.normal_.dot(b.moved - a.moved);
        for (auto& p : c.points_) p.gap = p.base + shift + turnB.dot(p.coreB) - turnA.dot(p.coreA);
    }
}

} // namespace kp
