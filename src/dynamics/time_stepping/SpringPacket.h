#pragma once
#include "SpringBlock.h"
#include "SpringVelocity.h"
#include <dynamics/time_stepping/SpringContacts.h>

namespace kp {

// Пачка одного уровня с одинаковым числом точек. Одна полоса — одна площадка полностью.
// Плечи, нормаль и инерция переживают трение, следующий тёплый старт и решение с поправкой.
// Геометрия всегда поступает из SoftContact в Real после follow.
template<int W> struct SpringPacket {
    using T = spring::Number<W>;
    using V = spring::Vec<W>;
    using BodyData = spring::Body<W>;
    using Mask = typename spring::Lane<W>::Mask;
    size_t index[W], left[W], right[W];
    int count;
    BodyData a, b;
    V n, t1, t2, centreA, centreB;
    TouchMotion<V, T> touch;
    spring::Point<W> points[4];
    T rate, massScale, friction, twistMass, m11, m12, m22;
    T rubX, rubY, twist;

    void init(const StepArray<SoftContact>& contacts, const size_t* ids) {
        using spring::put;
        count = int(contacts[ids[0]].pointCount());
        for (int i = 0; i < W; ++i) {
            const auto& c = contacts[ids[i]];
            index[i] = ids[i], left[i] = size_t(c.m_a), right[i] = size_t(c.m_b);
            put(rate, i, c.m_soft.biasRate), put(massScale, i, c.m_soft.massScale);
            const auto& f = c.m_friction;
            put(friction, i, f.coefficient), put(twistMass, i, f.m_twistMass);
            put(m11, i, f.m_tangentMass.m11), put(m12, i, f.m_tangentMass.m12), put(m22, i, f.m_tangentMass.m22);
            put(rubX, i, f.m_rub.x), put(rubY, i, f.m_rub.y), put(twist, i, f.m_twistImpulse);
            for (int k = 0; k < count; ++k) put(points[k].lever, i, c.m_points[k].lever);
        }
    }

    static void inertia(BodyData& body, int i, const SolverBody& state) {
        spring::put(body.mass, i, state.inverseMass);
        for (int j = 0; j < 3; ++j) body.inertia[j].set(i, state.inverseInertia.rows[j]);
    }

    void refresh(const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states) {
        for (int i = 0; i < W; ++i) {
            const auto& c = contacts[index[i]];
            inertia(a, i, states[left[i]]), inertia(b, i, states[right[i]]);
            n.set(i, c.m_normal), t1.set(i, c.m_tangent1), t2.set(i, c.m_tangent2);
            centreA.set(i, c.m_centreA), centreB.set(i, c.m_centreB);
            const auto moving = c.touch();
            touch.armA.set(i, moving.armA), touch.armB.set(i, moving.armB), spring::put(touch.shareB, i, moving.shareB);
            for (int k = 0; k < count; ++k) {
                const auto& p = c.m_points[k];
                points[k].rA.set(i, p.rA), points[k].rB.set(i, p.rB);
                spring::put(points[k].gap, i, p.gap), spring::put(points[k].impulse, i, p.impulse);
            }
        }
    }

    template<class Job> void run(StepArray<SpringVelocity>& velocity, const Job& job) {
        spring::gather(a, velocity.data(), left), spring::gather(b, velocity.data(), right);
        if (!job(*this)) return;
        spring::scatter(velocity.data(), left, a), spring::scatter(velocity.data(), right, b);
    }

    void push(V rA, V rB, V impulse) {
        a.v = a.v - impulse * a.mass, a.w = a.w - a.spin(rA.cross(impulse));
        b.v = b.v + impulse * b.mass, b.w = b.w + b.spin(rB.cross(impulse));
    }

    void turn(T impulse) {
        a.w = a.w - a.spin(n * impulse), b.w = b.w + b.spin(n * impulse);
    }

    bool idle() const {
        Mask loaded = (rubX != T{}) | (rubY != T{}) | (twist != T{});
        for (int k = 0; k < count; ++k) loaded |= points[k].impulse != T{};
        return !spring::any(loaded);
    }

    bool warmStart() {
        if (idle()) return false;
        for (int k = 0; k < count; ++k) push(points[k].rA, points[k].rB, n * points[k].impulse);
        turn(twist);
        push(centreA, centreB, t1 * rubX + t2 * rubY);
        return true;
    }

    // Центр трения. |τ| ≤ μ Σ rᵢ λᵢ (Н·м·с), |P| ≤ μ Σ λᵢ (Н·с).
    bool solveFriction(StepArray<SoftContact>& contacts, Fast h) {
        using spring::select;
        if (idle()) return false;
        T load{}, lever{};
        for (int k = 0; k < count; ++k) {
            load += points[k].impulse;
            lever += points[k].lever * points[k].impulse;
        }
        const T cap = friction * lever, trial = twist - twistMass * n.dot(b.w - a.w);
        const T next = select(trial < -cap, -cap, select(trial > cap, cap, trial));
        turn(next - twist), twist = next;
        const V slip = b.v + b.w.cross(centreB) - a.v - a.w.cross(centreA) - touch.slipChange(a, b, T{} + h / 2);
        const T x = slip.dot(t1), y = slip.dot(t2);
        T u = rubX - (m11*x + m12*y), v = rubY - (m12*x + m22*y);
        const T length = spring::root(u*u + v*v), limit = friction * load;
        const T one = T{} + Fast(1);
        const T scale = select(length > limit, limit / select(length > limit, length, one), one);
        u *= scale, v *= scale;
        push(centreA, centreB, t1 * (u - rubX) + t2 * (v - rubY));
        rubX = u, rubY = v;
        for (int i = 0; i < W; ++i) {
            auto& f = contacts[index[i]].m_friction;
            f.m_rub = {spring::get(u, i), spring::get(v, i)}, f.m_twistImpulse = spring::get(twist, i);
        }
        return true;
    }

    // Только движущиеся пары получают второй проход. При отключённой полосе сохраняется λ.
    Mask enabled(const StepArray<char>* moving) const {
        T use{};
        if (!moving) return use == T{};
        for (int i = 0; i < W; ++i) spring::put(use, i, (*moving)[left[i]] || (*moving)[right[i]]);
        return use != T{};
    }

    template<int N> bool normals(StepArray<SoftContact>& contacts, bool bias, Fast h, Fast pushSpeed, Mask use) {
        using spring::select;
        spring::Block<W, N> block;
        const T zero{}, one = zero + Fast(1), linear = n.dot(b.v - a.v);
        Mask needed{};
        for (int k = 0; k < N; ++k) {
            const auto& p = points[k];
            const T s = bias ? select(p.gap > zero, one, massScale) : one;
            const T correction = s * rate * p.gap, floor = zero - pushSpeed;
            const T goal = bias ? select(correction < floor, floor, correction) / s : zero;
            block.scale[k] = s;
            block.q[k] = linear + b.w.dot(p.rB.cross(n)) - a.w.dot(p.rA.cross(n)) + select(p.gap > zero, p.gap / h, goal);
            needed |= (p.impulse != zero) | (block.q[k] < zero);
        }
        if (!spring::any(Mask(use & needed))) return false;
        block.response(a, b, n, points);
        block.prepare(points);
        block.solve();
        for (int k = 0; k < N; ++k) {
            const T next = select(use, block.scale[k] * block.lambda[k], points[k].impulse);
            const T change = next - points[k].impulse;
            a.v = a.v - n * (a.mass * change), a.w = a.w - block.spinA[k] * change;
            b.v = b.v + n * (b.mass * change), b.w = b.w + block.spinB[k] * change;
            points[k].impulse = next;
            for (int i = 0; i < W; ++i) contacts[index[i]].m_points[k].impulse = spring::get(next, i);
        }
        return true;
    }
};

} // namespace kp
