#pragma once
#include "SpringMath.h"

namespace kp::spring {

// Малая задача SoftContact::solveNormals. Для каждой полосы набор давящих точек свой.
// В LDLᵀ нулевой обратный ведущий элемент пропускает выключенную строку в обеих подстановках.
// У ненулевой строки диагональ усилена на 0,3 Kᵢᵢ, как у исходного блока.
template<int W, int N> struct Block {
    using T = Number<W>;
    using Mask = typename Lane<W>::Mask;
    T matrix[N][N], q[N], lambda[N], scale[N];
    Vec<W> spinA[N], spinB[N];
    Mask active[N];

    void substitute() {
        T lower[N][N], inverse[N];
        const T zero{}, one = zero + Fast(1);
        for (int i = 0; i < N; ++i) {
            lambda[i] = -q[i];
            T diagonal = matrix[i][i];
            for (int j = 0; j < i; ++j) {
                T entry = matrix[i][j];
                for (int k = 0; k < j; ++k) entry -= lower[i][k] * lower[k][j];
                lower[j][i] = entry;
                lower[i][j] = entry * inverse[j];
                diagonal -= lower[i][j] * entry;
                lambda[i] -= lower[i][j] * lambda[j];
            }
            const Mask keep = active[i] & (diagonal > Fast(1e-4) * matrix[i][i]);
            inverse[i] = select(keep, one / select(keep, diagonal, one), zero);
        }
        // Сначала D z = y целиком, иначе в Lᵀ λ = z поправка тоже делилась бы на D.
        for (int i = 0; i < N; ++i) lambda[i] *= inverse[i];
        for (int i = N; i-- > 0;)
            for (int j = 0; j < i; ++j) lambda[j] -= lower[i][j] * lambda[i];
    }

    // Поворот Мурти по первой нарушенной строке. У законченной полосы набор больше не меняется.
    void solve() {
        const T zero{};
        if constexpr (N == 1) {
            const Mask load = (q[0] < zero) & (matrix[0][0] > zero);
            lambda[0] = select(load, -q[0] / select(load, matrix[0][0], zero+Fast(1)), zero);
            return;
        }
        for (int round = 0; round < (1 << N); ++round) {
            substitute();
            Mask changed{};
            for (int i = 0; i < N; ++i) {
                T residual = q[i];
                for (int j = 0; j < N; ++j) residual += matrix[i][j] * lambda[j];
                const Mask broken = select(active[i], lambda[i], residual) < zero;
                active[i] ^= broken & !changed;
                changed |= broken;
            }
            if (!any(changed)) return;
        }
        for (T& x : lambda) x = select(x > zero, x, zero);
    }

    // Kᵢⱼ = 1/mA + 1/mB + (rᵢ × n)·I⁻¹(rⱼ × n) для обоих тел, 1/кг.
    void response(const Body<W>& a, const Body<W>& b, Vec<W> n, const Point<W>* p) {
        for (int i = 0; i < N; ++i) {
            const Vec<W> u = p[i].rA.cross(n), v = p[i].rB.cross(n);
            spinA[i] = a.spin(u), spinB[i] = b.spin(v);
            for (int j = 0; j <= i; ++j)
                matrix[i][j] = matrix[j][i] = a.mass + b.mass + u.dot(spinA[j]) + v.dot(spinB[j]);
        }
    }

    // q = v_n + bias/s − K λ, м/с. Неизвестная μ = λ'/s, Н·с. На зазоре s=1.
    void prepare(const Point<W>* p) {
        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < N; ++j) q[i] -= matrix[i][j] * p[j].impulse;
            if constexpr (N > 1) {
                const T pull = Fast(0.3) * matrix[i][i];
                matrix[i][i] += pull;
                q[i] -= pull * (p[i].impulse / scale[i]);
            }
            active[i] = (p[i].impulse > T{}) | (q[i] < T{});
        }
    }
};

} // namespace kp::spring
