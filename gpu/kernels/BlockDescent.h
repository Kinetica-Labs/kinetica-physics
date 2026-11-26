#pragma once
// AVBD — Giles, Diaz, Yuksel, «Augmented Vertex Block Descent», ACM TOG 44(4) 90, SIGGRAPH 2025. Кадр — неявный Эйлер:
// минимум ½ ‖x − y‖²_M / Δt² + E(x), y = xᵗ + Δt vᵗ + Δt² g. Минимум ищется по телам: тело делает шаг Ньютона H Δx = −∇ при
// неподвижных соседях (Гаусс — Зейдель по телам; параллельно — тела одного цвета). Касание — жёсткое условие через
// расширенный лагранжиан: сила строки f = clamp(k C + λ), после прохода по телам λ ← f, жёсткость k растёт на β |C|.
// Ошибка начала кадра — послестабилизацией, как в примере авторов (avbd-demo2d, solver.cpp, postStabilize): итерации кадра
// её не видят (C = J Δx), λ переносится целиком; после скорости v = Δx/Δt — ещё один проход по телам с полной ошибкой
// (C = C₀ + J Δx) без обновления λ: он правит положение, не добавляя скорости (как толкание и расслабление у Box3D). Вариант
// статьи с α (доля ошибки на кадр, λ ← α γ λ) держал груз только при постоянном сжатии: λ теряла 6 % за кадр.
// Общий для CPU (прибор gpu-block) и карты: простые данные без указателей.

#include "Cubes.h"

#include <cstdint>

namespace kp::gpu {

// Настройки (AVBD, таблица 2). Жёсткость — в долях масштаба пары m/Δt² (m — большая из подвижных масс пары, Н/м): сила k C
// сдвигает такое тело на C за кадр. В Н/м одно число не годится сразу лёгким и тяжёлым телам: k, при котором держится куб
// в 1 кг, тонна продавливает, а k, который держит тонну, подбрасывает лёгкий куб (λ = k C за итерацию — сотни его весов).
struct DescentSettings {
    Real beta = 100;                // 1/м: за итерацию k растёт на β |C| m/Δt², (12)
    Real gamma = Real(0.99);        // тёплый старт k, (19)
    Real stiffnessStart = 1;        // k₀ = это · m/Δt², (10)
    Real stiffnessMax = Real(1e6);  // предел k в тех же долях
    Real loadSlack = Real(0.0005);  // м: k ≥ |λ| / это — жёсткость по нагрузке (H126): за итерацию сила меняется на долю C / это.
                                    // Держит груз только при шаге сразу по всем телам; при шаге по телам ломает колонны (H124)
};

// Перемещение тела: сдвиг (м) и поворот вектором «ось × угол» (рад).
struct Motion {
    Vector3 linear, angular;
};

// x − x₀ тела (AVBD, (20)): [p − p₀, 2 (q q₀⁻¹)_v]; знак кватерниона — кратчайшего поворота.
inline Motion motionBetween(Vector3 p, Quaternion q, Vector3 p0, Quaternion q0) {
    const Quaternion d = q * q0.conjugate();
    const Real twice = d.w < 0 ? Real(-2) : Real(2);
    return {p - p0, {twice * d.x, twice * d.y, twice * d.z}};
}

// x + Δx (AVBD, (21)): p + Δp, q ← норма(q + ½ (0, Δw) q).
inline void advance(Vector3& p, Quaternion& q, const Motion& d) {
    p += d.linear;
    const Quaternion turn = Quaternion{0, d.angular.x, d.angular.y, d.angular.z} * q;
    q = Quaternion{q.w + Real(0.5) * turn.w, q.x + Real(0.5) * turn.x, q.y + Real(0.5) * turn.y, q.z + Real(0.5) * turn.z}.unit();
}

// Строка связи для одного тела, ∂C/∂x: C меняется на ось · (Δp + Δw × плечо) = [ось, плечо × ось] · Δx.
struct Row {
    Vector3 linear, angular;
    static Row of(Vector3 axis, Vector3 arm) { return {axis, arm.cross(axis)}; }
    Real times(const Motion& m) const { return linear.dot(m.linear) + angular.dot(m.angular); }
};

// Система тела (AVBD, (4)–(6)): H = M/Δt² + Σ k Jᵀ J, g = M/Δt² (x − y) + Σ f Jᵀ, шаг Δx = −H⁻¹ g. H — нижний треугольник
// 6×6 по строкам (21 число); разложение LDLᵀ без перестановок: H положительно определена (M/Δt² > 0, k ≥ 0).
struct BodySystem {
    Real h[21] = {}, g[6] = {};

    static int at(int row, int column) { return row * (row + 1) / 2 + column; } // row ≥ column
    void begin(Real mass, const WorldInertia& inertia, Real inverseH2, const Motion& fromInertial) {
        h[at(0, 0)] = h[at(1, 1)] = h[at(2, 2)] = mass * inverseH2;
        h[at(3, 3)] = inertia.xx * inverseH2, h[at(4, 3)] = inertia.xy * inverseH2, h[at(4, 4)] = inertia.yy * inverseH2;
        h[at(5, 3)] = inertia.xz * inverseH2, h[at(5, 4)] = inertia.yz * inverseH2, h[at(5, 5)] = inertia.zz * inverseH2;
        const Vector3 linear = (mass * inverseH2) * fromInertial.linear, angular = inverseH2 * inertia.times(fromInertial.angular);
        g[0] = linear.x, g[1] = linear.y, g[2] = linear.z, g[3] = angular.x, g[4] = angular.y, g[5] = angular.z;
    }
    void add(const Row& j, Real stiffness, Real force) {
        const Real v[6] = {j.linear.x, j.linear.y, j.linear.z, j.angular.x, j.angular.y, j.angular.z};
        for (int r = 0; r < 6; ++r) {
            g[r] += force * v[r];
            for (int c = 0; c <= r; ++c) h[at(r, c)] += stiffness * v[r] * v[c];
        }
    }
    Motion step() const {
        Real l[21], d[6], y[6];
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c <= r; ++c) {
                Real s = h[at(r, c)];
                for (int k = 0; k < c; ++k) s -= l[at(r, k)] * l[at(c, k)] * d[k];
                if (r == c) d[r] = s;
                else l[at(r, c)] = s / d[c];
            }
        for (int r = 0; r < 6; ++r) {
            y[r] = -g[r];
            for (int k = 0; k < r; ++k) y[r] -= l[at(r, k)] * y[k];
        }
        for (int r = 5; r >= 0; --r) {
            y[r] /= d[r];
            for (int k = r + 1; k < 6; ++k) y[r] -= l[at(k, r)] * y[k];
        }
        return {{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
    }
};

// Точка касания (AVBD, 3.3): три строки — нормаль n и касательные t, b. C — зазор вдоль n (меньше нуля — тела перекрылись) и
// сдвиг точек вдоль t и b; плечи — от центров тел к точкам в начале кадра, мир. Сила строки нормали не больше нуля (только
// расталкивает), трения — в круге ‖(f_t, f_b)‖ ≤ μ |f_n|.
struct PointConstraint {
    Vector3 armA, armB;
    Real start[3];           // C в начале кадра: n, t, b
    Real lambda[3], stiffness[3];
    std::uint32_t id;        // номер точки: тот же у того же касания на соседних кадрах
};

// Базис касания: n — от A к B; t, b — касательные.
struct ContactBasis {
    Vector3 axis[3]; // n, t, b
    static ContactBasis of(Vector3 n) {
        const Vector3 helper = (n.x < 0 ? -n.x : n.x) < Real(0.57735) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
        const Vector3 t = n.cross(helper), unitT = (Real(1) / t.length()) * t;
        return {{n, unitT, n.cross(unitT)}};
    }
};

// C строк точки при перемещениях тел с начала кадра (AVBD, раздел 4: ряд Тейлора в начале кадра); keep — 0 в итерациях кадра,
// 1 в проходе послестабилизации.
inline void constraintOf(const PointConstraint& p, const ContactBasis& basis, const Motion& a, const Motion& b, Real keep, Real c[3]) {
    for (int r = 0; r < 3; ++r) c[r] = keep * p.start[r] + Row::of(basis.axis[r], p.armB).times(b) - Row::of(basis.axis[r], p.armA).times(a);
}

// Силы строк (AVBD, (13) и 3.3): f = k C + λ; нормаль — не больше нуля, трение — в круге μ |f_n|. inside — лежат ли силы внутри
// пределов (только тогда растёт жёсткость, (12)); hessian — жёсткость для H: у зажатой силы секущая (f − λ)/C, (14) — иначе
// полная k не даёт телу сдвинуться там, где сила уже упёрлась в предел (брусок «прилипает» к наклону круче угла трения).
inline void forcesOf(const PointConstraint& p, const Real c[3], Real friction, Real f[3], bool inside[3], Real hessian[3]) {
    const Real normal = p.stiffness[0] * c[0] + p.lambda[0];
    f[0] = normal < 0 ? normal : Real(0), inside[0] = normal < 0;
    f[1] = p.stiffness[1] * c[1] + p.lambda[1], f[2] = p.stiffness[2] * c[2] + p.lambda[2];
    const Real bound = -friction * f[0], size = sqrt(f[1] * f[1] + f[2] * f[2]);
    inside[1] = inside[2] = size < bound;
    if (!inside[1]) {
        const Real scale = size > 0 ? bound / size : Real(0);
        f[1] *= scale, f[2] *= scale;
    }
    for (int r = 0; r < 3; ++r) {
        const Real secant = c[r] != 0 ? (f[r] - p.lambda[r]) / c[r] : p.stiffness[r];
        hessian[r] = inside[r] ? p.stiffness[r] : secant > 0 ? secant : Real(0);
    }
}

// Вклад точки в систему тела: body — A (first) или B. Строки A — с минусом: C растёт, когда A уходит против n.
inline void addPoint(BodySystem& system, const PointConstraint& p, const ContactBasis& basis, const Motion& a, const Motion& b, Real keep,
                     Real friction, bool first) {
    Real c[3], f[3], hessian[3];
    bool inside[3];
    constraintOf(p, basis, a, b, keep, c);
    forcesOf(p, c, friction, f, inside, hessian);
    for (int r = 0; r < 3; ++r) {
        const Row j = first ? Row::of(-basis.axis[r], p.armA) : Row::of(basis.axis[r], p.armB);
        system.add(j, hessian[r], f[r]);
    }
}

// Проход по связям (AVBD, алгоритм 1, строки 26–31): λ ← сила; жёсткость растёт, пока сила внутри пределов; scale — m/Δt² пары.
inline void updateDual(PointConstraint& p, const ContactBasis& basis, const Motion& a, const Motion& b, Real friction, Real scale,
                       const DescentSettings& s) {
    Real c[3], f[3], hessian[3];
    bool inside[3];
    constraintOf(p, basis, a, b, 0, c);
    forcesOf(p, c, friction, f, inside, hessian);
    for (int r = 0; r < 3; ++r) {
        p.lambda[r] = f[r];
        const Real grown = p.stiffness[r] + s.beta * scale * (c[r] < 0 ? -c[r] : c[r]), most = s.stiffnessMax * scale;
        if (inside[r]) p.stiffness[r] = grown < most ? grown : most;
        const Real load = (f[r] < 0 ? -f[r] : f[r]) / s.loadSlack;
        if (load > p.stiffness[r]) p.stiffness[r] = load < most ? load : most;
    }
}

// Тёплый старт точки (AVBD, (19); λ — целиком, как при послестабилизации у авторов): k ← clamp(γ k, k₀, предел); новая точка —
// λ = 0, k = k₀. scale — m/Δt² пары.
inline void warmStart(PointConstraint& p, Real scale, const DescentSettings& s) {
    const Real least = s.stiffnessStart * scale, most = s.stiffnessMax * scale;
    for (int r = 0; r < 3; ++r) {
        const Real decayed = s.gamma * p.stiffness[r];
        p.stiffness[r] = decayed < least ? least : decayed > most ? most : decayed;
    }
}

} // namespace kp::gpu
