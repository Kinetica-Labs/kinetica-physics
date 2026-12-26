#pragma once
// Раскладывает трение площадки по её точкам.
//
// С прошлого кадра известны сила трения вдоль площадки и момент вокруг нормали. Точки отвечают на них так,
// будто площадка чуть сдвинулась и повернулась:
//
//   t_k = w_k q_k min(1, Q / |q_k|),   q_k = slip + spin × r_k,
//
// где w_k — доля нормального импульса точки, а Q w_k — предел её трения (предельная поверхность трения:
// Goyal, Ruina, Papadopoulos 1991). Просто обрезать каждую точку по пределу нельзя: сила теряется, и стоящий
// остров каждый кадр ищет равновесие заново.

#include "ConeMath.hpp"
#include "math/Matrix3x3.hpp"

#include <algorithm>

namespace kp {

struct FrictionImpulse {
    Real y = 0, z = 0; // Н·с вдоль двух касательных площадки
    Real twist = 0;    // Н·м·с вокруг нормали
};

struct FrictionPoints {
    Lanes share;        // доли нормального импульса, в сумме единица
    Lanes y, z;         // координаты точек от центра этих долей, м
    Real frictionLimit; // Q, Н·с: предел трения всей площадки
    bool hasLeverArms;  // у точек есть плечо, и момент вокруг нормали им доступен
};

// Ответ точек на сдвиг и поворот slip.
struct FrictionReply {
    Lanes y, z;               // Н·с: трение каждой точки
    Lanes slideY, slideZ;     // направление скольжения у точки на пределе; у прочих — ноль
    Lanes scale;              // min(1, Q / |q_k|)
    FrictionImpulse residual; // чего ответу не хватает до заданных силы и момента (target)
    Real objective;           // D = Σ w_k φ(|q_k|) − target · slip: выпукла, наименьшая при нулевом residual
};

// Считает ответ точек на slip; target — сила и момент, которых ответ должен достичь.
inline FrictionReply frictionReplyTo(const FrictionPoints& points, const FrictionImpulse& slip,
                                     const FrictionImpulse& target) {
    const Lanes slipY = slip.y - slip.twist * points.z;
    const Lanes slipZ = slip.z + slip.twist * points.y;
    const Lanes magnitude = root(slipY * slipY + slipZ * slipZ);
    const Lanes one = all(1);
    const Lanes zero{};
    const LaneMask overLimit = magnitude > all(points.frictionLimit);
    const Lanes inverseMagnitude = one / pick(overLimit, magnitude, one);

    FrictionReply reply;
    reply.scale = pick(overLimit, points.frictionLimit * inverseMagnitude, one);
    reply.slideY = pick(overLimit, slipY * inverseMagnitude, zero);
    reply.slideZ = pick(overLimit, slipZ * inverseMagnitude, zero);
    reply.y = points.share * reply.scale * slipY;
    reply.z = points.share * reply.scale * slipZ;
    reply.residual = {target.y - sum(reply.y), target.z - sum(reply.z),
                      points.hasLeverArms ? target.twist - sum(points.y * reply.z - points.z * reply.y) : Real(0)};

    // φ(s) = s² / 2 при s ≤ Q и Q (s − Q / 2) при s > Q.
    const Lanes cost = pick(overLimit, points.frictionLimit * (magnitude - points.frictionLimit / 2),
                            magnitude * magnitude / 2);
    reply.objective = sum(points.share * cost) - target.y * slip.y - target.z * slip.z - target.twist * slip.twist;
    return reply;
}

// Шаг Ньютона для D. Производная ответа точки по q_k — w_k s_k (I − û ûᵀ), где s_k = min(1, Q / |q_k|), а û —
// направление скольжения точки на пределе (у прочих û = 0): вдоль û на пределе ответ уже не растёт.
inline FrictionImpulse frictionNewtonStep(const FrictionPoints& points, const FrictionReply& at) {
    constexpr Real kRegularization = Real(1e-9); // доля веса: без неё при всех точках на пределе матрица вырождена
    const Lanes weight = points.share * at.scale;
    const Lanes blockYY = weight * (1 - at.slideY * at.slideY);
    const Lanes blockYZ = -weight * at.slideY * at.slideZ;
    const Lanes blockZZ = weight * (1 - at.slideZ * at.slideZ);

    // Как сила точки зависит от поворота: ∂t / ∂spin = block · (−z, y).
    const Lanes couplingY = blockYZ * points.y - blockYY * points.z;
    const Lanes couplingZ = blockZZ * points.y - blockYZ * points.z;
    const Real twistStiffness = sum(points.y * couplingZ - points.z * couplingY) +
                                kRegularization * sum(points.share * (points.y * points.y + points.z * points.z));

    Matrix3x3 hessian{{{sum(blockYY) + kRegularization, sum(blockYZ), sum(couplingY)},
                       {sum(blockYZ), sum(blockZZ) + kRegularization, sum(couplingZ)},
                       {sum(couplingY), sum(couplingZ), twistStiffness}}};
    if (!points.hasLeverArms) hessian.rows[2] = {0, 0, 1};
    const Vector3 step = hessian.inverse() * Vector3{at.residual.y, at.residual.z, at.residual.twist};
    return {step.x, step.y, step.z};
}

// Раскладывает силу и момент target по точкам: точно, если площадка их удержит, иначе — все точки на пределе.
// Шаги Ньютона с возвратом вдоль шага, пока D не убавится заметно (условие Армихо).
inline FrictionReply spreadFriction(const FrictionPoints& points, const FrictionImpulse& target) {
    constexpr int kMostSteps = 20;                   // шагов Ньютона
    constexpr Real kTolerance = Real(1e-6);          // доля предела: точнее сила во float не хранится
    constexpr Real kSufficientDecrease = Real(1e-4); // Армихо: доля убыли, обещанной наклоном
    constexpr Real kShortestPart = Real(1e-2);       // доля шага, короче которой возврат не идёт

    const Real spread = sum(points.share * (points.y * points.y + points.z * points.z));
    const Real reach = sqrt(spread);
    const auto shortfall = [&](const FrictionReply& reply) {
        return std::max(std::max(abs(reply.residual.y), abs(reply.residual.z)) * reach, abs(reply.residual.twist));
    };

    FrictionImpulse slip{target.y, target.z, points.hasLeverArms ? target.twist / spread : Real(0)};
    FrictionReply at = frictionReplyTo(points, slip, target);
    const bool canHold = target.y * target.y + target.z * target.z < points.frictionLimit * points.frictionLimit;
    const Real tolerance = kTolerance * points.frictionLimit * reach;
    for (int step = 0; canHold && step < kMostSteps && shortfall(at) > tolerance; ++step) {
        const FrictionImpulse move = frictionNewtonStep(points, at);
        // убыль D вдоль шага: −∇D · move
        const Real slope = move.y * at.residual.y + move.z * at.residual.z + move.twist * at.residual.twist;
        for (Real part = 1;; part /= 2) {
            const FrictionImpulse trial{slip.y + part * move.y, slip.z + part * move.z, slip.twist + part * move.twist};
            const FrictionReply next = frictionReplyTo(points, trial, target);
            const bool decreases = next.objective < at.objective - kSufficientDecrease * part * slope;
            if (!decreases && part > kShortestPart) continue;
            slip = trial;
            at = next;
            break;
        }
    }
    return at;
}

} // namespace kp
