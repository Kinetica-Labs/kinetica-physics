#pragma once
// Трение площадки по её точкам. С прошлого кадра известны сила вдоль площадки и момент вокруг нормали; точки отвечают на них так, будто
// площадка чуть сдвинулась и повернулась: t_k = w_k q_k min(1, Q / |q_k|), q_k = slide + spin × r_k, где w_k — доля нагрузки точки, а Q w_k —
// её предел (предельная поверхность трения: Goyal, Ruina, Papadopoulos 1991). Просто обрезать точку по пределу нельзя: сила теряется, и
// стоящий остров каждый кадр ищет равновесие заново.

#include "../../time_stepping/ConeMath.h"
#include <math/Matrix3x3.h>

#include <algorithm>

namespace kp::boxstep {

struct Grip {
    Real y = 0, z = 0, twist = 0; // Н·с вдоль касательных, Н·м·с вокруг нормали
};

struct GripPoints {
    Lanes share, y, z; // доли нагрузки — в сумме единица; места от центра нагрузок, м
    Real most;         // Q, Н·с: предел трения всей площадки
    bool turns;        // у точек есть плечо
};

// Ответ точек на сдвиг и поворот slip.
struct GripReply {
    Lanes y, z;              // Н·с
    Lanes alongY, alongZ;    // куда скользит точка на пределе; у прочих — ноль
    Lanes cut;               // min(1, Q / |q_k|)
    Grip left;               // чего ответу не хватает
    Real cost;               // D = Σ w_k φ(|q_k|) − grip · slip: выпукла, наименьшая там, где left — ноль
};

inline GripReply replyTo(const GripPoints& points, const Grip& slip, const Grip& grip)
{
    const Lanes y = slip.y - slip.twist * points.z, z = slip.z + slip.twist * points.y, size = root(y * y + z * z), one = all(1), zero{};
    const LaneMask past = size > all(points.most);
    const Lanes over = one / pick(past, size, one);
    GripReply to;
    to.cut = pick(past, points.most * over, one), to.alongY = pick(past, y * over, zero), to.alongZ = pick(past, z * over, zero);
    to.y = points.share * to.cut * y, to.z = points.share * to.cut * z;
    to.left = {grip.y - sum(to.y), grip.z - sum(to.z), points.turns ? grip.twist - sum(points.y * to.z - points.z * to.y) : Real(0)};
    to.cost = sum(points.share * pick(past, points.most * (size - points.most / 2), size * size / 2)) - grip.y * slip.y - grip.z * slip.z - grip.twist * slip.twist;
    return to;
}

// Шаг Ньютона: у точки на пределе вдоль скольжения податливости нет.
inline Grip newtonStep(const GripPoints& points, const GripReply& at)
{
    constexpr Real kTiny = Real(1e-9); // доля: все точки на пределе — матрица вырождена
    const Lanes w = points.share * at.cut, yy = w * (1 - at.alongY * at.alongY), yz = -w * at.alongY * at.alongZ, zz = w * (1 - at.alongZ * at.alongZ);
    const Lanes ty = yz * points.y - yy * points.z, tz = zz * points.y - yz * points.z;
    const Real turn = sum(points.y * tz - points.z * ty) + kTiny * sum(points.share * (points.y * points.y + points.z * points.z));
    Matrix3x3 m{{{sum(yy) + kTiny, sum(yz), sum(ty)}, {sum(yz), sum(zz) + kTiny, sum(tz)}, {sum(ty), sum(tz), turn}}};
    if (!points.turns) m.rows[2] = {0, 0, 1};
    const Vector3 step = m.inverse() * Vector3{at.left.y, at.left.z, at.left.twist};
    return {step.x, step.y, step.z};
}

// Сила и момент grip по точкам: точно, если их можно удержать, — иначе точки на пределе.
inline GripReply spreadGrip(const GripPoints& points, const Grip& grip)
{
    constexpr int kSteps = 20;
    constexpr Real kExact = Real(1e-6); // доля предела: сила хранится во float
    const Real spread = sum(points.share * (points.y * points.y + points.z * points.z)), reach = sqrt(spread);
    const auto missing = [&](const GripReply& reply) { return std::max(std::max(abs(reply.left.y), abs(reply.left.z)) * reach, abs(reply.left.twist)); };
    Grip slip{grip.y, grip.z, points.turns ? grip.twist / spread : Real(0)};
    GripReply at = replyTo(points, slip, grip);
    const bool holds = grip.y * grip.y + grip.z * grip.z < points.most * points.most;
    for (int step = 0; holds && step < kSteps && missing(at) > kExact * points.most * reach; ++step) {
        const Grip move = newtonStep(points, at);
        const Real slope = move.y * at.left.y + move.z * at.left.z + move.twist * at.left.twist; // −dD вдоль шага
        for (Real part = 1;; part /= 2) {
            const Grip to{slip.y + part * move.y, slip.z + part * move.z, slip.twist + part * move.twist};
            const GripReply next = replyTo(points, to, grip);
            if (!(next.cost < at.cost - Real(1e-4) * part * slope) && part > Real(1e-2)) continue;
            slip = to, at = next;
            break;
        }
    }
    return at;
}

} // namespace kp::boxstep
