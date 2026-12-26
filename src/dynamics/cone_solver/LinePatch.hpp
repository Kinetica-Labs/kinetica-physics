#pragma once
// Сочленения из сил вдоль прямых как площадки точного решателя: ползун, шарнир с приводом, цилиндрическое, карданное,
// тяга, привязь, путь.
//
// Каждая полоса такой площадки — сила вдоль одной прямой, и закон у всех один: импульс лежит между lowest и highest.
//
//   запертое направление   от −∞ до +∞     точки остаются на своих прямых
//   привод, трение         от −F h до F h  скорость держится, пока хватает силы
//   предел хода            от 0 до +∞      только отталкивает
//   пружина с демпфером    lowest = highest = −h (k x + c v)
//   упругая сварка         без границ      уступает импульсу (ConePoints::compliance)
//
// Момент — пара сил: две точки по сторонам оси, на расстоянии d от неё, толкают навстречу.

#include "ConeSystem.hpp"
#include "body/BodyState.hpp"
#include "dynamics/linkage/PointLockRow.hpp"

#include "joints/PathJoint.hpp"

namespace kp {

struct SubstepPair {
    const BodyState& a;
    const BodyState& b;
};

// Сочленение в начале кадра; всё — в осях мира.
struct LineJoint {
    struct Lane {
        Vector3 armA, armB, axis;  // точка на теле a, точка на теле b, направление силы на тело b
        Vector3 turningArm;        // м: от середины сочленения до точки, если полоса — половина пары сил
        Vector3 offset, direction; // то же в осях сочленения: место точки от его середины, м, и направление
        bool isPlaced = false;     // точка b обязана остаться на прямой тела a
        bool isOnA = false;        // точку несёт тело a, иначе — тело b
        Real rodLength = 0;        // м: длина тяги; тогда axis идёт от точки тела a к точке тела b
        bool isSpring = false;
        bool isLimit = false;         // предел хода: gap до него меняется с координатой
        Real lever = 1;               // м на радиан у момента, 1 у силы
        Real lowest = 0, highest = 0; // Н·с за подшаг
        Real stiffness = 0;           // Н·с/м за подшаг: пружина; её растяжение меняется с координатой
        Real startStretch = 0;        // м или рад: растяжение пружины в начале кадра
        Real drag = 0;                // кг: демпфер
        Real speed = 0;               // м/с: скорость, которую держит привод
        Real elasticity = 0;          // Н/м: доля жёсткости упругой сварки, которую держит эта половина пары сил
        Real viscosity = 0;           // Н·с/м
        int bendAxis = 0;             // вокруг какой оси сочленения она гнётся: 0 — x, 1 — y, 2 — z
        Real coneEnd = 0;             // ±1 — половина пары сил, которая держит наклон в конусе
        int slot = 0;                 // место импульса в PointLockRow::laneImpulses

        bool isElastic() const { return elasticity > 0 || viscosity > 0; }
    };

    Lane lanes[PointLockRow::kLaneSlots];
    int count = 0;
    Vector3 centers;       // м: от центра тела a к центру тела b
    Vector3 y, z, turnedY; // оси y и z тела a поперёк главной и ось y тела b: по ним угол шарнира
    bool isAngular = false;
    Real mobility = 0;            // 1/кг: ответ точек сочленения на единичный импульс, не больше этого
    Real side = 0, gap = 0;       // предел: +1 — нижний, −1 — верхний; м или рад до него
    Real startCoordinate = 0;     // м или рад
    Vector3 coneAxisA, coneAxisB; // главные оси тел: наклон — угол между ними
    Real coneHalfAngle = 0;       // рад

    Quaternion weldFrameA, weldFrameB; // оси упругой сварки, какими их несут тела

    const PathJoint* path = nullptr; // прямые идут по касательным к этой кривой
    Quaternion orientationA, orientationB;

    int patchCount() const { return (count + 3) / 4; }
    // Сколько полосе осталось до предела хода, м; change — на сколько координата ушла с начала кадра.
    Real gapToLimit(const Lane& lane, Real change) const { return lane.lever * (gap + side * change); }
};

// Полоса при нынешних позах, оси мира, м. Прямая может быть касательной к кривой (ConePatch::bend).
struct LaneNow {
    Vector3 rail, armB, axis; // точка прямой от центра тела a, точка тела b от его центра
    Real change = 0;          // насколько координата сочленения ушла с начала кадра, м или рад
    Real bend = 0;
    Vector3 along;
    Vector3 turningArm; // м: ConePatch::turningArm
    Vector3 tiltAxisA, tiltAxisB;
    Real gap = 0;     // м до предела хода
    Real stretch = 0; // м: растяжение полосы упругой сварки
};

// Повороты тел с начала кадра и вектор от центра тела a к центру тела b.
struct PairNow {
    Quaternion turnA, turnB;
    Vector3 centers;
};

// PathLanes.cpp
LaneNow placeOnPath(const LineJoint& joint, const LineJoint::Lane& lane, const PairNow& now);

LineJoint readLineJoint(const Joint& source, const PointLockRow& row, const std::vector<Body>& bodies, Real h);
// Площадка из полос first … first + 3 при нынешних позах; импульсы не трогает.
void placeLines(const LineJoint& joint, int first, SubstepPair states, ConePatch& patch);
void readLineImpulses(const LineJoint& joint, int first, const PointLockRow& row, ConePatch& patch);
void storeLineImpulses(const LineJoint& joint, int first, const ConePatch& patch, const BodyState& a,
                       PointLockRow& row);

} // namespace kp
