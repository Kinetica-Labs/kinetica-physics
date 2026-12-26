#pragma once
// Сочленение цепочки: какие тела держит, какие повороты заперты и с какой скоростью расходится.

#include "LinkageMatrix.hpp"
#include "LinkedBody.hpp"
#include "PointLockRow.hpp"

namespace kp {

struct LinkedJoint {
    int row{}, a{}, b{}; // номер строки и номера тел цепочки
    int axisCount{};     // запертых поворотов
    Float3 axes[3];      // их оси в мире
    Float3 pointError;   // расхождение точек, м
    Float3 turnError;    // и осей, рад

    int rowCount() const { return 3 + axisCount; }
};

inline Symmetric<Real> widen(const Symmetric<float>& s) {
    return {Real(s.xx), Real(s.xy), Real(s.xz), Real(s.yy), Real(s.yz), Real(s.zz)};
}

// Моменты, с которыми шесть единичных импульсов сочленения действуют на тело с плечом arm: три вдоль осей мира через
// точку и три вокруг запертых осей.
std::array<Real3, 6> unitMoments(Float3 arm, const Float3* axes);

// Скорости расхождения точки, м/с, и запертых осей, рад/с.
LinkageRow separationRate(const LinkedJoint& joint, const PointLockRow& row, const StepArray<BodyState>& states);
// То же в среднем за подшаг h: тела повернутся со скоростями turn.middle, а накопленная ошибка исчезнет.
LinkageRow averageSeparationRate(const LinkedJoint& joint, const PointLockRow& row, const StepArray<BodyState>& states,
                                 const StepArray<LinkedBody>& bodies, float h);

} // namespace kp
