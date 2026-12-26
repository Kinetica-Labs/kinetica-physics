#pragma once
// Сочленение с запертой точкой в подшаге: данные и действия, общие для мягкого решения (PointLockSolver) и точного
// (Linkage).

#include "body/BodyState.hpp"
#include "joints/JointSet.hpp"
#include "memory/StepMemory.hpp"

#include <cfloat>

namespace kp {

using FloatRotation = Rotation<float>;

// Одно сочленение в кадре: его точки на телах a и b должны совпадать. turns — какие повороты заперты ещё: никакие
// у шарового, поперёк главной оси у шарнира, все у жёсткого.
struct PointLockRow {
    int a{}, b{};
    size_t index{}; // номер сочленения в JointSet
    TurnLock turns{};
    bool isDynamicA{}, isDynamicB{};
    bool isInLinkage{};  // решается вместе со своей цепочкой (Linkage.hpp)
    int coneIsland = -1; // остров, где оно решается вместе с касаниями (ConeIslands.hpp); −1 — не там
    float gainedEnergy{}; // Дж: доля сочленения в лишней энергии цепочки, накопленной схемой
    float inverseMassA{}, inverseMassB{}; // 1/кг
    // Обратная инерция тел в осях мира по позе подшага, 1/(кг·м²), и угловая масса (IA⁻¹ + IB⁻¹)⁻¹.
    Symmetric<float> inverseInertiaA, inverseInertiaB, angularMass;
    Symmetric<float> startInertiaA, startInertiaB; // обратная инерция в начале кадра
    Rotation<float> frameA, frameB;                // оси сочленения в мире в начале кадра
    Float3 armA, armB;                             // плечи от центров тел к точке сочленения, м, в начале кадра
    Float3 deltaCenter;                            // от центра тела a к центру тела b, м, в начале кадра
    Float3 perpY, perpZ;                           // оси запертых поворотов шарнира, мир
    // Плечи и масса точки по позе подшага: проходы до следующего сдвига тел берут их готовыми.
    Float3 currentArmA, currentArmB;
    Symmetric<float> currentMass;
    // Ползун или шарнир с приводом (LinePatch.hpp): импульсы его полос за подшаг, Н·с, и работает ли привод.
    static constexpr int kLaneSlots = 14;
    bool isLine{}, isPowered{};
    float laneImpulses[kLaneSlots]{};
    int springsAtBody = 0; // сколько пружин у того из двух тел, где их больше
    float freedomImpulse{}; // Н·с или Н·м·с: привод, трение и предел вместе
    // Накопленные за подшаг импульсы: линейный, Н·с, и угловой, Н·м·с; у шарнира его x и y — вдоль perpY и perpZ.
    Float3 linearImpulse, angularImpulse;
};

// Точный решатель берёт это сочленение по прямым (LinePatch.hpp): ползун или шарнир с приводом, пружиной, трением
// или пределом, цилиндрическое, карданное, тяга, привязь, путь.
bool isSolvedByLines(const Joint& joint);

constexpr float kSingularDeterminant = 1000.0f * FLT_MIN; // матрица с таким определителем вырождена

// Обратная к симметричной матрице; у вырожденной — нуль.

// Поворот системы B относительно A; знак B выбран так, чтобы угол лежал в [−π, π].
FloatRotation relativeTurn(FloatRotation frameA, FloatRotation frameB);
// Как повёрнуто сочленение сейчас: система тела a в мире и система B относительно неё.
struct JointTurn {
    FloatRotation frameA, relative;
};
JointTurn jointTurn(const PointLockRow& joint, const BodyState& a, const BodyState& b);
// Вектор поворота, возвращающего q к тождественному.
Float3 turnBackToIdentity(FloatRotation q);
// Оси двух запертых поворотов шарнира, мир.
void setHingeAxes(FloatRotation frameA, FloatRotation turn, PointLockRow& joint);
// Угловой импульс запертых поворотов за подшаг, Н·м·с, в осях мира.
Float3 turnImpulse(const PointLockRow& joint);

// Телу a — минус импульс, телу b — плюс; angularA и angularB — моменты импульса на каждое тело.
void applyImpulse(BodyState& a, BodyState& b, const PointLockRow& joint, Float3 linear, Float3 angularA,
                  Float3 angularB);

// Обратная инерция повёрнутого тела: R S Rᵀ = Σᵢ cᵢ uᵢᵀ, где cᵢ — столбцы матрицы поворота R (кватернион q),
// uᵢ = Σⱼ Sᵢⱼ cⱼ.
Symmetric<float> rotatedInertia(const Symmetric<float>& s, FloatRotation q);

// Скорости подвижных тел сочленения — обратно в состояния кадра.
void storeVelocities(StepArray<BodyState>& states, const PointLockRow& joint, const BodyState& a, const BodyState& b);

// Плечи по позе подшага; refreshPoint — и эффективная масса точки.
void refreshArms(PointLockRow& joint, const BodyState& a, const BodyState& b);
void refreshPoint(PointLockRow& joint, const BodyState& a, const BodyState& b);
Float3 pointSpeed(const PointLockRow& joint, const BodyState& a, const BodyState& b); // скорость расхождения точек, м/с
Float3 pointError(const PointLockRow& joint, const BodyState& a, const BodyState& b); // расхождение точек, м
void pushPoint(PointLockRow& joint, BodyState& a, BodyState& b, Float3 impulse);

} // namespace kp
