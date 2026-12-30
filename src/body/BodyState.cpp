// Движение тела в основном шаге: свойства на кадр, прибавка скорости и сдвиг позы за подшаг, итог кадра —
// обратно в Body. Внутри кадра тело копит сдвиг deltaPosition и поворот deltaRotation (имена из b3BodyState у
// Box3D) от позы начала кадра; Body меняется только в writeToBody.

#include "PoseIntegration.hpp"

#include <algorithm>
#include <cmath>

namespace kp {
namespace {

// Подшаг, с, на котором гироскопический момент ещё считается верно. За время h он меняет ω на долю h · rate, где
// rate = |ω| · max |ΔI / I| — скорость прецессии. Пока доля меньше единицы, поправки ниже сходятся; у кувыркающегося
// быстрее тела они множили бы скорость на каждом шаге. Такому телу прецессия считается медленнее настоящей, зато
// скорость остаётся прежней. Вращения вокруг оси симметрии это не касается: там момента нет.
float gyroscopicStep(Float3 omega, Float3 inertia, float h) {
    const float ratio = std::max({std::fabs(inertia.y - inertia.z) / inertia.x,
                                  std::fabs(inertia.z - inertia.x) / inertia.y,
                                  std::fabs(inertia.x - inertia.y) / inertia.z});
    const float share = h * squareRoot(omega.dot(omega)) * ratio;
    return share > 1 ? h / share : h;
}

// Одна поправка Ньютона от ω₂ = ω₁ к уравнению неявной средней точки:
//   I(ω₂ − ω₁) + h ω̄ × I ω̄ = 0, ω̄ = (ω₁ + ω₂) / 2.
// Средняя точка сохраняет энергию вращения; неявный Эйлер у Box3D (solver.c, b3IntegrateVelocitiesTask: там вместо
// ω̄ стоит ω₂) её теряет. Считается в главных осях: inertia — главные моменты, кг·м²; omega — ω₁ в них, рад/с.
Float3 solveGyroscopic(Float3 omega, Float3 inertia, float h) {
    const float inertiaX = inertia.x;
    const float inertiaY = inertia.y;
    const float inertiaZ = inertia.z;
    h = gyroscopicStep(omega, inertia, h);
    const Float3 angularMomentum{inertiaX * omega.x, inertiaY * omega.y, inertiaZ * omega.z};
    const Float3 residual = h * omega.cross(angularMomentum);
    // Якобиан J = [columnX columnY columnZ] по ω₂.
    const float half = 0.5f * h;
    const Float3 columnX{inertiaX, half * (inertiaX - inertiaZ) * omega.z, half * (inertiaY - inertiaX) * omega.y};
    const Float3 columnY{half * (inertiaZ - inertiaY) * omega.z, inertiaY, half * (inertiaY - inertiaX) * omega.x};
    const Float3 columnZ{half * (inertiaZ - inertiaY) * omega.y, half * (inertiaX - inertiaZ) * omega.x, inertiaZ};
    const float determinant = columnX.dot(columnY.cross(columnZ));
    if (determinant == 0) return omega;
    // Поправка J⁻¹ · residual по правилу Крамера.
    const Float3 correction{residual.dot(columnY.cross(columnZ)), columnX.dot(residual.cross(columnZ)),
                            columnX.dot(columnY.cross(residual))};
    return omega - (1.0f / determinant) * correction;
}

// Угловая скорость тела, которое без внешних моментов повернулось из from в to: момент импульса L = R I Rᵀ ω прежний.
// Путь между позами неизвестен, и в позе to с тем же L энергия может оказаться больше; тогда вращение уменьшается.
Float3 spinAfterTurn(Float3 spin, const Rotation<float>& from, const Rotation<float>& to, Float3 inertia) {
    const Float3 before = from.rotateInverse(spin);
    const Float3 momentum = from.rotate(Float3{inertia.x * before.x, inertia.y * before.y, inertia.z * before.z});
    const Float3 after = to.rotateInverse(momentum);
    const Float3 turned = to.rotate(Float3{after.x / inertia.x, after.y / inertia.y, after.z / inertia.z});
    const float energyBefore = spin.dot(momentum);
    const float energyAfter = turned.dot(momentum);
    return energyAfter > energyBefore ? squareRoot(energyBefore / energyAfter) * turned : turned;
}

// Гироскопический момент нужен, если главные моменты I заметно различаются: 2 Σ(I − Ī)² > 3 (0,2 Ī)², где Ī — их
// среднее. Мера разброса √(2 Σ(I − Ī)² / 3) / Ī равна нулю у шара и ½ у бруска 1 × 1 × 2; порог 0,2 — как
// isotropicInertiaTolerance у Box3D (body.c, b3UpdateIsotropicInertia).
bool needsGyroscopic(Float3 principal) {
    constexpr float kIsotropicInertiaTolerance = 0.2f;
    const float mean = (principal.x + principal.y + principal.z) / 3.0f;
    const Float3 deviation = principal - Float3{mean, mean, mean};
    return 2.0f * deviation.dot(deviation) >
           3.0f * kIsotropicInertiaTolerance * kIsotropicInertiaTolerance * mean * mean;
}

// Момент импульса вдоль главной оси: L = I ω = ω / inverseInertia; у оси без инерции — ноль.
Real angularMomentumAlongAxis(Real omega, Real inverseInertia) {
    return inverseInertia > 0 ? omega / inverseInertia : 0;
}

} // namespace

void setPrincipalInertia(BodySolverData& data, Quaternion orientation, Float3 inertia) {
    Body turned;
    turned.orientation = orientation;
    turned.mass.inverseInertia = {1 / Real(inertia.x), 1 / Real(inertia.y), 1 / Real(inertia.z)};
    data.principalInertia = inertia;
    data.inverseInertia = toFloat(inverseInertiaInWorld(turned));
}

// Масса, инерция в осях мира, прибавка скорости от сил за подшаг h и затухание. Тело без массы — опора:
// затухания нет (множитель 1), остальное ноль.
BodySolverData makeSolverData(const Body& body, Vector3 gravity, float h) {
    BodySolverData data{};
    data.isDynamic = !body.hasInfiniteMass();
    data.isMovable = data.isDynamic || isDriven(body);
    data.fastRotation = body.allowFastRotation;
    if (!data.isDynamic) {
        data.linearDampingFactor = data.angularDampingFactor = 1.0f;
        return data;
    }
    data.inverseMass = float(body.mass.inverseMass);
    data.inverseInertia = toFloat(inverseInertiaInWorld(body));
    data.linearGain = (h * data.inverseMass) * toFloat(body.force) + h * toFloat(gravity);
    data.angularGain = h * data.inverseInertia.apply(toFloat(body.torque));
    // Затухание v ← v / (1 + h c), как у Box3D и ReactPhysics3D.
    data.linearDampingFactor = 1.0f / (1.0f + h * float(body.linearDamping));
    data.angularDampingFactor = 1.0f / (1.0f + h * float(body.angularDamping));
    const Float3 inversePrincipal = toFloat(body.mass.inverseInertia);
    data.principalInertia = {reciprocal(inversePrincipal.x), reciprocal(inversePrincipal.y),
                             reciprocal(inversePrincipal.z)};
    data.hasGyroscopicTorque = needsGyroscopic(data.principalInertia);
    return data;
}

void integrateVelocity(BodyState& state, const BodySolverData& data, float h) {
    state.linearVelocity = data.linearGain + data.linearDampingFactor * state.linearVelocity;
    state.angularVelocity = data.angularGain + data.angularDampingFactor * state.angularVelocity;

    // Летящее тело идёт по параболе: x += h v₀ + h² a / 2. Сдвиг по скорости конца подшага дал бы
    // h v₀ + h² a, и лишнее h² a / 2 = (h/2) · linearGain вычитается.
    if (data.isFlying) state.deltaPosition = state.deltaPosition - (0.5f * h) * data.linearGain;
}

// Момент считается в главных осях: ω переводится в них, поправляется и идёт обратно.
void applyGyroscopicTorque(BodyState& state, const BodySolverData& data, const Body& body, float h) {
    if (!data.hasGyroscopicTorque) return;
    const auto orientation = orientationNow(state, body.orientation);
    state.angularVelocity = orientation.rotate(
        solveGyroscopic(orientation.rotateInverse(state.angularVelocity), data.principalInertia, h));
}

// Неявная средняя точка в главных осях: L₂ − L₁ = h L̄ × ω̄. Она же — поворот L₁ на −h ω̄ по Кэли, то есть ровно
// поворот тела, который делает advancePose со скоростью ω̄: в мире L остаётся прежним. Прибавки, а не сами скорости:
// перевод ω в оси тела и обратно на каждом подшаге копил бы округление одного знака (+3 % энергии за 100 с).
FreeTurn freeTurn(Float3 spin, Rotation<float> orientation, const BodySolverData& data, float h) {
    constexpr float kNegligibleTurn = 1e-5f; // рад за подшаг: так медленно шевелятся тела в стопке
    const bool isStill = spin.dot(spin) * h * h < kNegligibleTurn * kNegligibleTurn;
    if (!data.hasGyroscopicTorque || isStill) return {spin, spin};
    const Float3 inertia = data.principalInertia;
    const Float3 start = orientation.rotateInverse(spin);
    const float step = gyroscopicStep(start, inertia, h);
    Float3 change = solveGyroscopic(start, inertia, step) - start;
    for (int i = 0; i < 2; ++i) { // остаток после одной поправки Ньютона
        const Float3 middle = start + 0.5f * change;
        const Float3 momentum{inertia.x * middle.x, inertia.y * middle.y, inertia.z * middle.z};
        const Float3 gain = step * momentum.cross(middle);
        change = {gain.x / inertia.x, gain.y / inertia.y, gain.z / inertia.z};
    }
    const Float3 worldChange = orientation.rotate(change);
    const Float3 middle = spin + 0.5f * worldChange;
    const Float3 unturned = spin + worldChange;
    return {middle, spin + (worldChange + h * (middle.cross(unturned) + turnDrift(middle, unturned, h)))};
}

Vector3 GyroscopicTurn::start(Vector3 velocity, const Rotation<float>& orientation, const BodySolverData& data,
                              float h) {
    const Float3 inertia = data.principalInertia;
    if (!m_isTurning) {
        const Float3 spin = orientation.rotateInverse(toFloat(velocity));
        m_momentum = toReal(orientation.rotate(Float3{inertia.x * spin.x, inertia.y * spin.y, inertia.z * spin.z}));
        m_isTurning = true;
    }
    const Float3 momentum = orientation.rotateInverse(toFloat(m_momentum));
    const Float3 spin =
        orientation.rotate(Float3{momentum.x / inertia.x, momentum.y / inertia.y, momentum.z / inertia.z});
    m_startSpin = toReal(h > 0 ? freeTurn(spin, orientation, data, h).middle : spin);
    return m_startSpin;
}

void integratePose(BodyState& state, float h, float maxSpin) { advancePose(state, h, maxSpin); }

// Непрерывное столкновение остановило тело на доле fraction кадра: сдвиг и поворот укорачиваются, а скорость
// теряет прибавку тяжести за непройденную часть. Угловая скорость вытянутого тела меняется вместе с его поворотом:
// оставить её от конца кадра значит прибавить до 4 % энергии.
void restrictMotion(BodyState& state, const BodySolverData& data, const Body& body, float fraction, Float3 gravityDt) {
    const auto endOrientation = orientationNow(state, body.orientation);
    state.deltaPosition = fraction * state.deltaPosition;
    auto turn = state.deltaRotation;
    // q и −q задают один поворот; берётся тот, у которого scalarPart ≥ 0, — укорочение идёт по короткой дуге.
    if (turn.scalarPart < 0) turn = {-1.0f * turn.vectorPart, -turn.scalarPart};
    state.deltaRotation = normalized<float>({fraction * turn.vectorPart, 1.0f + fraction * (turn.scalarPart - 1.0f)});
    state.linearVelocity = state.linearVelocity - (1.0f - fraction) * gravityDt;
    if (data.hasGyroscopicTorque) {
        const auto orientation = orientationNow(state, body.orientation);
        state.angularVelocity = spinAfterTurn(state.angularVelocity, endOrientation, orientation,
                                              data.principalInertia);
    }
}

// Итог кадра — в Body: поза, импульс p = m v и момент импульса L = I ω (в главных осях тела).
void writeToBody(Body& body, const BodyState& state) {
    const auto& turn = state.deltaRotation;
    const bool turned = turn.scalarPart != 1 || turn.vectorPart.dot(turn.vectorPart) > 0;
    if (turned) { // иначе поза остаётся прежней до бита
        const auto orientation = normalized(product(turn, toFloat(body.orientation)));
        body.orientation = {orientation.scalarPart, orientation.vectorPart.x, orientation.vectorPart.y,
                            orientation.vectorPart.z};
    }
    body.position += toReal(state.deltaPosition);
    if (body.hasInfiniteMass()) return;

    body.linearMomentum = (1 / body.mass.inverseMass) * toReal(state.linearVelocity);
    const auto omega = body.orientation.rotateInverse(toReal(state.angularVelocity));
    const auto inversePrincipal = body.mass.inverseInertia;
    const Vector3 momentInBody{angularMomentumAlongAxis(omega.x, inversePrincipal.x),
                               angularMomentumAlongAxis(omega.y, inversePrincipal.y),
                               angularMomentumAlongAxis(omega.z, inversePrincipal.z)};
    body.angularMomentum = body.orientation.rotate(momentInBody);
}

} // namespace kp
