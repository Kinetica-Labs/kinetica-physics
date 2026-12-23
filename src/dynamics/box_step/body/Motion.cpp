// Движение тела в шаге как Box3D: свойства на кадр, скорость и поза за подшаг, итог кадра — обратно в Body.
// Внутри кадра тело копит сдвиг deltaPosition и поворот deltaRotation (имена Box3D, b3BodyState) от позы начала кадра; Body меняется только в publish.

#include "PoseIntegration.h"

namespace kp::boxstep {
namespace {

// Одна поправка Ньютона от ω₂ = ω₁ к I(ω₂ − ω₁) + h ω̄ × Iω̄ = 0, ω̄ = (ω₁ + ω₂)/2, в главных осях: неявная средняя точка
// (у Box3D, b3IntegrateVelocitiesTask, — неявный Эйлер с якобианом по h: он гасит прецессию гироскопа). inertia — главные
// моменты, кг·м²; ω — в главных осях, рад/с.
F3 solveGyroscopic(F3 omega, F3 inertia, float h)
{
    const F3& i = inertia;
    const F3 angularMomentum{i.x * omega.x, i.y * omega.y, i.z * omega.z};
    const F3 residual = h * omega.cross(angularMomentum);
    const float half = 0.5f * h;
    const F3 x{i.x, half * (i.x - i.z) * omega.z, half * (i.y - i.x) * omega.y};
    const F3 y{half * (i.z - i.y) * omega.z, i.y, half * (i.y - i.x) * omega.x};
    const F3 z{half * (i.z - i.y) * omega.y, half * (i.x - i.z) * omega.x, i.z};
    const float determinant = x.dot(y.cross(z));
    if (determinant == 0) return omega;
    // Правило Крамера для якобиана [x y z].
    const F3 correction{residual.dot(y.cross(z)), x.dot(residual.cross(z)), x.dot(y.cross(residual))};
    return omega - (1.0f / determinant) * correction;
}

// Гироскопический момент нужен телу с заметно разными главными моментами: отклонение от среднего больше 20 %.
bool needsGyroscopic(F3 principal)
{
    const float mean = (principal.x + principal.y + principal.z) / 3.0f;
    const F3 deviation = principal - F3{mean, mean, mean};
    return 2.0f * deviation.dot(deviation) > 3.0f * 0.2f * 0.2f * mean * mean;
}

} // namespace

// Всё, что за кадр не меняется: масса, инерция в осях мира, прибавка скорости от сил за подшаг h, затухание.
BodySolverData properties(const Body& body, Vector3 gravity, float h)
{
    BodySolverData data{};
    data.dynamic = !body.isStatic();
    data.moving = data.dynamic || isDriven(body);
    if (!data.dynamic) {
        data.dampV = data.dampW = 1.0f;
        return data;
    }
    data.invMass = float(body.mass.inverseMass);
    const auto world = inverseInertiaInWorld(body);
    data.inverseInertia = {float(world.rows[0].x), float(world.rows[0].y), float(world.rows[0].z), float(world.rows[1].y), float(world.rows[1].z), float(world.rows[2].z)};
    data.dv = (h * data.invMass) * narrow(body.force) + h * narrow(gravity);
    data.dw = h * data.inverseInertia.apply(narrow(body.torque));
    // Затухание v ← v / (1 + h c), как у Box3D и ReactPhysics3D.
    data.dampV = 1.0f / (1.0f + h * float(body.linearDamping));
    data.dampW = 1.0f / (1.0f + h * float(body.angularDamping));
    const F3 inverse = narrow(body.mass.inverseInertia);
    data.principal = {reciprocal(inverse.x), reciprocal(inverse.y), reciprocal(inverse.z)};
    data.gyro = needsGyroscopic(data.principal);
    data.fastRotation = body.allowFastRotation;
    return data;
}

void integrateVelocity(BodyState& state, const BodySolverData& data, const Body& body, float h)
{
    state.v = data.dv + data.dampV * state.v;
    state.w = data.dw + data.dampW * state.w;
    // x += h·v₀ + h²a/2, а сдвиг подшага — h·(v₀ + h·a): без поправки полёт теряет h·v/2 высоты на каждом подъёме.
    if (data.flight) state.deltaPosition = state.deltaPosition - (0.5f * h) * data.dv;
    if (data.gyro) {
        const auto orientation = product(state.deltaRotation, narrow(body.orientation));
        state.w = orientation.rotate(solveGyroscopic(orientation.inverse(state.w), data.principal, h));
    }
}

void integratePosition(BodyState& state, float h, float maxSpin) { advancePose(state, h, maxSpin); }

// Непрерывное столкновение остановило тело на доле fraction кадра: сдвиг и поворот укорачиваются, а скорость
// теряет прибавку тяжести за непройденную часть.
void restrictMotion(BodyState& state, float fraction, F3 gravityDt)
{
    state.deltaPosition = fraction * state.deltaPosition;
    auto turn = state.deltaRotation;
    if (turn.w < 0) turn = {-1.0f * turn.v, -turn.w}; // короткий путь поворота
    state.deltaRotation = normalized<float>({fraction * turn.v, 1.0f + fraction * (turn.w - 1.0f)});
    state.v = state.v - (1.0f - fraction) * gravityDt;
}

// Итог кадра — в Body: поза, импульс и момент импульса (L = I ω в главных осях).
void publish(Body& body, const BodyState& state)
{
    const auto& turn = state.deltaRotation;
    if (turn.w != 1 || turn.v.dot(turn.v) > 0) { // не повернулось — поза прежняя до бита
        const auto orientation = normalized(product(turn, narrow(body.orientation)));
        body.orientation = {orientation.w, orientation.v.x, orientation.v.y, orientation.v.z};
    }
    body.position += real(state.deltaPosition);
    if (body.isStatic()) return;
    body.linearMomentum = (1 / body.mass.inverseMass) * real(state.v);
    const auto omega = body.orientation.rotateInverse(real(state.w));
    const auto inverse = body.mass.inverseInertia;
    const Vector3 local{inverse.x > 0 ? omega.x / inverse.x : 0, inverse.y > 0 ? omega.y / inverse.y : 0,
                        inverse.z > 0 ? omega.z / inverse.z : 0};
    body.angularMomentum = body.orientation.rotate(local);
}

} // namespace kp::boxstep
