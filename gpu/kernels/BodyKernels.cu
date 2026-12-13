// Правки тел снаружи шага (CubeBodies.cpp): внешние сила и момент на один шаг и взрыв. Сила действует на каждом подшаге перед
// тяжестью: v ← v + h m⁻¹ F, ω ← ω + h I⁻¹ τ, I⁻¹ — в мировых осях кадра (SolverState), — как у Box3D (solver.c,
// b3IntegrateVelocitiesTask) и у шага процессора (Body::force, torque). Тело без силы ядро не трогает: прибавка нуля меняла
// бы знак нулевой скорости.

namespace {

// Сила и момент относительно центра масс, мировые оси: шесть чисел на тело подряд (CubeBodies::m_wrench).
struct BodyWrench {
    kp::Vector3 force, torque;
    __device__ bool acts() const { return force.x != 0 || force.y != 0 || force.z != 0 || torque.x != 0 || torque.y != 0 || torque.z != 0; }
};

} // namespace

// Сила и момент за подшаг h. Тела под силой в малые острова не входят (cubeForcePin): их скорости — в памяти карты.
extern "C" __global__ void cubeApplyForces(kp::gpu::RigidArrays b, const BodyWrench* wrench, kp::Real h) {
    const int i = threadNumber();
    if (i >= b.dynamic || !wrench[i].acts()) return;
    kp::gpu::SolverState& s = b.state[i];
    s.velocity += (h * s.inverseMass) * wrench[i].force, s.spin += h * s.inverseInertia.times(wrench[i].torque);
}

// Тело под силой делает свой остров большим: малый остров считает подшаги сам (cubeSolveIslands) и внешней силы не видит.
// Запускается после cubeIslandPairs, до cubeIslandSmall, как cubeIslandPin.
extern "C" __global__ void cubeForcePin(const BodyWrench* wrench, int dynamic, const int* parent, const int* touched, int* pairsIn, int limit) {
    const int i = threadNumber();
    if (i < dynamic && touched[i] && wrench[i].acts()) __atomic_fetch_add(&pairsIn[parent[i]], limit + 1, __ATOMIC_RELAXED);
}

// Взрыв в точке center (окно gpu-show, щелчок мышью): телам с массой ближе radius — прибавка скорости speed от центра и вверх,
// к краю — до нуля. Скорость тела живёт между кадрами (SolverState::velocity): следующий кадр начнётся с неё. Спящее тело
// взрыв будит: счёт его покоя — меньше нуля (SleepKernels.cu).
extern "C" __global__ void cubeBlast(kp::gpu::RigidArrays b, kp::Vector3 center, kp::Real radius, kp::Real speed) {
    const int i = threadNumber();
    if (i >= b.dynamic || b.inverseMass[i] == 0) return;
    const kp::Vector3 d = b.position[i] - center;
    const kp::Real r = d.length();
    if (r >= radius) return;
    const kp::Vector3 away = r > kp::Real(1e-6) ? (1 / r) * d : kp::Vector3{0, 1, 0};
    b.state[i].velocity += (speed * (1 - r / radius)) * (away + kp::Vector3{0, kp::Real(0.6), 0});
    if (b.rest) b.rest[i] = -1;
}
