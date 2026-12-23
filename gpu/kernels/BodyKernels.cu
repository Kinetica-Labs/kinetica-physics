// Правки тел снаружи шага (CubeBodies.cpp): внешние сила и момент на один шаг и взрыв. Сила действует на каждом подшаге перед
// тяжестью: v ← v + h m⁻¹ F, ω ← ω + h I⁻¹ τ, I⁻¹ — в мировых осях кадра (SolverState), — как у Box3D (solver.c,
// b3IntegrateVelocitiesTask) и у шага процессора (Body::force, torque). Тело без силы не трогается: прибавка нуля меняла
// бы знак нулевой скорости.

namespace {

// Сила и момент относительно центра масс, мировые оси: шесть чисел на тело подряд (CubeBodies::m_wrench).
struct BodyWrench {
    kp::Vector3 force, torque;
    __device__ bool acts() const { return force.x != 0 || force.y != 0 || force.z != 0 || torque.x != 0 || torque.y != 0 || torque.z != 0; }
};

// Сила и момент за подшаг h. Тело без силы не трогается.
__device__ void pushBody(kp::gpu::SolverState& s, const BodyWrench& wrench, kp::Real h) {
    if (wrench.acts()) s.velocity += (h * s.inverseMass) * wrench.force, s.spin += h * s.inverseInertia.times(wrench.torque);
}

} // namespace

// Тела вне малых островов: малый остров считает подшаги сам и силу прикладывает сам (accelerate, CubeIslandSolver.cu).
extern "C" __global__ void cubeApplyForces(kp::gpu::RigidArrays b, const BodyWrench* wrench, const int* islandOf, kp::Real h) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) pushBody(b.state[i], wrench[i], h);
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
