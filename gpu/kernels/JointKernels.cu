// --- Сочленения массового режима M2. Включается в конец Kernels.cu после CubeKernels.cu ---
// Мягкая связь Box3D на подшагах (box3d/src/joint.c, spherical_joint.c, revolute_joint.c, weld_joint.c): общая точка двух тел —
// три смещения одной матрицей отклика; поворот — две строки поперёк оси (шарнир) или три (сварка) своей матрицей. Сочленения
// одного цвета общих подвижных тел не имеют (раскраска — один раз на процессоре, CubeJoints.cpp): нить на сочленение. Тела
// сочленений в малые острова не входят (cubeIslandPin): их решают проходы по карте — все сочленения, затем все контакты (у
// Box3D они идут вперемежку по цветам общей раскраски, solver.c; разрыв на сценах сравнения совпал с его до 1 %).

namespace {

// Сочленение решателя: простые данные; раскладка во float — как у JointF в CubeJoints.cpp (сверяет cubeJointLayout).
struct SolverJoint {
    int a, b;                                  // тела на карте
    int lockedTurns;                           // запертых поворотов: 0 — шаровое, 2 — шарнир, 3 — сварка
    kp::Vector3 anchorA, anchorB;              // общая точка в осях каждого тела
    kp::Vector3 axisA, axisB;                  // ось шарнира в осях каждого тела, единичная
    kp::Quaternion rest;                       // поворот тела B в осях тела A при создании (сварка)
    kp::Vector3 linearImpulse, angularImpulse; // накопленные импульсы в мировых осях: тёплый старт подшага и следующего кадра
};

// x из K x = r, K — столбцами x, y, z (3 × 3), правилом Крамера; вырожденная матрица — нули (связь ни на что не действует).
__device__ __attribute__((always_inline)) kp::Vector3 solveColumns(kp::Vector3 x, kp::Vector3 y, kp::Vector3 z, kp::Vector3 r) {
    const kp::Vector3 yz = y.cross(z);
    const kp::Real det = x.dot(yz);
    if (det == 0) return {};
    return (1 / det) * kp::Vector3{r.dot(yz), x.dot(r.cross(z)), x.dot(y.cross(r))};
}

// Угловой импульс L: телу B — он, телу A — противоположный.
__device__ __attribute__((always_inline)) void twist(PairBodies& s, kp::Vector3 L) {
    s.a.spin -= s.a.inverseInertia.times(L), s.b.spin += s.b.inverseInertia.times(L);
}

// Отклик относительного вращения на единичный угловой импульс d: (IA + IB) d.
__device__ __attribute__((always_inline)) kp::Vector3 turnResponse(const PairBodies& s, kp::Vector3 d) {
    return s.a.inverseInertia.times(d) + s.b.inverseInertia.times(d);
}

// Отклик общей точки на единичный импульс d: (mA + mB) d + (IA (rA × d)) × rA + (IB (rB × d)) × rB.
__device__ __attribute__((always_inline)) kp::Vector3 pointResponse(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 d) {
    return (s.a.inverseMass + s.b.inverseMass) * d + s.a.inverseInertia.times(rA.cross(d)).cross(rA) + s.b.inverseInertia.times(rB.cross(d)).cross(rB);
}

// Общая точка: ΔP = −K⁻¹ · доля · (скорость точки B относительно A + поправка · apart) − возврат · P; apart — на сколько
// точка тела B ушла от точки тела A, м.
__device__ __attribute__((always_inline)) void lockPoint(PairBodies& s, SolverJoint& j, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 apart, const Softness& k) {
    const kp::Vector3 wanted = k.massScale * (velocityAt(s, rA, rB) + k.biasRate * apart);
    const kp::Vector3 solved = solveColumns(pointResponse(s, rA, rB, {1, 0, 0}), pointResponse(s, rA, rB, {0, 1, 0}), pointResponse(s, rA, rB, {0, 0, 1}), wanted);
    const kp::Vector3 change = -solved - k.impulseScale * j.linearImpulse;
    j.linearImpulse += change, apply(s, rA, rB, change);
}

// Сварка: ошибка — вектор малого поворота, на который тело B ушло от своего места в осях A: 2 vec((qA⁻¹ qB) rest⁻¹), в мир —
// поворотом qA; её производная — ω_B − ω_A. ΔL = −K⁻¹ · доля · (ω_B − ω_A + поправка · ошибка) − возврат · L.
__device__ __attribute__((always_inline)) void lockTurns(PairBodies& s, SolverJoint& j, kp::Quaternion qA, kp::Quaternion qB, const Softness& k) {
    const kp::Quaternion e = (qA.conjugate() * qB) * j.rest.conjugate();
    const kp::Vector3 error = (e.w < 0 ? kp::Real(-2) : kp::Real(2)) * qA.rotate({e.x, e.y, e.z});
    const kp::Vector3 wanted = k.massScale * (s.b.spin - s.a.spin + k.biasRate * error);
    const kp::Vector3 solved = solveColumns(turnResponse(s, {1, 0, 0}), turnResponse(s, {0, 1, 0}), turnResponse(s, {0, 0, 1}), wanted);
    const kp::Vector3 change = -solved - k.impulseScale * j.angularImpulse;
    j.angularImpulse += change, twist(s, change);
}

// Шарнир: оси тел a = qA axisA и b = qB axisB обязаны совпадать; ошибка — a × b: поперёк оси, величиной в синус угла между
// ними, производная — (ω_B − ω_A) поперёк оси. Две строки вдоль u и v поперёк a, матрица отклика 2 × 2.
__device__ __attribute__((always_inline)) void lockAxis(PairBodies& s, SolverJoint& j, kp::Quaternion qA, kp::Quaternion qB, const Softness& k) {
    const kp::Vector3 a = qA.rotate(j.axisA), u = tangentOf(a), v = a.cross(u), error = a.cross(qB.rotate(j.axisB)), spin = s.b.spin - s.a.spin;
    const kp::Vector3 ku = turnResponse(s, u), kv = turnResponse(s, v);
    const kp::Real uu = u.dot(ku), uv = u.dot(kv), vv = v.dot(kv), det = uu * vv - uv * uv;
    if (det == 0) return;
    const kp::Real ru = k.massScale * (spin.dot(u) + k.biasRate * error.dot(u)), rv = k.massScale * (spin.dot(v) + k.biasRate * error.dot(v));
    const kp::Real alongU = -(vv * ru - uv * rv) / det - k.impulseScale * j.angularImpulse.dot(u);
    const kp::Real alongV = -(uu * rv - uv * ru) / det - k.impulseScale * j.angularImpulse.dot(v);
    const kp::Vector3 change = alongU * u + alongV * v;
    j.angularImpulse += change, twist(s, change);
}

} // namespace

// Фаза сочленений одного цвета (count штук с места first): 0 — тёплый старт, 1 — решение с поправкой положения (soft),
// 2 — расслабление: то же без поправки. Поворот тела — поворот за кадр поверх поворота начала кадра; у шарнира накопленный
// угловой импульс перед тёплым стартом очищается от составляющей вдоль оси: ось повернулась, а вокруг неё шарнир свободен.
extern "C" __global__ void cubeSolveJoints(kp::gpu::RigidArrays b, SolverJoint* joints, int first, int count, int phase, Softness soft) {
    const int t = threadNumber();
    if (t >= count) return;
    SolverJoint j = joints[first + t];
    PairBodies s{b.state[j.a], b.state[j.b]};
    const kp::Quaternion qA = s.a.turn * b.orientation[j.a], qB = s.b.turn * b.orientation[j.b];
    const kp::Vector3 rA = qA.rotate(j.anchorA), rB = qB.rotate(j.anchorB);
    if (phase == 0) {
        const kp::Vector3 axis = qA.rotate(j.axisA);
        if (j.lockedTurns == 2) j.angularImpulse -= j.angularImpulse.dot(axis) * axis;
        twist(s, j.angularImpulse), apply(s, rA, rB, j.linearImpulse);
    } else {
        const Softness k = phase == 1 ? soft : Softness{0, 1, 0};
        if (j.lockedTurns == 3) lockTurns(s, j, qA, qB, k);
        else if (j.lockedTurns == 2) lockAxis(s, j, qA, qB, k);
        lockPoint(s, j, rA, rB, (b.position[j.b] - b.position[j.a]) + (s.b.shift - s.a.shift) + (rB - rA), k);
    }
    joints[first + t].linearImpulse = j.linearImpulse, joints[first + t].angularImpulse = j.angularImpulse;
    if (j.a < b.dynamic) b.state[j.a].velocity = s.a.velocity, b.state[j.a].spin = s.a.spin;
    if (j.b < b.dynamic) b.state[j.b].velocity = s.b.velocity, b.state[j.b].spin = s.b.spin;
}

// Тело с сочленением (jointed — их номера) делает свой остров большим: малый остров решается целиком своим ядром
// (cubeSolveIslands), а сочленениям нужны проходы по карте. Запускается после cubeIslandPairs, до cubeIslandSmall.
extern "C" __global__ void cubeIslandPin(const int* jointed, int count, const int* parent, const int* touched, int* pairsIn, int limit) {
    const int t = threadNumber();
    if (t < count && touched[jointed[t]]) __atomic_fetch_add(&pairsIn[parent[jointed[t]]], limit + 1, __ATOMIC_RELAXED);
}

// Размер записи сочленения у этого модуля — сверка раскладки с процессором.
extern "C" __global__ void cubeJointLayout(int* size) {
    if (threadNumber() == 0) *size = int(sizeof(SolverJoint));
}
