// --- Сочленения массового режима M2. Включается в конец Kernels.cu после CubeKernels.cu ---
// Мягкая связь Box3D на подшагах (box3d/src/joint.c, spherical_joint.c, revolute_joint.c, prismatic_joint.c, weld_joint.c).
// Запертые перемещения и повороты решаются своей матрицей отклика (3 × 3 — все, 2 × 2 — поперёк главной оси); по свободе шарнира
// и ползуна — привод скорости и пределы хода. Сочленения одного цвета общих подвижных тел не имеют (раскраска — один раз на
// процессоре, CubeJoints.cpp): нить на сочленение. Тела сочленений в малые острова не входят (cubeIslandPin): их решают проходы
// по карте — все сочленения, затем все контакты (у Box3D они идут вперемежку по цветам общей раскраски, solver.c; разрыв на
// сценах сравнения совпал с его до 1 %).

namespace {

// Сочленение решателя: простые данные; раскладка во float — как у JointF в CubeJoints.cpp (сверяет cubeJointLayout). Ось и
// поворот покоя — всё, что связям нужно от рамок сочленения движка (joints/Joint.h: frameA, frameB, x — главная ось):
// axisA = frameA x, axisB = frameB x, rest = frameA frameB⁻¹; поворот рамки вокруг своей оси x ни в одну связь не входит.
struct SolverJoint {
    int a, b;                                  // тела на карте
    kp::gpu::JointKind kind;
    kp::Vector3 anchorA, anchorB;              // точка сочленения в осях каждого тела
    kp::Vector3 axisA, axisB;                  // главная ось в осях каждого тела, единичная: ось шарнира, ход ползуна
    kp::Quaternion rest;                       // поворот тела B в осях тела A, при котором рамки сочленения совпадают
    kp::Vector3 linearImpulse, angularImpulse; // накопленные импульсы запертых свобод в мировых осях: тёплый старт подшага и кадра
    kp::Real driveImpulse, lowerImpulse, upperImpulse; // то же по свободе шарнира и ползуна: привод и два предела хода
};

// Привод и пределы свободы шарнира и ползуна (joints/SingleFreedomJoint.h); раскладка — как у CubeJoints::Drive.
struct JointDrive {
    kp::Real speed, strength; // привод держит скорость speed, рад/с или м/с, силой не больше strength, Н·м или Н
    kp::Real lower, upper;    // пределы координаты, рад или м
    int hold, limited;        // привод включён; пределы заданы
};

// Постоянные подшага для сочленений: мягкость запертых свобод и h, с.
struct JointStep {
    Softness soft;
    kp::Real h;
};

// Относительное движение пары, которым занята связь: поворот (ω_B − ω_A) или перемещение точки с плечами rA, rB.
struct Way {
    kp::Vector3 rA, rB;
    bool turn;
};

// Сочленение в мире на этом подшаге: повороты тел (поворот за кадр поверх поворота начала кадра), плечи точек сочленения и
// apart — на сколько точка тела B ушла от точки тела A, м (тёплому старту нужно только у ползуна).
struct JointPlace {
    kp::Quaternion qA, qB;
    kp::Vector3 rA, rB, apart;
};

__device__ __attribute__((always_inline)) JointPlace placeOf(const kp::gpu::RigidArrays& b, const SolverJoint& j, const PairBodies& s, bool apart) {
    const kp::Quaternion qA = s.a.turn * b.orientation[j.a], qB = s.b.turn * b.orientation[j.b];
    const kp::Vector3 rA = qA.rotate(j.anchorA), rB = qB.rotate(j.anchorB);
    return {qA, qB, rA, rB, apart ? (b.position[j.b] - b.position[j.a]) + (s.b.shift - s.a.shift) + (rB - rA) : kp::Vector3{}};
}

// Поворот тела B от положения, где рамки совпадают, в осях тела A: (qA⁻¹ qB) rest⁻¹.
__device__ __attribute__((always_inline)) kp::Quaternion turnOf(const SolverJoint& j, const JointPlace& p) {
    return (p.qA.conjugate() * p.qB) * j.rest.conjugate();
}

// Тот же поворот вектором малого поворота в мире, рад: 2 vec — ошибка запертых поворотов жёсткого сочленения и ползуна; её
// производная — ω_B − ω_A.
__device__ __attribute__((always_inline)) kp::Vector3 turnError(const SolverJoint& j, const JointPlace& p) {
    const kp::Quaternion e = turnOf(j, p);
    return (e.w < 0 ? kp::Real(-2) : kp::Real(2)) * p.qA.rotate({e.x, e.y, e.z});
}

// Координата свободы: ход точки B вдоль оси axis (SliderJoint::coordinate) или угол шарнира — поворот turnOf вокруг оси тела A,
// от −π до π: 2 arctg(vec · axisA / w). У процессора угол считается по осям y рамок (HingeJoint::coordinate): то же число,
// пока оси шарнира двух тел совпадают.
__device__ __attribute__((always_inline)) kp::Real coordinateOf(const SolverJoint& j, const JointPlace& p, kp::Vector3 axis, bool slider) {
    if (slider) return p.apart.dot(axis);
    const kp::Quaternion e = turnOf(j, p);
    const kp::Real along = kp::Vector3{e.x, e.y, e.z}.dot(j.axisA);
    return 2 * (e.w < 0 ? kp::atan2(-along, -e.w) : kp::atan2(along, e.w));
}

// x из K x = r, K — столбцами x, y, z (3 × 3), правилом Крамера; вырожденная матрица — нули (связь ни на что не действует).
__device__ __attribute__((always_inline)) kp::Vector3 solveColumns(kp::Vector3 x, kp::Vector3 y, kp::Vector3 z, kp::Vector3 r) {
    const kp::Vector3 yz = y.cross(z);
    const kp::Real det = x.dot(yz);
    if (det == 0) return {};
    return (1 / det) * kp::Vector3{r.dot(yz), x.dot(r.cross(z)), x.dot(y.cross(r))};
}

// Импульс P (угловой — для поворота): телу B — он, телу A — противоположный.
__device__ __attribute__((always_inline)) void impart(PairBodies& s, const Way& way, kp::Vector3 P) {
    if (way.turn) s.a.spin -= s.a.inverseInertia.times(P), s.b.spin += s.b.inverseInertia.times(P);
    else apply(s, way.rA, way.rB, P);
}

// Скорость относительного движения: ω_B − ω_A или скорость точки B относительно точки A.
__device__ __attribute__((always_inline)) kp::Vector3 speedOf(const PairBodies& s, const Way& way) {
    return way.turn ? s.b.spin - s.a.spin : velocityAt(s, way.rA, way.rB);
}

// Отклик движения на единичный импульс d: (IA + IB) d у поворота, (mA + mB) d + (IA (rA × d)) × rA + (IB (rB × d)) × rB у точки.
__device__ __attribute__((always_inline)) kp::Vector3 response(const PairBodies& s, const Way& way, kp::Vector3 d) {
    if (way.turn) return s.a.inverseInertia.times(d) + s.b.inverseInertia.times(d);
    return (s.a.inverseMass + s.b.inverseMass) * d + s.a.inverseInertia.times(way.rA.cross(d)).cross(way.rA) + s.b.inverseInertia.times(way.rB.cross(d)).cross(way.rB);
}

// Движение заперто целиком (точка шарового, поворот жёсткого): ΔP = −K⁻¹ · доля · (скорость + поправка · error) − возврат · P;
// error — уход от нужного положения: м или вектор малого поворота, рад.
__device__ __attribute__((always_inline)) void lockAll(PairBodies& s, const Way& way, kp::Vector3 error, kp::Vector3& impulse, const Softness& k) {
    const kp::Vector3 wanted = k.massScale * (speedOf(s, way) + k.biasRate * error);
    const kp::Vector3 solved = solveColumns(response(s, way, {1, 0, 0}), response(s, way, {0, 1, 0}), response(s, way, {0, 0, 1}), wanted);
    const kp::Vector3 change = -solved - k.impulseScale * impulse;
    impulse += change, impart(s, way, change);
}

// Движение заперто поперёк главной оси, вдоль единичных u и v (поворот шарнира, перемещение ползуна): то же двумя строками,
// матрица отклика 2 × 2.
__device__ __attribute__((always_inline)) void lockAcross(PairBodies& s, const Way& way, kp::Vector3 u, kp::Vector3 v, kp::Vector3 error, kp::Vector3& impulse,
                                                          const Softness& k) {
    const kp::Vector3 ku = response(s, way, u), kv = response(s, way, v), speed = speedOf(s, way);
    const kp::Real uu = u.dot(ku), uv = u.dot(kv), vv = v.dot(kv), det = uu * vv - uv * uv;
    if (det == 0) return;
    const kp::Real ru = k.massScale * (speed.dot(u) + k.biasRate * error.dot(u)), rv = k.massScale * (speed.dot(v) + k.biasRate * error.dot(v));
    const kp::Real alongU = -(vv * ru - uv * rv) / det - k.impulseScale * impulse.dot(u);
    const kp::Real alongV = -(uu * rv - uv * ru) / det - k.impulseScale * impulse.dot(v);
    const kp::Vector3 change = alongU * u + alongV * v;
    impulse += change, impart(s, way, change);
}

// Предел хода свободы вдоль axis: side = +1 — нижний, −1 — верхний; gap — сколько до него осталось. Односторонняя связь,
// только отталкивает: до предела скорость сближения не больше gap / h (запас Box3D), за пределом — мягкая поправка.
// Возвращает новый накопленный импульс предела.
__device__ __attribute__((always_inline)) kp::Real stopAt(PairBodies& s, const Way& way, kp::Vector3 axis, kp::Real mass, kp::Real gap, kp::Real side, kp::Real impulse,
                                                          const JointStep& step, const Softness& k) {
    const bool ahead = gap > 0;
    const kp::Real bias = ahead ? gap / step.h : k.biasRate * gap, massScale = ahead ? kp::Real(1) : k.massScale, impulseScale = ahead ? kp::Real(0) : k.impulseScale;
    const kp::Real raw = impulse - massScale * mass * (side * speedOf(s, way).dot(axis) + bias) - impulseScale * impulse, total = raw > 0 ? raw : kp::Real(0);
    impart(s, way, (side * (total - impulse)) * axis);
    return total;
}

// Привод и пределы свободы вдоль axis при координате at (Box3D revolute_joint.c, prismatic_joint.c). Привод скорости:
// Δp = −m (v − speed), накопленный за подшаг импульс — в пределах ±strength · h.
__device__ __attribute__((always_inline)) void driveAlong(PairBodies& s, SolverJoint& j, const JointDrive& d, const Way& way, kp::Vector3 axis, kp::Real at,
                                                          const JointStep& step, const Softness& k) {
    const kp::Real stiffness = axis.dot(response(s, way, axis)), mass = stiffness > 0 ? 1 / stiffness : 0;
    if (d.hold) {
        const kp::Real most = d.strength * step.h, wanted = j.driveImpulse - mass * (speedOf(s, way).dot(axis) - d.speed);
        const kp::Real total = wanted < -most ? -most : wanted > most ? most : wanted;
        impart(s, way, (total - j.driveImpulse) * axis), j.driveImpulse = total;
    }
    if (d.limited) {
        j.lowerImpulse = stopAt(s, way, axis, mass, at - d.lower, 1, j.lowerImpulse, step, k);
        j.upperImpulse = stopAt(s, way, axis, mass, d.upper - at, -1, j.upperImpulse, step, k);
    }
}

// Тёплый старт: накопленные импульсы — телам. Импульс запертых свобод шарнира и ползуна перед этим очищается от составляющей
// вдоль главной оси: ось повернулась, а вдоль неё сочленение свободно. Импульс выключенного привода и снятых пределов
// обнуляется (Box3D b3RevoluteJoint_EnableMotor): иначе привод, выключенный под нагрузкой, толкал бы последним импульсом и дальше.
__device__ __attribute__((always_inline)) void warmStart(PairBodies& s, SolverJoint& j, const JointPlace& p, const Way& turns, const Way& point, bool slider,
                                                         const JointDrive* drive) {
    const kp::Vector3 axis = p.qA.rotate(j.axisA);
    if (j.kind == kp::gpu::JointKind::Hinge) j.angularImpulse -= j.angularImpulse.dot(axis) * axis;
    if (slider) j.linearImpulse -= j.linearImpulse.dot(axis) * axis;
    impart(s, turns, j.angularImpulse), impart(s, point, j.linearImpulse);
    if (!drive) return;
    if (!drive->hold) j.driveImpulse = 0;
    if (!drive->limited) j.lowerImpulse = j.upperImpulse = 0;
    impart(s, slider ? point : turns, (j.driveImpulse + j.lowerImpulse - j.upperImpulse) * axis);
}

// Проход решения: привод и пределы свободы, затем запертые повороты, затем запертые перемещения. Шарнир запирает поворот
// поперёк оси: оси тел a = qA axisA и b = qB axisB обязаны совпадать, ошибка — a × b; ползун — весь поворот и перемещение
// поперёк оси. Поперёк оси строки идут вдоль u и v — любой пары единичных векторов: ответ от её выбора не зависит.
__device__ __attribute__((always_inline)) void lockJoint(PairBodies& s, SolverJoint& j, const JointPlace& p, const Way& turns, const Way& point, bool slider,
                                                         const JointDrive* drive, const JointStep& step, const Softness& k) {
    const bool hinge = j.kind == kp::gpu::JointKind::Hinge;
    kp::Vector3 u, v;
    if (hinge || slider) {
        const kp::Vector3 axis = p.qA.rotate(j.axisA);
        u = tangentOf(axis), v = axis.cross(u);
        if (drive) driveAlong(s, j, *drive, slider ? point : turns, axis, drive->limited ? coordinateOf(j, p, axis, slider) : kp::Real(0), step, k);
        if (hinge) lockAcross(s, turns, u, v, axis.cross(p.qB.rotate(j.axisB)), j.angularImpulse, k);
    }
    if (slider || j.kind == kp::gpu::JointKind::Weld) lockAll(s, turns, turnError(j, p), j.angularImpulse, k);
    if (slider) lockAcross(s, point, u, v, p.apart, j.linearImpulse, k);
    else lockAll(s, point, p.apart, j.linearImpulse, k);
}

// Фаза одного сочленения: 0 — тёплый старт, 1 — решение с поправкой положения (step.soft), 2 — расслабление: то же без
// поправки. full — исполнение для сцен с ползунами и приводами; без него (постоянная при сборке) их ветви выброшены, и ядро —
// то же короткое, что было до них: полное вдвое длиннее (4 103 команды против 2 032) и на процессоре медленнее на 1,3 %
// (цепи 20 480 звеньев, шесть парных кругов — все шесть в одну сторону). drive — привод и пределы этого сочленения или ноль.
// У ползуна импульсы приложены в точке тела B: плечо тела A — до неё же.
__device__ __attribute__((always_inline)) void solveJoint(const kp::gpu::RigidArrays& b, SolverJoint& record, const JointDrive* drive, bool full, int phase,
                                                          const JointStep& step) {
    SolverJoint j = record;
    PairBodies s{b.state[j.a], b.state[j.b]};
    const bool slider = full && j.kind == kp::gpu::JointKind::Slider;
    if (!slider && j.kind != kp::gpu::JointKind::Hinge) drive = nullptr;
    const JointPlace p = placeOf(b, j, s, phase != 0 || slider);
    const Way turns{{}, {}, true}, point{slider ? p.rA + p.apart : p.rA, p.rB, false};
    if (phase == 0) warmStart(s, j, p, turns, point, slider, drive);
    else lockJoint(s, j, p, turns, point, slider, drive, step, phase == 1 ? step.soft : Softness{0, 1, 0});
    record.linearImpulse = j.linearImpulse, record.angularImpulse = j.angularImpulse;
    if (drive) record.driveImpulse = j.driveImpulse, record.lowerImpulse = j.lowerImpulse, record.upperImpulse = j.upperImpulse;
    if (j.a < b.dynamic) b.state[j.a].velocity = s.a.velocity, b.state[j.a].spin = s.a.spin;
    if (j.b < b.dynamic) b.state[j.b].velocity = s.b.velocity, b.state[j.b].spin = s.b.spin;
}

} // namespace

// Фаза сочленений одного цвета (count штук с места first) в сцене без ползунов и приводов: шаровые, шарниры, жёсткие.
extern "C" __global__ void cubeSolveJoints(kp::gpu::RigidArrays b, SolverJoint* joints, int first, int count, int phase, JointStep step) {
    const int t = threadNumber();
    if (t < count) solveJoint(b, joints[first + t], nullptr, false, phase, step);
}

// То же в сцене с ползунами или приводами: drives — приводы и пределы в порядке сочленений; нулевой указатель — приводов нет.
extern "C" __global__ void cubeSolveDrivenJoints(kp::gpu::RigidArrays b, SolverJoint* joints, const JointDrive* drives, int first, int count, int phase, JointStep step) {
    const int t = threadNumber();
    if (t < count) solveJoint(b, joints[first + t], drives ? drives + first + t : nullptr, true, phase, step);
}

// Тело с сочленением (jointed — их номера) делает свой остров большим: малый остров решается целиком своим ядром
// (cubeSolveIslands), а сочленениям нужны проходы по карте. Запускается после cubeIslandPairs, до cubeIslandSmall. И не спит
// (rest — счёт покоя тел, SleepKernels.cu; без сна — нулевой указатель): сочленения спящих тел никто бы не решал.
extern "C" __global__ void cubeIslandPin(const int* jointed, int count, const int* parent, const int* touched, int* pairsIn, int limit, kp::Real* rest) {
    const int t = threadNumber();
    if (t >= count) return;
    if (rest) rest[jointed[t]] = 0;
    if (touched[jointed[t]]) __atomic_fetch_add(&pairsIn[parent[jointed[t]]], limit + 1, __ATOMIC_RELAXED);
}

// Размеры записи сочленения и записи привода у этого модуля — сверка раскладки с процессором.
extern "C" __global__ void cubeJointLayout(int* size) {
    if (threadNumber() == 0) size[0] = int(sizeof(SolverJoint)), size[1] = int(sizeof(JointDrive));
}
