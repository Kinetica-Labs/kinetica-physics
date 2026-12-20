// Что подшаг мягкого шага Box3D делает с одним телом и одной парой (box3d/src/solver.c, contact_solver.c): скорость и позиция
// тела; тёплый старт, толкание, расслабление, трение и отскок пары. Проходы по всем телам и парам — CubeSolver.cu, по малому
// острову — CubeIslandSolver.cu, у процессора пары идут пачками на широких числах — host/WidePairs.h.

namespace {

constexpr int kSolverPoints = 4;

// Пара решателя (Box3D b3ManifoldConstraint) — две записи, как кадр видео: горячая — то, что нужно каждому проходу и нельзя
// вывести; холодная — то, что нужно лишь началу кадра и отскоку. Выводимое (касательная, массы нормалей, касательных и
// кручения, плечо кручения) не хранится, а пересчитывается теми же формулами из тех же чисел — ответ бит в бит; счёт у карты
// свободен, память — нет (Шеннон: передавать больше энтропии незачем; docs/reports/gpu-memory-information-2026-11-26.md).

// Точка решателя (Box3D b3ManifoldConstraintPoint), горячая часть.
struct SolverPoint {
    kp::Vector3 anchorA, anchorB;  // от центров тел к точке в начале кадра, мир
    kp::Real baseSeparation;       // зазор − n · (anchorB − anchorA): зазор на подшаге — n · d + это число
    kp::Real normalImpulse;        // импульс подшага; переходит в следующий кадр по номеру точки (тёплый старт)
};

// Нормальные импульсы — по точкам, трение — в центре площадки (две касательные блоком 2×2) и кручением вокруг нормали.
struct SolverPair {
    int a, b, count;               // a — подвижное тело; b — подвижное с большим номером или неподвижное
    kp::Vector3 normal;
    kp::Vector3 centerA, centerB;  // центр трения: плечи точек, взвешенные по зазору
    kp::Real frictionImpulse[2], twistImpulse;
    kp::Real friction, restitution;
    SolverPoint points[kSolverPoints];
};
// Во float — 49 слов: нечётный шаг записей в общей памяти острова — нити варпа в разных банках (H128).
static_assert(sizeof(kp::Real) != 4 || sizeof(SolverPair) / 4 % 2 == 1, "шаг пары в общей памяти должен быть нечётным");

// Холодная часть точки: начало кадра (номер — для тёплого старта) и отскок.
struct PointExtra {
    kp::Real relativeVelocity;     // скорость сближения в начале кадра — от неё отскок
    kp::Real restitutionImpulse;   // импульс отскока за кадр
    kp::Real totalNormalImpulse;   // сумма импульсов расслабления за кадр — сжатие; копится только у пар с отскоком
    std::uint32_t id;              // номер точки (HullContact::id): тот же у того же касания на соседних кадрах
};
struct PairExtra {
    PointExtra points[kSolverPoints];
};

// Мягкость контакта (Box3D b3Softness): доля сдвига, масштаб массы и импульса.
struct Softness {
    kp::Real biasRate, massScale, impulseScale;
};

// Постоянные подшага: 1/h, наибольшая скорость выталкивания, порог скорости отскока, мягкость контакта двух подвижных тел
// и подвижного с неподвижным (у Box3D вдвое жёстче: тело не продавливается сквозь пол).
struct SolverStep {
    kp::Real inverseH, contactSpeed, restitutionThreshold;
    Softness contact, fixed;
};

// Два тела пары на время её решения — их записи решателя, прочитанные из памяти карты один раз. У неподвижного тела нули:
// бесконечная масса.
struct PairBodies {
    kp::gpu::SolverState a, b;
};

// Импульс P в точках с плечами rA, rB: телу B — он, телу A — противоположный.
__device__ __attribute__((always_inline)) void apply(PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 P) {
    s.a.velocity -= s.a.inverseMass * P, s.a.spin -= s.a.inverseInertia.times(rA.cross(P));
    s.b.velocity += s.b.inverseMass * P, s.b.spin += s.b.inverseInertia.times(rB.cross(P));
}

// Скорость точки B относительно точки A.
__device__ __attribute__((always_inline)) kp::Vector3 velocityAt(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB) {
    return s.b.velocity + s.b.spin.cross(rB) - s.a.velocity - s.a.spin.cross(rA);
}

// Масса вдоль d при плечах rA, rB: 1 / (mA + mB + (rA × d) · IA (rA × d) + (rB × d) · IB (rB × d)).
__device__ __attribute__((always_inline)) kp::Real massAlong(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 d) {
    const kp::Vector3 ra = rA.cross(d), rb = rB.cross(d);
    const kp::Real k = s.a.inverseMass + s.b.inverseMass + ra.dot(s.a.inverseInertia.times(ra)) + rb.dot(s.b.inverseInertia.times(rb));
    return k > 0 ? 1 / k : 0;
}

// Функции решателя пары встраиваются принудительно: иначе записи двух тел (PairBodies) уходят в стек нити — в память карты.

// Касательная пары по нормали (Box3D b3Perp), единичная; вторая — tangent × normal.
__device__ __attribute__((always_inline)) kp::Vector3 tangentOf(kp::Vector3 n) {
    const kp::Vector3 t = (n.x > kp::Real(0.5) || n.x < kp::Real(-0.5)) ? kp::Vector3{n.y, -n.x, 0} : kp::Vector3{0, n.z, -n.y};
    return (1 / t.length()) * t;
}

// Трение площадки: обратная матрица 2×2 касательных в центре трения (xx, xy, yy) и масса кручения 1 / (n · (IA + IB) n).
struct FrictionMass {
    kp::Real tangent[3], twist;
};

__device__ __attribute__((always_inline)) FrictionMass frictionMassOf(const PairBodies& s, const SolverPair& p, kp::Vector3 tangent) {
    const kp::Vector3 t2 = tangent.cross(p.normal);
    const kp::Vector3 a1 = p.centerA.cross(tangent), a2 = p.centerA.cross(t2), b1 = p.centerB.cross(tangent), b2 = p.centerB.cross(t2);
    const kp::Real m = s.a.inverseMass + s.b.inverseMass;
    const kp::Real k11 = m + a1.dot(s.a.inverseInertia.times(a1)) + b1.dot(s.b.inverseInertia.times(b1));
    const kp::Real k22 = m + a2.dot(s.a.inverseInertia.times(a2)) + b2.dot(s.b.inverseInertia.times(b2));
    const kp::Real k12 = a1.dot(s.a.inverseInertia.times(a2)) + b1.dot(s.b.inverseInertia.times(b2));
    const kp::Real det = k11 * k22 - k12 * k12, inverse = det != 0 ? 1 / det : kp::Real(0);
    const kp::Real twist = p.normal.dot(s.a.inverseInertia.times(p.normal)) + p.normal.dot(s.b.inverseInertia.times(p.normal));
    return {{inverse * k22, -inverse * k12, inverse * k11}, twist > 0 ? 1 / twist : 0};
}

// Плечи точки сейчас (H145): точки ушли с телами с начала кадра, их расхождение делится пополам — сила приложена к обоим телам
// в одной точке мира. С плечами, застывшими на кадр (так у Box3D), пара сил ±P давала бы момент из ниоткуда.
struct Arms {
    kp::Vector3 a, b;
};
// Шар и капсула (поворот кадра −1, RigidArrays::rounded) касаются своей точкой: плоскость под ними её не сдвигает, и расхождение
// целиком уходит в плечо второго тела. С серединой сила опоры шара, уехавшего за кадр вперёд, проходила позади центра и
// раскручивала его — катящийся шар разгонялся.
__device__ __attribute__((always_inline)) bool isRoundTurn(const kp::Quaternion& turn) { return turn.w == -1; }
__device__ __attribute__((always_inline)) Arms armsOf(const PairBodies& s, kp::Vector3 anchorA, kp::Vector3 anchorB) {
    const kp::Vector3 ra = s.a.turn.rotate(anchorA), rb = s.b.turn.rotate(anchorB);
    const kp::Vector3 apart = kp::Real(0.5) * ((s.b.shift - s.a.shift) + (rb - ra) - (anchorB - anchorA));
    if (const bool roundA = isRoundTurn(s.a.turn); roundA != isRoundTurn(s.b.turn)) return roundA ? Arms{ra, rb - (apart + apart)} : Arms{ra + (apart + apart), rb};
    return {ra + apart, rb - apart};
}

// Зазор точки на подшаге — по сдвигам тел с начала кадра.
__device__ __attribute__((always_inline)) kp::Real separationOf(const PairBodies& s, const SolverPair& p, const SolverPoint& q) {
    const kp::Vector3 d = (s.b.shift - s.a.shift) + (s.b.turn.rotate(q.anchorB) - s.a.turn.rotate(q.anchorA));
    return p.normal.dot(d) + q.baseSeparation;
}

// Тёплый старт (Box3D b3WarmStartContacts): накопленные импульсы пары — нормальные по точкам, трение в центре, кручение.
__device__ __attribute__((always_inline)) void warmStart(PairBodies& s, const SolverPair& p) {
    kp::Real total = 0;
    kp::Vector3 momentA, momentB;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        const SolverPoint& point = p.points[q];
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        total += point.normalImpulse, momentA += point.normalImpulse * r.a, momentB += point.normalImpulse * r.b;
    }
    const kp::Vector3 tangent = tangentOf(p.normal);
    const kp::Vector3 f = p.frictionImpulse[0] * tangent + p.frictionImpulse[1] * tangent.cross(p.normal), twist = p.twistImpulse * p.normal;
    const kp::Vector3 linear = f + total * p.normal;
    const Arms c = armsOf(s, p.centerA, p.centerB);
    s.a.velocity -= s.a.inverseMass * linear, s.a.spin -= s.a.inverseInertia.times(momentA.cross(p.normal) + c.a.cross(f) + twist);
    s.b.velocity += s.b.inverseMass * linear, s.b.spin += s.b.inverseInertia.times(momentB.cross(p.normal) + c.b.cross(f) + twist);
}

// Толкание (Box3D b3PushContacts): только нормали, со сдвигом. Зазор больше нуля — сдвиг s / h разрешает сближение ровно до
// касания; перекрытие — мягкий сдвиг max(μ_m β s, −contactSpeed) с масштабами массы и импульса.
__device__ __attribute__((always_inline)) void push(PairBodies& s, SolverPair& p, Softness soft, kp::Real inverseH, kp::Real contactSpeed) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point);
        kp::Real bias = separation * inverseH, massScale = 1, impulseScale = 0;
        if (separation <= 0) {
            const kp::Real softBias = soft.massScale * soft.biasRate * separation;
            bias = softBias > -contactSpeed ? softBias : -contactSpeed, massScale = soft.massScale, impulseScale = soft.impulseScale;
        }
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real impulse = -normalMass * (massScale * vn + bias) - impulseScale * point.normalImpulse;
        const kp::Real total = point.normalImpulse + impulse > 0 ? point.normalImpulse + impulse : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Трение в центре площадки: импульс по двум касательным блоком 2×2, длиной не больше friction · сумма нормальных.
__device__ __attribute__((always_inline)) void centralFriction(PairBodies& s, SolverPair& p, kp::Vector3 tangent, const FrictionMass& mass, kp::Real totalNormal) {
    const Arms c = armsOf(s, p.centerA, p.centerB);
    const kp::Vector3 t2 = tangent.cross(p.normal), vr = velocityAt(s, c.a, c.b);
    const kp::Real v1 = vr.dot(tangent), v2 = vr.dot(t2);
    kp::Real f1 = p.frictionImpulse[0] - (mass.tangent[0] * v1 + mass.tangent[1] * v2), f2 = p.frictionImpulse[1] - (mass.tangent[1] * v1 + mass.tangent[2] * v2);
    const kp::Real limit = p.friction * totalNormal, squared = f1 * f1 + f2 * f2;
    if (squared > limit * limit) {
        const kp::Real scale = limit / kp::sqrt(squared);
        f1 *= scale, f2 *= scale;
    }
    apply(s, c.a, c.b, (f1 - p.frictionImpulse[0]) * tangent + (f2 - p.frictionImpulse[1]) * t2);
    p.frictionImpulse[0] = f1, p.frictionImpulse[1] = f2;
}

// Выталкивание глубоких точек после жёсткого решения нормалей острова: точка глубже kRigidDepth получает скорость расхождения
// β · лишняя глубина, не больше contactSpeed. Расслабление подшага снимет её со скоростей, позиции уже сдвинутся.
constexpr kp::Real kRigidDepth = kp::Real(0.0001); // м
__device__ __attribute__((always_inline)) void pushOut(PairBodies& s, SolverPair& p, Softness soft, kp::Real contactSpeed) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real excess = separationOf(s, p, point) + kRigidDepth;
        if (excess >= 0) continue;
        const kp::Real bias = soft.biasRate * excess > -contactSpeed ? soft.biasRate * excess : -contactSpeed;
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real raw = point.normalImpulse - massAlong(s, r.a, r.b, p.normal) * (velocityAt(s, r.a, r.b).dot(p.normal) + bias), total = raw > 0 ? raw : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Кручение и трение пары по её нормальным импульсам: кручение — не больше friction · Σ плечо · импульс, трение — в центре
// площадки. extra — холодная запись: сумма импульсов копится только у пар с отскоком (больше её никто не читает).
__device__ __attribute__((always_inline)) void rub(PairBodies& s, SolverPair& p, PairExtra* extra) {
    const kp::Vector3 tangent = tangentOf(p.normal);
    const FrictionMass mass = frictionMassOf(s, p, tangent);
    kp::Real totalNormal = 0, twistLimit = 0;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        const kp::Real total = p.points[q].normalImpulse;
        totalNormal += total, twistLimit += (p.points[q].anchorA - p.centerA).length() * total;
        if (p.restitution > 0) extra->points[q].totalNormalImpulse += total;
    }
    const kp::Real limit = p.friction * twistLimit, wanted = p.twistImpulse - mass.twist * p.normal.dot(s.b.spin - s.a.spin);
    const kp::Real twist = wanted > limit ? limit : wanted < -limit ? -limit : wanted;
    s.a.spin -= s.a.inverseInertia.times((twist - p.twistImpulse) * p.normal), s.b.spin += s.b.inverseInertia.times((twist - p.twistImpulse) * p.normal);
    p.twistImpulse = twist;
    centralFriction(s, p, tangent, mass, totalNormal);
}

// Расслабление (Box3D b3SolveContacts): нормали без мягкого сдвига (только сближение до касания), затем кручение и трение.
__device__ __attribute__((always_inline)) void relax(PairBodies& s, SolverPair& p, PairExtra* extra, kp::Real inverseH) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point), bias = separation > 0 ? separation * inverseH : kp::Real(0);
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real raw = point.normalImpulse - normalMass * (vn + bias), total = raw > 0 ? raw : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
    rub(s, p, extra);
}

// Отскок (Box3D b3ApplyRestitution) после подшагов: точка, сближавшаяся в начале кадра быстрее порога и сжатая, получает
// скорость −e · v₀; ограничение Пуассона (импульс отскока не больше e · импульса сжатия) не даёт телу набрать энергию.
__device__ __attribute__((always_inline)) void restitute(PairBodies& s, SolverPair& p, PairExtra& extra, kp::Real inverseH, kp::Real threshold) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        PointExtra& cold = extra.points[q];
        const kp::Real compression = cold.totalNormalImpulse - cold.restitutionImpulse;
        const bool armed = cold.relativeVelocity < -threshold && compression > 0;
        const kp::Real separation = separationOf(s, p, point);
        const kp::Real bias = armed ? p.restitution * cold.relativeVelocity : separation > 0 ? separation * inverseH : kp::Real(0);
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real raw = point.normalImpulse - normalMass * (vn + bias);
        kp::Real impulse = (raw > 0 ? raw : kp::Real(0)) - point.normalImpulse;
        // Импульс сближения — часть импульса, гасящая скорость сближения; остальное — отскок.
        const kp::Real stop = -normalMass * vn > 0 ? -normalMass * vn : kp::Real(0), positive = impulse > 0 ? impulse : kp::Real(0);
        const kp::Real approach = stop < positive ? stop : positive;
        if (armed) {
            const kp::Real allowance = p.restitution * (compression + approach) - cold.restitutionImpulse;
            impulse = impulse < approach + (allowance > 0 ? allowance : 0) ? impulse : approach + (allowance > 0 ? allowance : 0);
        }
        point.normalImpulse += impulse, cold.restitutionImpulse += impulse - approach, cold.totalNormalImpulse += impulse;
        apply(s, r.a, r.b, impulse * p.normal);
    }
}

// Удар в точке до подшагов (как SoftStep::impactSweeps у процессора): если тела пары сойдутся за кадр dt быстрее порога, импульс
// j = −(1 + e) · vₙ · m вдоль нормали, как удар пары в точном шаге. Возвращает, был ли удар. Подшаги решают касания разом, и в
// цепочке шаров покоящиеся не взведены на отскок — слипаются; удары по очереди передают их, как в маятнике Ньютона.
__device__ __attribute__((always_inline)) bool strike(PairBodies& s, const SolverPair& p, const SolverPoint& point, kp::Real dt, kp::Real threshold) {
    const Arms r = armsOf(s, point.anchorA, point.anchorB);
    const kp::Real speed = velocityAt(s, r.a, r.b).dot(p.normal), mass = massAlong(s, r.a, r.b, p.normal);
    if (speed >= -threshold || separationOf(s, p, point) + speed * dt > 0 || mass == 0) return false;
    apply(s, r.a, r.b, (-(1 + p.restitution) * speed * mass) * p.normal);
    return true;
}

// Тела для solvePair: запись тела по номеру, число подвижных (номер не меньше — неподвижное тело: контакт с ним жёстче) и число
// тел с массой (номер не меньше — тело только читают: ведомому и неподвижному решатель скорость не пишет, поэтому пары разных
// тел с одним ведомым идут одним цветом).
struct MapBodies { // в памяти карты
    kp::gpu::SolverState* state;
    int dynamic, massive;
    __device__ kp::gpu::SolverState& operator[](int i) const { return state[i]; }
};

// Фаза пары на записях её тел s: 0 — тёплый старт, 1 — толкание, 2 — расслабление, 3 — отскок; после жёсткого решения нормалей
// острова: 4 — кручение и трение, 5 — выталкивание глубоких точек; fixed — второе тело неподвижно.
// extra — холодная запись пары в памяти карты: её читают только расслабление пар с отскоком и отскок.
__device__ __attribute__((always_inline)) void solvePhase(PairBodies& s, SolverPair& p, PairExtra* extra, int phase, const SolverStep& step, bool fixed) {
    if (s.a.inverseMass == 0 && s.b.inverseMass == 0) return; // оба тела без массы (спят или неподвижны): решать нечего
    if (phase == 0) warmStart(s, p);
    else if (phase == 1) push(s, p, fixed ? step.fixed : step.contact, step.inverseH, step.contactSpeed);
    else if (phase == 2) relax(s, p, extra, step.inverseH);
    else if (phase == 4) rub(s, p, extra);
    else if (phase == 5) pushOut(s, p, fixed ? step.fixed : step.contact, step.contactSpeed);
    else restitute(s, p, *extra, step.inverseH, step.restitutionThreshold);
}

// Импульсы пары p — в её запись stored: больше решатель в паре ничего не меняет.
__device__ __attribute__((always_inline)) void keepImpulses(SolverPair& stored, const SolverPair& p) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < p.count) stored.points[q].normalImpulse = p.points[q].normalImpulse;
    stored.frictionImpulse[0] = p.frictionImpulse[0], stored.frictionImpulse[1] = p.frictionImpulse[1], stored.twistImpulse = p.twistImpulse;
}

// Фаза для одной пары (отскок — только у пар с отскоком): тела и пара читаются разом до счёта, скорости тел и импульсы пары
// пишутся обратно. Чтение поля за полем по ходу счёта ждало бы память на каждом поле.
template <class Bodies>
__device__ void solvePair(const Bodies& bodies, SolverPair& stored, PairExtra* extra, int phase, const SolverStep& step) {
    if (stored.count == 0 || (phase == 3 && stored.restitution == 0)) return;
    SolverPair p = stored;
    PairBodies s{bodies[p.a], bodies[p.b]};
    solvePhase(s, p, extra, phase, step, p.b >= bodies.dynamic);
    if (phase != 0) keepImpulses(stored, p);
    bodies[p.a].velocity = s.a.velocity, bodies[p.a].spin = s.a.spin;
    if (p.b < bodies.massive) bodies[p.b].velocity = s.b.velocity, bodies[p.b].spin = s.b.spin;
}

// Что пара группы сделала бы одна: приращения скоростей двух тел и её импульсов (нормальных по точкам, трения, кручения).
// Пишет cubeSolvePairs, принимает по очереди cubeSumGroups.
struct PairChange {
    kp::Vector3 velocityA, spinA, velocityB, spinB;
    kp::Real normal[kSolverPoints], friction[2], twist;
};

// Пара из группы в несколько пар одной пары тел (H139): каждая решается в полную силу от скоростей тел, общих для группы, — все
// разом, а не цепочкой по очереди. Импульсы пишутся сразу, приращения — в change: какую их долю принять, решит cubeSumGroups.
template <class Bodies>
__device__ void solveAlone(const Bodies& bodies, SolverPair& stored, PairExtra* extra, int phase, const SolverStep& step, PairChange& change) {
    SolverPair p = stored;
    const bool idle = p.count == 0 || (phase == 3 && p.restitution == 0);
    PairBodies s{bodies[p.a], bodies[p.b]};
    const kp::Vector3 velocityA = s.a.velocity, spinA = s.a.spin, velocityB = s.b.velocity, spinB = s.b.spin;
    if (!idle) solvePhase(s, p, extra, phase, step, p.b >= bodies.dynamic);
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) change.normal[q] = q < p.count ? p.points[q].normalImpulse - stored.points[q].normalImpulse : kp::Real(0);
    change.friction[0] = p.frictionImpulse[0] - stored.frictionImpulse[0], change.friction[1] = p.frictionImpulse[1] - stored.frictionImpulse[1];
    change.twist = p.twistImpulse - stored.twistImpulse;
    change.velocityA = s.a.velocity - velocityA, change.spinA = s.a.spin - spinA, change.velocityB = s.b.velocity - velocityB, change.spinB = s.b.spin - spinB;
    if (!idle && phase != 0) keepImpulses(stored, p);
}

// Скорость тела на подшаге: сила тяжести и вязкое затухание v ← (v + h g) / (1 + h c), скорость не больше maxSpeed — как в Box3D.
// Ведомое тело (без массы, среди подвижных) идёт со скоростью, заданной снаружи: его здесь не трогают.
__device__ void integrateVelocity(kp::gpu::SolverState& s, kp::Vector3 gravity, kp::Real h, kp::Real damping, kp::Real maxSpeed) {
    if (s.inverseMass == 0) return;
    const kp::Real keep = 1 / (1 + h * damping);
    s.velocity = keep * (s.velocity + h * gravity), s.spin = keep * s.spin;
    if (const kp::Real squared = s.velocity.lengthSquare(); squared > maxSpeed * maxSpeed) s.velocity = (maxSpeed / kp::sqrt(squared)) * s.velocity;
}

// Позиции подшага — сдвиг и поворот с начала кадра: Δx ← Δx + h v, Δq ← норм(Δq + h/2 (0, ω) Δq) (Box3D b3IntegrateRotation).
// pose — поза шара или капсулы (RigidArrays::rounded): поворот — в неё, а не в поворот кадра.
__device__ void integratePosition(kp::gpu::SolverState& s, kp::Real h, kp::Quaternion* pose = nullptr) {
    s.shift += h * s.velocity;
    kp::Quaternion& turned = pose ? *pose : s.turn;
    const kp::Quaternion q = turned, turn = kp::Quaternion{0, s.spin.x, s.spin.y, s.spin.z} * q;
    const kp::Real half = h / 2;
    turned = kp::Quaternion{q.w + half * turn.w, q.x + half * turn.x, q.y + half * turn.y, q.z + half * turn.z}.unit();
}

// Поза тела body, если оно шар или капсула (RigidArrays::rounded), иначе нуль.
__device__ kp::Quaternion* roundPose(const kp::gpu::RigidArrays& b, int body) { return b.rounded && b.rounded[body] ? b.orientation + body : nullptr; }

} // namespace
