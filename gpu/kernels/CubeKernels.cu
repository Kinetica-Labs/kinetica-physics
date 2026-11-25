// --- Массовый режим M2 (research/gpu.md): бруски во float, весь кадр на карте. Включается в конец Kernels.cu ---
// Кадр: тела по ячейкам сетки (ядра grid*, общие с шарами) → пары соседних ячеек и пары с неподвижными телами → точки
// контакта пары (hullContactOf — тот же код, что у CPU) и из них не больше четырёх → подшаги мягкого шага Box3D (Catto,
// «Solver2D», 2024; box3d/src/contact_solver.c): скорости, тёплый старт, решение со сдвигом, позиции, расслабление.
// Пары с точками раскрашиваются (Jones, Plassmann, 1993): у пар одного цвета нет общих подвижных тел, поэтому нить на
// пару решает их одновременно, а от порядка внутри цвета ответ не зависит; цвета идут друг за другом — Гаусс — Зейдель.

namespace {

constexpr int kSolverPoints = 4;

// Точка решателя (Box3D b3ContactConstraintPoint).
struct SolverPoint {
    kp::Vector3 anchorA, anchorB; // от центров тел к точке в начале кадра, мир
    kp::Real adjustedSeparation;  // зазор − n · (anchorB − anchorA): зазор на подшаге — n · d + это число
    kp::Real normalMass, tangentMass[2];
    kp::Real normalImpulse, tangentImpulse[2]; // импульсы подшага; переходят в следующий кадр по номеру точки (тёплый старт)
    std::uint32_t id;                          // номер точки (HullContact::id): тот же у того же касания на соседних кадрах
};

struct SolverPair {
    int a, b, count; // a — подвижное тело; b — подвижное с большим номером или неподвижное
    kp::Vector3 normal, tangent[2];
    kp::Real friction;
    SolverPoint points[kSolverPoints];
};

// Площадка пары: до четырёх точек в мире — ответ поиска или перенесённая постоянная площадка.
struct Patch {
    kp::Vector3 normal;
    int count = 0;
    kp::Vector3 onA[kSolverPoints], onB[kSolverPoints];
    kp::Real separation[kSolverPoints];
    std::uint32_t id[kSolverPoints];
};

// Площадка в осях тел пары — постоянная площадка (PhysX PCM; Bullet btPersistentManifold; на CPU — ManifoldMemory, H118):
// следующий кадр переносит её в новые позы без поиска, пока точки тела B сдвинулись в осях A меньше допуска.
struct LocalPatch {
    int b;                                              // второе тело пары
    kp::Vector3 normal;                                 // в осях тела A
    kp::Vector3 onA[kSolverPoints], onB[kSolverPoints]; // в осях своих тел
    std::uint32_t id[kSolverPoints];
    int count;
    kp::Vector3 shift;                                  // поза тела B в осях A, когда площадку нашёл поиск
    kp::Quaternion turn;
};


// Мягкость контакта (Box3D b3Softness): доля сдвига, масштаб массы и импульса.
struct Softness {
    kp::Real biasRate, massScale, impulseScale;
};

// Обратный тензор инерции в мировых осях при повороте q и диагонали d в осях тела (WorldInertia).
__device__ kp::gpu::WorldInertia worldInertiaOf(kp::Quaternion q, kp::Vector3 d) {
    const kp::Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const kp::Real weights[3] = {d.x, d.y, d.z};
    kp::gpu::WorldInertia m;
    for (int k = 0; k < 3; ++k) {
        const kp::Vector3 c = q.rotate(axes[k]);
        const kp::Real weight = weights[k];
        m.xx += weight * c.x * c.x, m.yy += weight * c.y * c.y, m.zz += weight * c.z * c.z;
        m.xy += weight * c.x * c.y, m.xz += weight * c.x * c.z, m.yz += weight * c.y * c.z;
    }
    return m;
}

// Близко ли точка p к неподвижному бруску s: расстояние до него меньше reach.
__device__ bool nearBox(const kp::gpu::RigidArrays& b, int s, kp::Vector3 p, kp::Real reach) {
    const kp::Vector3 local = b.orientation[s].rotateInverse(p - b.position[s]), half = b.halfExtent[s];
    const auto outside = [](kp::Real x, kp::Real h) { const kp::Real d = (x < 0 ? -x : x) - h; return d > 0 ? d : kp::Real(0); };
    const kp::Vector3 d{outside(local.x, half.x), outside(local.y, half.y), outside(local.z, half.z)};
    return d.lengthSquare() < reach * reach;
}

// Пары тела i: тела соседних ячеек с номером больше i, чьи мировые бруски (extent) перекрылись, затем неподвижные тела
// ближе охватывающего радиуса и запаса; visit(j). Бруски вместо охватывающих шаров — как у Box3D: у кубов в куче шары
// давали 13 пар на куб при 3–6 касающихся соседях.
template <class Visit>
__device__ void neighboursOf(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const int* start, const int* count, const int* order, int i,
                             Visit&& visit) {
    const kp::Vector3 p = b.position[i], e = b.extent[i];
    const GridCell g = cellAt(p, k.lower, k.cell, k.nx, k.ny, k.nz);
    const auto overlaps = [&](int j) {
        const kp::Vector3 d = p - b.position[j], f = b.extent[j];
        return (d.x < 0 ? -d.x : d.x) < e.x + f.x && (d.y < 0 ? -d.y : d.y) < e.y + f.y && (d.z < 0 ? -d.z : d.z) < e.z + f.z;
    };
    for (int z = g.z - 1; z <= g.z + 1; ++z)
        for (int y = g.y - 1; y <= g.y + 1; ++y)
            for (int x = g.x - 1; x <= g.x + 1; ++x) {
                if (x < 0 || y < 0 || z < 0 || x >= k.nx || y >= k.ny || z >= k.nz) continue;
                const int c = (z * k.ny + y) * k.nx + x;
                for (int m = start[c]; m < start[c] + count[c]; ++m)
                    if (const int j = order[m]; j > i && overlaps(j)) visit(j);
            }
    for (int s = b.dynamic; s < b.count; ++s)
        if (nearBox(b, s, p, k.radius + k.maxMargin)) visit(s);
}

// Четыре точки площадки из многих: самая глубокая, самая далёкая от неё, самые далёкие от их прямой по обе стороны —
// наибольшая площадь, как у манифольда Bullet (btPersistentManifold) и PhysX (contactReduction.cuh).
__device__ Patch patchOf(const kp::gpu::HullContact& c) {
    Patch patch;
    const int n = c.count < kp::gpu::HullContact::kPoints ? c.count : kp::gpu::HullContact::kPoints;
    int chosen[kSolverPoints];
    if (n <= kSolverPoints)
        for (int k = 0; k < n; ++k) chosen[patch.count++] = k;
    else {
        int deepest = 0, far = 0, left = -1, right = -1;
        for (int k = 1; k < n; ++k) deepest = c.separation[k] < c.separation[deepest] ? k : deepest;
        const kp::Vector3 origin = c.onA[deepest];
        for (int k = 1; k < n; ++k) far = (c.onA[k] - origin).lengthSquare() > (c.onA[far] - origin).lengthSquare() ? k : far;
        kp::Real most = 0, least = 0;
        for (int k = 0; k < n; ++k) {
            const kp::Real area = (c.onA[k] - origin).cross(c.onA[far] - origin).dot(c.normal);
            if (area > most) most = area, left = k;
            if (area < least) least = area, right = k;
        }
        for (int k : {deepest, far, left, right})
            if (k >= 0 && (patch.count == 0 || chosen[patch.count - 1] != k)) chosen[patch.count++] = k;
    }
    patch.normal = c.normal;
    for (int q = 0; q < patch.count; ++q)
        patch.onA[q] = c.onA[chosen[q]], patch.onB[q] = c.onB[chosen[q]], patch.separation[q] = c.separation[chosen[q]], patch.id[q] = c.id[chosen[q]];
    return patch;
}

// Площадка в осях тел пары при позах A и B; поза B в осях A — опора проверки stillValid.
__device__ LocalPatch localOf(const Patch& p, const kp::Transform& A, const kp::Transform& B) {
    LocalPatch l;
    l.normal = A.orientation.rotateInverse(p.normal), l.count = p.count;
    for (int q = 0; q < p.count; ++q)
        l.onA[q] = A.orientation.rotateInverse(p.onA[q] - A.position), l.onB[q] = B.orientation.rotateInverse(p.onB[q] - B.position), l.id[q] = p.id[q];
    l.shift = A.orientation.rotateInverse(B.position - A.position), l.turn = A.orientation.conjugate() * B.orientation;
    return l;
}

// Постоянная площадка в нынешних позах: точки — вместе со своими телами, нормаль — с телом A, зазор — вдоль неё.
__device__ Patch worldOf(const LocalPatch& l, const kp::Transform& A, const kp::Transform& B) {
    Patch p;
    p.normal = A.orientation.rotate(l.normal), p.count = l.count;
    for (int q = 0; q < l.count; ++q) {
        p.onA[q] = A.position + A.orientation.rotate(l.onA[q]), p.onB[q] = B.position + B.orientation.rotate(l.onB[q]);
        p.separation[q] = p.normal.dot(p.onB[q] - p.onA[q]), p.id[q] = l.id[q];
    }
    return p;
}

// Годится ли площадка: каждая её точка тела B сдвинулась в осях A меньше tolerance с тех пор, как площадку нашёл поиск.
__device__ bool stillValid(const LocalPatch& l, const kp::Transform& A, const kp::Transform& B, kp::Real tolerance) {
    const kp::Vector3 shift = A.orientation.rotateInverse(B.position - A.position);
    const kp::Quaternion turn = A.orientation.conjugate() * B.orientation;
    for (int q = 0; q < l.count; ++q)
        if (((shift + turn.rotate(l.onB[q])) - (l.shift + l.turn.rotate(l.onB[q]))).lengthSquare() >= tolerance * tolerance) return false;
    return true;
}

// Масса пары вдоль направления d в точке с плечами rA, rB: 1 / (mA + mB + (rA × d) · IA (rA × d) + (rB × d) · IB (rB × d)).
__device__ kp::Real massAlong(const kp::gpu::RigidArrays& b, int i, int j, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 d) {
    const kp::Vector3 ra = rA.cross(d), rb = rB.cross(d);
    const kp::gpu::SolverState &a = b.state[i], &c = b.state[j];
    const kp::Real k = a.inverseMass + c.inverseMass + ra.dot(a.inverseInertia.times(ra)) + rb.dot(c.inverseInertia.times(rb));
    return k > 0 ? 1 / k : 0;
}

// Пара решателя из площадки c: плечи, массы, нулевые импульсы; наибольшее перекрытие кадра — в deepest.
__device__ void preparePair(const kp::gpu::RigidArrays& b, int i, int j, const Patch& c, kp::Real friction, SolverPair& p, unsigned* deepest) {
    p.a = i, p.b = j, p.count = 0, p.friction = friction;
    if (c.count <= 0) return;
    const kp::Vector3 n = c.normal;
    const kp::Vector3 t = (n.x > kp::Real(0.57) || n.x < kp::Real(-0.57)) ? kp::Vector3{n.y, -n.x, 0} : kp::Vector3{0, n.z, -n.y};
    p.normal = n, p.tangent[0] = (1 / t.length()) * t, p.tangent[1] = n.cross(p.tangent[0]);
    p.count = c.count;
    for (int q = 0; q < p.count; ++q) {
        const int k = q;
        SolverPoint& s = p.points[q];
        s.anchorA = c.onA[k] - b.position[i], s.anchorB = c.onB[k] - b.position[j];
        s.adjustedSeparation = c.separation[k] - n.dot(s.anchorB - s.anchorA);
        s.normalMass = massAlong(b, i, j, s.anchorA, s.anchorB, n);
        s.tangentMass[0] = massAlong(b, i, j, s.anchorA, s.anchorB, p.tangent[0]);
        s.tangentMass[1] = massAlong(b, i, j, s.anchorA, s.anchorB, p.tangent[1]);
        s.normalImpulse = s.tangentImpulse[0] = s.tangentImpulse[1] = 0, s.id = c.id[k];
        if (const kp::Real depth = -c.separation[k]; depth > 0) {
            unsigned bits;
            __builtin_memcpy(&bits, &depth, sizeof(bits));
            __atomic_fetch_max(deepest, bits, __ATOMIC_RELAXED);
        }
    }
}

// Пара (i, j) прошлого кадра: пары тела i в нём — номера first … first + count (пара принадлежит телу с меньшим номером в
// обоих кадрах); у пары с точками есть место среди решённых пар (slotOf ≥ 0). Ответ — её номер, −1 — такой не было.
__device__ int previousOf(const LocalPatch* patches, const int* slotOf, int first, int count, int j) {
    for (int m = first; m < first + count; ++m)
        if (slotOf[m] >= 0 && patches[m].b == j) return m;
    return -1;
}

// Тёплый старт между кадрами (Box3D b3PrepareContactsTask): точке достаются импульсы точки прошлого кадра с тем же номером.
__device__ void carryImpulses(SolverPair& p, const SolverPair& old) {
    for (int q = 0; q < p.count; ++q)
        for (int r = 0; r < old.count; ++r)
            if (old.points[r].id == p.points[q].id) {
                SolverPoint& point = p.points[q];
                point.normalImpulse = old.points[r].normalImpulse;
                point.tangentImpulse[0] = old.points[r].tangentImpulse[0], point.tangentImpulse[1] = old.points[r].tangentImpulse[1];
            }
}

// Два тела пары на время её решения — их записи решателя, прочитанные из памяти карты один раз. У неподвижного тела нули:
// бесконечная масса.
struct PairBodies {
    kp::gpu::SolverState a, b;
};

// Импульс impulse в точке с плечами anchorA, anchorB: телу B — он, телу A — противоположный.
__device__ void push(PairBodies& s, const SolverPoint& point, kp::Vector3 impulse) {
    s.a.velocity -= s.a.inverseMass * impulse, s.a.spin -= s.a.inverseInertia.times(point.anchorA.cross(impulse));
    s.b.velocity += s.b.inverseMass * impulse, s.b.spin += s.b.inverseInertia.times(point.anchorB.cross(impulse));
}

__device__ kp::Vector3 relativeVelocity(const PairBodies& s, const SolverPoint& point) {
    return s.b.velocity + s.b.spin.cross(point.anchorB) - s.a.velocity - s.a.spin.cross(point.anchorA);
}

// Нормальные импульсы точек пары (Box3D b3SolveContact): зазор подшага — по сдвигам тел с начала кадра; у зазора больше
// нуля сдвиг s / h разрешает сближение ровно до касания; у перекрытия — мягкий сдвиг не быстрее maxPush; при
// расслаблении (useBias = false) сдвига у перекрытия нет.
__device__ void solveNormal(const kp::gpu::RigidArrays& b, SolverPair& p, PairBodies& s, bool useBias, kp::Real inverseH, Softness soft, kp::Real maxPush) {
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        const kp::Vector3 d = (s.b.shift - s.a.shift) + (s.b.turn.rotate(point.anchorB) - s.a.turn.rotate(point.anchorA));
        const kp::Real separation = p.normal.dot(d) + point.adjustedSeparation;
        kp::Real bias = 0, massScale = 1, impulseScale = 0;
        if (separation > 0) bias = separation * inverseH;
        else if (useBias) {
            const kp::Real softBias = soft.biasRate * separation;
            bias = softBias > -maxPush ? softBias : -maxPush, massScale = soft.massScale, impulseScale = soft.impulseScale;
        }
        const kp::Real vn = relativeVelocity(s, point).dot(p.normal);
        const kp::Real impulse = -point.normalMass * massScale * (vn + bias) - impulseScale * point.normalImpulse;
        const kp::Real total = point.normalImpulse + impulse > 0 ? point.normalImpulse + impulse : kp::Real(0);
        push(s, point, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Трение Кулона в точках пары: импульс вдоль каждой касательной не больше friction · нормальный.
__device__ void solveFriction(const kp::gpu::RigidArrays& b, SolverPair& p, PairBodies& s) {
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        const kp::Real limit = p.friction * point.normalImpulse;
        for (int t = 0; t < 2; ++t) {
            const kp::Real vt = relativeVelocity(s, point).dot(p.tangent[t]);
            kp::Real total = point.tangentImpulse[t] - point.tangentMass[t] * vt;
            total = total > limit ? limit : total < -limit ? -limit : total;
            push(s, point, (total - point.tangentImpulse[t]) * p.tangent[t]);
            point.tangentImpulse[t] = total;
        }
    }
}

// Фаза подшага для одной пары: 0 — тёплый старт (накопленные импульсы ещё раз), 1 — решение со сдвигом, 2 — расслабление.
__device__ void solvePair(const kp::gpu::RigidArrays& b, SolverPair& p, int phase, kp::Real inverseH, Softness soft, kp::Real maxPush) {
    if (p.count == 0) return;
    PairBodies s{b.state[p.a], b.state[p.b]};
    if (phase == 0) {
        for (int q = 0; q < p.count; ++q) {
            const SolverPoint& point = p.points[q];
            push(s, point, point.normalImpulse * p.normal + point.tangentImpulse[0] * p.tangent[0] + point.tangentImpulse[1] * p.tangent[1]);
        }
    } else {
        solveNormal(b, p, s, phase == 1, inverseH, soft, maxPush);
        solveFriction(b, p, s);
    }
    b.state[p.a].velocity = s.a.velocity, b.state[p.a].spin = s.a.spin;
    if (p.b < b.dynamic) b.state[p.b].velocity = s.b.velocity, b.state[p.b].spin = s.b.spin;
}

} // namespace

// Начало кадра: сдвиг и поворот тела с начала кадра — нули, инерция — в мировых осях; мировой брусок тела: полуразмер
// вдоль оси мира — сумма |R_ak| h_k, и половина запаса тела — speculative и путь его точек за кадр dt (не больше
// maxMargin): у пары запас — сумма половин, как в searchPatch.
extern "C" __global__ void cubeFrameStart(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, kp::Real dt) {
    const int i = threadNumber();
    if (i >= b.count) return;
    const kp::Quaternion q = b.orientation[i];
    kp::gpu::SolverState& s = b.state[i];
    s.shift = {}, s.turn = {}, s.inverseMass = b.inverseMass[i], s.inverseInertia = worldInertiaOf(q, b.inverseInertia[i]);
    const kp::Vector3 h = b.halfExtent[i], x = q.rotate({h.x, 0, 0}), y = q.rotate({0, h.y, 0}), z = q.rotate({0, 0, h.z});
    const kp::Real path = k.speculative + dt * (s.velocity.length() + s.spin.length() * h.length());
    const kp::Real margin = path < k.maxMargin ? path : k.maxMargin;
    const auto along = [&](kp::Real a, kp::Real c, kp::Real d) { return (a < 0 ? -a : a) + (c < 0 ? -c : c) + (d < 0 ? -d : d) + margin / 2; };
    b.extent[i] = {along(x.x, y.x, z.x), along(x.y, y.y, z.y), along(x.z, y.z, z.z)};
}

// Число пар каждого тела — по слотам порядка по ячейкам: префиксная сумма даёт место его пар.
extern "C" __global__ void cubePairCount(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, const int* start, const int* count, const int* order, int* pairsOf) {
    const int slot = threadNumber();
    if (slot >= b.dynamic) return;
    int n = 0;
    neighboursOf(b, k, start, count, order, order[slot], [&](int) { ++n; });
    pairsOf[slot] = n;
}

// Пары тела i — с firstPair[i], pairCount[i] штук: по ним следующий кадр находит прежние импульсы.
extern "C" __global__ void cubePairWrite(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, const int* start, const int* count, const int* order, const int* pairStart,
                                         int capacity, int* pairs, int* firstPair, int* pairCount) {
    const int slot = threadNumber();
    if (slot >= b.dynamic) return;
    const int i = order[slot];
    int at = pairStart[slot];
    firstPair[i] = at;
    neighboursOf(b, k, start, count, order, i, [&](int j) {
        if (at < capacity) pairs[2 * at] = i, pairs[2 * at + 1] = j;
        ++at;
    });
    pairCount[i] = (at < capacity ? at : capacity) - firstPair[i];
}

// Точки контакта пары k и её подготовка. Запас — путь сближения тел за кадр dt поверх speculative, не больше maxMargin.
// Прошлый кадр, нужный этому: площадки пар по номерам (patches), решённые пары по цветам (solved — их перезапишет только
// раскраска этого кадра, после точек), места пар среди них (slotOf), номера пар каждого тела (first, count).
struct PreviousFrame {
    const LocalPatch* patches;
    const SolverPair* solved;
    const int *slotOf, *first, *count;
};

// Пара этого кадра: где лежит она сама, её площадка в осях тел и признаки (found, patches, active, slotOf — по номеру пары).
struct PairOutput {
    SolverPair* found;
    LocalPatch* patches;
    int *active, *slotOf;
    unsigned* deepest;
};

// Пара решателя из площадки и импульсы прошлого кадра пары m (−1 — её не было).
__device__ void finishPair(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const PreviousFrame& previous, const PairOutput& out, int at,
                           int i, int j, int m, const Patch& patch) {
    SolverPair& pair = out.found[at];
    preparePair(b, i, j, patch, k.friction, pair, out.deepest);
    if (m >= 0 && k.carry) carryImpulses(pair, previous.solved[previous.slotOf[m]]);
    out.active[at] = pair.count > 0;
}

// Поиск площадки (hullContactOf, тот же код, что у CPU) и четыре точки из найденных; площадка в осях тел — в local. Запас
// поиска — путь сближения тел за кадр dt поверх speculative, не больше maxMargin.
__device__ Patch searchPatch(const kp::gpu::RigidArrays& b, const kp::gpu::HullArrays& hulls, const kp::gpu::CubeConstants& k, int i, int j, kp::Real dt,
                             const kp::Transform& A, const kp::Transform& B, LocalPatch& local) {
    const kp::gpu::SolverState &a = b.state[i], &c = b.state[j];
    const kp::Real closing = (c.velocity - a.velocity).length() + (a.spin.length() + c.spin.length()) * k.radius;
    const kp::Real margin = k.speculative + dt * closing < k.maxMargin ? k.speculative + dt * closing : k.maxMargin;
    kp::gpu::HullContact contact;
    hullContactOf(hullOf(hulls, b.shapeOf[i]), A, hullOf(hulls, b.shapeOf[j]), B, margin, k.touching, k.boundary, contact);
    const Patch patch = patchOf(contact);
    local = localOf(patch, A, B), local.b = j;
    return patch;
}

// Площадка пары и пара решателя: площадка прошлого кадра, пока годится (stillValid), переносится в новые позы без поиска,
// иначе — поиск. Перенос и поиск — в одном ядре: отдельные проходы (перенос по всем парам, поиск по собранным подряд)
// вышли в 1,5–3 раза дольше — каждый заново читает разбросанные данные прошлого кадра (замер шага 2 M2).
extern "C" __global__ void cubeManifolds(kp::gpu::RigidArrays b, kp::gpu::HullArrays hulls, kp::gpu::CubeConstants k, const int* pairs, const int* pairStart,
                                         const int* pairsOf, int capacity, kp::Real dt, PreviousFrame previous, PairOutput out, int* reused) {
    const int at = threadNumber();
    if (at >= capacity) return;
    out.active[at] = 0, out.slotOf[at] = -1;
    if (at >= pairStart[b.dynamic - 1] + pairsOf[b.dynamic - 1]) return;
    const int i = pairs[2 * at], j = pairs[2 * at + 1];
    const int m = previousOf(previous.patches, previous.slotOf, previous.first[i], previous.count[i], j);
    const kp::Transform A{b.position[i], b.orientation[i]}, B{b.position[j], b.orientation[j]};
    LocalPatch& local = out.patches[at];
    Patch patch;
    if (m >= 0 && stillValid(previous.patches[m], A, B, k.recycle)) {
        __atomic_fetch_add(reused, 1, __ATOMIC_RELAXED);
        local = previous.patches[m], patch = worldOf(local, A, B);
    } else
        patch = searchPatch(b, hulls, k, i, j, dt, A, B, local);
    finishPair(b, k, previous, out, at, i, j, m, patch);
}

// Скорости подшага: сила тяжести и вязкое затухание v ← (v + h g) / (1 + h c), как в Box3D.
extern "C" __global__ void cubeIntegrateVelocities(kp::gpu::RigidArrays b, kp::Vector3 gravity, kp::Real h, kp::Real damping) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::Real keep = 1 / (1 + h * damping);
    kp::gpu::SolverState& s = b.state[i];
    s.velocity = keep * (s.velocity + h * gravity), s.spin = keep * s.spin;
}

// Позиции подшага — сдвиг и поворот с начала кадра: Δx ← Δx + h v, Δq ← норм(Δq + h/2 (0, ω) Δq) (Box3D b3IntegrateRotation).
extern "C" __global__ void cubeIntegratePositions(kp::gpu::RigidArrays b, kp::Real h) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    kp::gpu::SolverState& s = b.state[i];
    s.shift += h * s.velocity;
    const kp::Quaternion q = s.turn, turn = kp::Quaternion{0, s.spin.x, s.spin.y, s.spin.z} * q;
    const kp::Real half = h / 2;
    s.turn = kp::Quaternion{q.w + half * turn.w, q.x + half * turn.x, q.y + half * turn.y, q.z + half * turn.z}.unit();
}

// Конец кадра: поза тела — поза начала кадра со сдвигом и поворотом за кадр.
extern "C" __global__ void cubeFrameEnd(kp::gpu::RigidArrays b) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::gpu::SolverState& s = b.state[i];
    b.position[i] += s.shift, b.orientation[i] = (s.turn * b.orientation[i]).unit();
}

// Отмеченные номера — подряд в list (по префиксной сумме признаков flag), их число — в total.
extern "C" __global__ void cubeCompact(const int* flag, const int* start, int capacity, int* list, int* total) {
    const int k = threadNumber();
    if (k >= capacity) return;
    if (flag[k]) list[start[k]] = k;
    if (k == capacity - 1) *total = start[k] + flag[k];
}

// Цвета пар — ещё не назначены (−1).
extern "C" __global__ void cubeUncolor(int* color, int count) {
    const int p = threadNumber();
    if (p < count) color[p] = -1;
}

// Заявки и занятые цвета тел — с начала кадра: ключи прошлого кадра с большими раундами иначе перебивали бы новые.
extern "C" __global__ void cubeClearClaims(unsigned long long* claim, unsigned long long* used, int dynamic) {
    const int i = threadNumber();
    if (i < dynamic) claim[i] = 0, used[i] = 0;
}

// Ключ заявки пары p в раунде round: раунд, приоритет — хэш тел пары (Luby, 1986: случайный порядок даёт мало раундов),
// номер. Ключ сравнивается наибольшим: заявки прошлых раундов меньше и затираются без сброса.
__device__ unsigned long long claimKey(int round, int a, int b, int p) {
    unsigned h = unsigned(a) * 0x9E3779B1u ^ unsigned(b) * 0x85EBCA77u;
    h ^= h >> 15, h *= 0x2C1B3C6Du, h ^= h >> 12;
    return static_cast<unsigned long long>(round + 1) << 56 | static_cast<unsigned long long>(h) << 24 | static_cast<unsigned long long>(p);
}

// Раунд раскраски, ход 1: неокрашенная пара выбирает наименьший цвет, свободный у обоих её подвижных тел (used — маски
// занятых цветов), и заявляет тела. Раунды решают только, кто из соседей ходит; цвет — жадный, поэтому цветов не больше
// наибольшего числа пар у тела плюс один, а не столько, сколько раундов (Gebremedhin, Manne, 2000).
extern "C" __global__ void cubeClaim(const int* list, int count, const int* color, const void* solverPairs, int dynamic, int round, unsigned long long* claim,
                                     const unsigned long long* used, int* chosen) {
    const int p = threadNumber();
    if (p >= count || color[p] >= 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    const unsigned long long taken = used[pair.a] | (pair.b < dynamic ? used[pair.b] : 0ull);
    chosen[p] = ~taken == 0 ? 64 : __builtin_ctzll(~taken);
    const unsigned long long key = claimKey(round, pair.a, pair.b, p);
    __atomic_fetch_max(&claim[pair.a], key, __ATOMIC_RELAXED);
    if (pair.b < dynamic) __atomic_fetch_max(&claim[pair.b], key, __ATOMIC_RELAXED);
}

// Ход 2: пара, чей ключ остался у обоих тел, получает выбранный цвет и занимает его у тел; остальные — в uncolored. Два
// победителя раунда общих тел не имеют, поэтому их цвета не спорят. Шестьдесят четыре занятых цвета — пара не окрашивается.
extern "C" __global__ void cubeTakeColor(const int* list, int count, int* color, const void* solverPairs, int dynamic, int round, const unsigned long long* claim,
                                         unsigned long long* used, const int* chosen, int* uncolored) {
    const int p = threadNumber();
    if (p >= count || color[p] >= 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    const unsigned long long key = claimKey(round, pair.a, pair.b, p);
    if (chosen[p] < 64 && claim[pair.a] == key && (pair.b >= dynamic || claim[pair.b] == key)) {
        color[p] = chosen[p];
        __atomic_fetch_or(&used[pair.a], 1ull << chosen[p], __ATOMIC_RELAXED);
        if (pair.b < dynamic) __atomic_fetch_or(&used[pair.b], 1ull << chosen[p], __ATOMIC_RELAXED);
    } else __atomic_fetch_add(uncolored, 1, __ATOMIC_RELAXED);
}

extern "C" __global__ void cubeColorCount(int count, const int* color, int* colorCount) {
    const int p = threadNumber();
    if (p < count) __atomic_fetch_add(&colorCount[color[p]], 1, __ATOMIC_RELAXED);
}

// Места пар подряд по цветам: соседние нити решателя прочтут соседние пары одним куском памяти, а не разбросанные по всему
// списку. Место внутри цвета раздаётся атомарно: у пар одного цвета нет общих подвижных тел, и от порядка их решения ответ
// не зависит. slotOf[номер] — место пары, по нему её найдёт и тёплый старт следующего кадра.
extern "C" __global__ void cubeColorScatter(const int* list, int count, const int* color, const int* colorStart, int* colorFill, int* slotOf) {
    const int p = threadNumber();
    if (p < count) slotOf[list[p]] = colorStart[color[p]] + __atomic_fetch_add(&colorFill[color[p]], 1, __ATOMIC_RELAXED);
}

// Пары — на свои места, нить на четырёхбайтовое слово: соседние нити пишут соседние слова одной пары. Нить на пару писала
// бы 32 разбросанных куска на варп мелкими порциями — так копирование стоило 27 мс на 100 000 пар.
extern "C" __global__ void cubeCopyPairs(const int* list, int count, const int* slotOf, const unsigned* found, unsigned* colored, int words) {
    const long long t = static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (t >= static_cast<long long>(count) * words) return;
    const int p = int(t / words), word = int(t % words), k = list[p];
    colored[static_cast<long long>(slotOf[k]) * words + word] = found[static_cast<long long>(k) * words + word];
}

// Одна фаза подшага (solvePair) для пар одного цвета — с first, count штук: нить на пару.
extern "C" __global__ void cubeSolvePairs(kp::gpu::RigidArrays b, void* colored, int first, int count, int phase, kp::Real inverseH, Softness soft,
                                          kp::Real maxPush) {
    const int t = threadNumber();
    if (t < count) solvePair(b, static_cast<SolverPair*>(colored)[first + t], phase, inverseH, soft, maxPush);
}

// Нечисла в позициях подвижных тел.
extern "C" __global__ void cubeBroken(kp::gpu::RigidArrays b, int* broken) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::Vector3 p = b.position[i];
    if (!kp::isFinite(p.x) || !kp::isFinite(p.y) || !kp::isFinite(p.z)) __atomic_fetch_add(broken, 1, __ATOMIC_RELAXED);
}

// Раскладка M2: размеры пары решателя, постоянных кадра, записи тела и площадки в осях тел в этом модуле.
extern "C" __global__ void cubeLayout(int* sizes) {
    sizes[0] = int(sizeof(SolverPair)), sizes[1] = int(sizeof(kp::gpu::CubeConstants)), sizes[2] = int(sizeof(kp::gpu::SolverState));
    sizes[3] = int(sizeof(LocalPatch));
}
