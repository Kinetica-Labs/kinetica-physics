// --- Массовый режим M2 (research/gpu.md): бруски во float, весь кадр на карте. Включается в конец Kernels.cu ---
// Кадр: тела по ячейкам сетки (ядра grid*, общие с шарами) → пары соседних ячеек и пары с неподвижными телами → площадка
// пары (постоянная из прошлого кадра или поиск hullContactOf — тот же код, что у CPU) → раскраска пар → подшаги мягкого
// шага Box3D (Catto, «Solver2D», 2024; box3d/src/contact_solver.c, solver.c): скорости, тёплый старт, толкание, позиции,
// расслабление; после подшагов — отскок. Пары одного цвета общих подвижных тел не имеют: нить на пару решает их
// одновременно, а от порядка внутри цвета ответ не зависит; цвета идут друг за другом — Гаусс — Зейдель.

namespace {

constexpr int kSolverPoints = 4;

// Точка решателя (Box3D b3ManifoldConstraintPoint).
struct SolverPoint {
    kp::Vector3 anchorA, anchorB;  // от центров тел к точке в начале кадра, мир
    kp::Real baseSeparation;       // зазор − n · (anchorB − anchorA): зазор на подшаге — n · d + это число
    kp::Real normalMass;
    kp::Real normalImpulse;        // импульс подшага; переходит в следующий кадр по номеру точки (тёплый старт)
    kp::Real totalNormalImpulse;   // сумма импульсов расслабления за кадр — сжатие, по нему меряется отскок
    kp::Real restitutionImpulse;   // импульс отскока за кадр
    kp::Real relativeVelocity;     // скорость сближения в начале кадра — от неё отскок
    kp::Real leverArm;             // плечо до центра трения — предел трения кручения
    std::uint32_t id;              // номер точки (HullContact::id): тот же у того же касания на соседних кадрах
};

// Пара решателя (Box3D b3ManifoldConstraint): нормальные импульсы — по точкам, трение — в центре площадки (две касательные
// блоком 2×2) и кручением вокруг нормали.
struct SolverPair {
    int a, b, count;               // a — подвижное тело; b — подвижное с большим номером или неподвижное
    kp::Vector3 normal, tangent;   // вторая касательная — tangent × normal
    kp::Vector3 centerA, centerB;  // центр трения: плечи точек, взвешенные по зазору
    kp::Real tangentMass[3];       // обратная матрица касательных 2×2: xx, xy, yy
    kp::Real frictionImpulse[2], twistMass, twistImpulse;
    kp::Real friction, restitution;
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
    AxisCache axis;                                     // ось, по которой площадку нашёл поиск (Box3D b3SATCache)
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
        if (nearBox(b, s, p, b.halfExtent[i].length() + k.maxMargin)) visit(s);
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

// Два тела пары на время её решения — их записи решателя, прочитанные из памяти карты один раз. У неподвижного тела нули:
// бесконечная масса.
struct PairBodies {
    kp::gpu::SolverState a, b;
};

// Импульс P в точках с плечами rA, rB: телу B — он, телу A — противоположный.
__device__ void apply(PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 P) {
    s.a.velocity -= s.a.inverseMass * P, s.a.spin -= s.a.inverseInertia.times(rA.cross(P));
    s.b.velocity += s.b.inverseMass * P, s.b.spin += s.b.inverseInertia.times(rB.cross(P));
}

// Скорость точки B относительно точки A.
__device__ kp::Vector3 velocityAt(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB) {
    return s.b.velocity + s.b.spin.cross(rB) - s.a.velocity - s.a.spin.cross(rA);
}

// Масса вдоль d при плечах rA, rB: 1 / (mA + mB + (rA × d) · IA (rA × d) + (rB × d) · IB (rB × d)).
__device__ kp::Real massAlong(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 d) {
    const kp::Vector3 ra = rA.cross(d), rb = rB.cross(d);
    const kp::Real k = s.a.inverseMass + s.b.inverseMass + ra.dot(s.a.inverseInertia.times(ra)) + rb.dot(s.b.inverseInertia.times(rb));
    return k > 0 ? 1 / k : 0;
}

// Точки пары из площадки c: плечи, масса вдоль нормали, скорость сближения в начале кадра; deepest[0] — наибольшее
// перекрытие (биты float), deepest[1] — число точек глубже 5 мм. Центр трения — среднее плеч с
// весом clamp(2 − s / τ, 1e-10, 1): точки дальше двух запасов почти не сдвигают его (Box3D, «C0 friction center decay»).
__device__ void preparePoints(const PairBodies& s, const Patch& c, kp::Vector3 xA, kp::Vector3 xB, kp::Real tau, SolverPair& p, unsigned* deepest) {
    kp::Real total = 0;
    p.centerA = p.centerB = {};
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        point.anchorA = c.onA[q] - xA, point.anchorB = c.onB[q] - xB;
        point.baseSeparation = c.separation[q] - p.normal.dot(point.anchorB - point.anchorA);
        point.normalMass = massAlong(s, point.anchorA, point.anchorB, p.normal);
        point.relativeVelocity = velocityAt(s, point.anchorA, point.anchorB).dot(p.normal);
        point.normalImpulse = point.totalNormalImpulse = point.restitutionImpulse = 0, point.id = c.id[q];
        const kp::Real raw = 2 - c.separation[q] / tau, weight = raw > 1 ? kp::Real(1) : raw < kp::Real(1e-10) ? kp::Real(1e-10) : raw;
        p.centerA += weight * point.anchorA, p.centerB += weight * point.anchorB, total += weight;
        if (const kp::Real depth = -c.separation[q]; depth > 0) {
            unsigned bits;
            __builtin_memcpy(&bits, &depth, sizeof(bits));
            __atomic_fetch_max(deepest, bits, __ATOMIC_RELAXED);
            if (depth > kp::Real(0.005)) __atomic_fetch_add(deepest + 1, 1u, __ATOMIC_RELAXED); // точек глубже 5 мм
        }
    }
    p.centerA = (1 / total) * p.centerA, p.centerB = (1 / total) * p.centerB;
    for (int q = 0; q < p.count; ++q) p.points[q].leverArm = (p.points[q].anchorA - p.centerA).length();
}

// Трение площадки: обратная матрица 2×2 касательных в центре трения и масса кручения 1 / (n · (IA + IB) n).
__device__ void prepareFriction(const PairBodies& s, SolverPair& p) {
    const kp::Vector3 t2 = p.tangent.cross(p.normal);
    const kp::Vector3 a1 = p.centerA.cross(p.tangent), a2 = p.centerA.cross(t2), b1 = p.centerB.cross(p.tangent), b2 = p.centerB.cross(t2);
    const kp::Real m = s.a.inverseMass + s.b.inverseMass;
    const kp::Real k11 = m + a1.dot(s.a.inverseInertia.times(a1)) + b1.dot(s.b.inverseInertia.times(b1));
    const kp::Real k22 = m + a2.dot(s.a.inverseInertia.times(a2)) + b2.dot(s.b.inverseInertia.times(b2));
    const kp::Real k12 = a1.dot(s.a.inverseInertia.times(a2)) + b1.dot(s.b.inverseInertia.times(b2));
    const kp::Real det = k11 * k22 - k12 * k12, inverse = det != 0 ? 1 / det : kp::Real(0);
    p.tangentMass[0] = inverse * k22, p.tangentMass[1] = -inverse * k12, p.tangentMass[2] = inverse * k11;
    const kp::Real twist = p.normal.dot(s.a.inverseInertia.times(p.normal)) + p.normal.dot(s.b.inverseInertia.times(p.normal));
    p.twistMass = twist > 0 ? 1 / twist : 0;
}

// Пара решателя из площадки c; материал пары — как у Box3D: трение — среднее геометрическое, отскок — наибольший.
__device__ void preparePair(const kp::gpu::RigidArrays& b, int i, int j, const Patch& c, const kp::gpu::CubeConstants& k, SolverPair& p, unsigned* deepest) {
    p.a = i, p.b = j, p.count = c.count > 0 ? c.count : 0;
    p.friction = kp::sqrt(b.friction[i] * b.friction[j]), p.restitution = b.restitution[i] > b.restitution[j] ? b.restitution[i] : b.restitution[j];
    p.frictionImpulse[0] = p.frictionImpulse[1] = p.twistImpulse = 0;
    if (p.count == 0) return;
    const kp::Vector3 n = c.normal;
    const kp::Vector3 t = (n.x > kp::Real(0.5) || n.x < kp::Real(-0.5)) ? kp::Vector3{n.y, -n.x, 0} : kp::Vector3{0, n.z, -n.y}; // Box3D b3Perp
    p.normal = n, p.tangent = (1 / t.length()) * t;
    const PairBodies s{b.state[i], b.state[j]};
    preparePoints(s, c, b.position[i], b.position[j], k.speculative, p, deepest);
    prepareFriction(s, p);
}

// Пара (i, j) прошлого кадра: пары тела i в нём — номера first … first + count (пара принадлежит телу с меньшим номером в
// обоих кадрах). Ответ — её номер, −1 — такой не было. Касалась ли она (была ли среди решённых) — slotOf[номер] ≥ 0.
__device__ int previousOf(const LocalPatch* patches, int first, int count, int j) {
    for (int m = first; m < first + count; ++m)
        if (patches[m].b == j) return m;
    return -1;
}

// Тёплый старт между кадрами (Box3D b3PrepareContactsTask): точке — нормальный импульс точки прошлого кадра с тем же
// номером; паре — её импульс трения (вектором в мире — на новые касательные) и кручения.
__device__ void carryImpulses(SolverPair& p, const SolverPair& old) {
    for (int q = 0; q < p.count; ++q)
        for (int r = 0; r < old.count; ++r)
            if (old.points[r].id == p.points[q].id) p.points[q].normalImpulse = old.points[r].normalImpulse;
    const kp::Vector3 f = old.frictionImpulse[0] * old.tangent + old.frictionImpulse[1] * old.tangent.cross(old.normal);
    p.frictionImpulse[0] = f.dot(p.tangent), p.frictionImpulse[1] = f.dot(p.tangent.cross(p.normal)), p.twistImpulse = old.twistImpulse;
}

// Зазор точки на подшаге — по сдвигам тел с начала кадра.
__device__ kp::Real separationOf(const PairBodies& s, const SolverPair& p, const SolverPoint& q) {
    const kp::Vector3 d = (s.b.shift - s.a.shift) + (s.b.turn.rotate(q.anchorB) - s.a.turn.rotate(q.anchorA));
    return p.normal.dot(d) + q.baseSeparation;
}

// Тёплый старт (Box3D b3WarmStartContacts): накопленные импульсы пары — нормальные по точкам, трение в центре, кручение.
__device__ void warmStart(PairBodies& s, const SolverPair& p) {
    kp::Real total = 0;
    kp::Vector3 momentA, momentB;
    for (int q = 0; q < p.count; ++q) {
        const SolverPoint& point = p.points[q];
        total += point.normalImpulse, momentA += point.normalImpulse * point.anchorA, momentB += point.normalImpulse * point.anchorB;
    }
    const kp::Vector3 f = p.frictionImpulse[0] * p.tangent + p.frictionImpulse[1] * p.tangent.cross(p.normal), twist = p.twistImpulse * p.normal;
    const kp::Vector3 linear = f + total * p.normal;
    s.a.velocity -= s.a.inverseMass * linear, s.a.spin -= s.a.inverseInertia.times(momentA.cross(p.normal) + p.centerA.cross(f) + twist);
    s.b.velocity += s.b.inverseMass * linear, s.b.spin += s.b.inverseInertia.times(momentB.cross(p.normal) + p.centerB.cross(f) + twist);
}

// Толкание (Box3D b3PushContacts): только нормали, со сдвигом. Зазор больше нуля — сдвиг s / h разрешает сближение ровно до
// касания; перекрытие — мягкий сдвиг max(μ_m β s, −contactSpeed) с масштабами массы и импульса.
__device__ void push(PairBodies& s, SolverPair& p, Softness soft, kp::Real inverseH, kp::Real contactSpeed) {
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point);
        kp::Real bias = separation * inverseH, massScale = 1, impulseScale = 0;
        if (separation <= 0) {
            const kp::Real softBias = soft.massScale * soft.biasRate * separation;
            bias = softBias > -contactSpeed ? softBias : -contactSpeed, massScale = soft.massScale, impulseScale = soft.impulseScale;
        }
        const kp::Real vn = velocityAt(s, point.anchorA, point.anchorB).dot(p.normal);
        const kp::Real impulse = -point.normalMass * (massScale * vn + bias) - impulseScale * point.normalImpulse;
        const kp::Real total = point.normalImpulse + impulse > 0 ? point.normalImpulse + impulse : kp::Real(0);
        apply(s, point.anchorA, point.anchorB, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Трение в центре площадки: импульс по двум касательным блоком 2×2, длиной не больше friction · сумма нормальных.
__device__ void centralFriction(PairBodies& s, SolverPair& p, kp::Real totalNormal) {
    const kp::Vector3 t2 = p.tangent.cross(p.normal), vr = velocityAt(s, p.centerA, p.centerB);
    const kp::Real v1 = vr.dot(p.tangent), v2 = vr.dot(t2);
    kp::Real f1 = p.frictionImpulse[0] - (p.tangentMass[0] * v1 + p.tangentMass[1] * v2), f2 = p.frictionImpulse[1] - (p.tangentMass[1] * v1 + p.tangentMass[2] * v2);
    const kp::Real limit = p.friction * totalNormal, squared = f1 * f1 + f2 * f2;
    if (squared > limit * limit) {
        const kp::Real scale = limit / kp::sqrt(squared);
        f1 *= scale, f2 *= scale;
    }
    apply(s, p.centerA, p.centerB, (f1 - p.frictionImpulse[0]) * p.tangent + (f2 - p.frictionImpulse[1]) * t2);
    p.frictionImpulse[0] = f1, p.frictionImpulse[1] = f2;
}

// Расслабление (Box3D b3SolveContacts): нормали без мягкого сдвига (только сближение до касания), затем кручение — не
// больше friction · Σ плечо · импульс, — и трение в центре площадки.
__device__ void relax(PairBodies& s, SolverPair& p, kp::Real inverseH) {
    kp::Real totalNormal = 0, twistLimit = 0;
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point), bias = separation > 0 ? separation * inverseH : kp::Real(0);
        const kp::Real vn = velocityAt(s, point.anchorA, point.anchorB).dot(p.normal);
        const kp::Real raw = point.normalImpulse - point.normalMass * (vn + bias), total = raw > 0 ? raw : kp::Real(0);
        apply(s, point.anchorA, point.anchorB, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total, point.totalNormalImpulse += total, totalNormal += total, twistLimit += point.leverArm * total;
    }
    const kp::Real limit = p.friction * twistLimit, wanted = p.twistImpulse - p.twistMass * p.normal.dot(s.b.spin - s.a.spin);
    const kp::Real twist = wanted > limit ? limit : wanted < -limit ? -limit : wanted;
    s.a.spin -= s.a.inverseInertia.times((twist - p.twistImpulse) * p.normal), s.b.spin += s.b.inverseInertia.times((twist - p.twistImpulse) * p.normal);
    p.twistImpulse = twist;
    centralFriction(s, p, totalNormal);
}

// Отскок (Box3D b3ApplyRestitution) после подшагов: точка, сближавшаяся в начале кадра быстрее порога и сжатая, получает
// скорость −e · v₀; ограничение Пуассона (импульс отскока не больше e · импульса сжатия) не даёт телу набрать энергию.
__device__ void restitute(PairBodies& s, SolverPair& p, kp::Real inverseH, kp::Real threshold) {
    for (int q = 0; q < p.count; ++q) {
        SolverPoint& point = p.points[q];
        const kp::Real compression = point.totalNormalImpulse - point.restitutionImpulse;
        const bool armed = point.relativeVelocity < -threshold && compression > 0;
        const kp::Real separation = separationOf(s, p, point);
        const kp::Real bias = armed ? p.restitution * point.relativeVelocity : separation > 0 ? separation * inverseH : kp::Real(0);
        const kp::Real vn = velocityAt(s, point.anchorA, point.anchorB).dot(p.normal);
        const kp::Real raw = point.normalImpulse - point.normalMass * (vn + bias);
        kp::Real impulse = (raw > 0 ? raw : kp::Real(0)) - point.normalImpulse;
        // Импульс сближения — часть импульса, гасящая скорость сближения; остальное — отскок.
        const kp::Real stop = -point.normalMass * vn > 0 ? -point.normalMass * vn : kp::Real(0), positive = impulse > 0 ? impulse : kp::Real(0);
        const kp::Real approach = stop < positive ? stop : positive;
        if (armed) {
            const kp::Real allowance = p.restitution * (compression + approach) - point.restitutionImpulse;
            impulse = impulse < approach + (allowance > 0 ? allowance : 0) ? impulse : approach + (allowance > 0 ? allowance : 0);
        }
        point.normalImpulse += impulse, point.restitutionImpulse += impulse - approach, point.totalNormalImpulse += impulse;
        apply(s, point.anchorA, point.anchorB, impulse * p.normal);
    }
}

// Фаза для одной пары: 0 — тёплый старт, 1 — толкание, 2 — расслабление, 3 — отскок (только пары с отскоком).
__device__ void solvePair(const kp::gpu::RigidArrays& b, SolverPair& p, int phase, const SolverStep& step) {
    if (p.count == 0 || (phase == 3 && p.restitution == 0)) return;
    PairBodies s{b.state[p.a], b.state[p.b]};
    if (phase == 0) warmStart(s, p);
    else if (phase == 1) push(s, p, p.b < b.dynamic ? step.contact : step.fixed, step.inverseH, step.contactSpeed);
    else if (phase == 2) relax(s, p, step.inverseH);
    else restitute(s, p, step.inverseH, step.restitutionThreshold);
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
// раскраска этого кадра, после точек), места пар среди них (slotOf), номера пар каждого тела (first, count), цвета пар.
struct PreviousFrame {
    const LocalPatch* patches;
    const SolverPair* solved;
    const int *slotOf, *first, *count;
    const int* color; // цвет пары по номеру — постоянная раскраска
};

// Пара этого кадра: где лежит она сама, её площадка в осях тел и признаки (found, patches, active, slotOf, inherited — по
// номеру пары).
struct PairOutput {
    SolverPair* found;
    LocalPatch* patches;
    int *active, *slotOf;
    int* inherited; // цвет пары в прошлом кадре; −1 — пара новая
    unsigned* deepest;
};

// Пара решателя из площадки; у пары, касавшейся в прошлом кадре (m — её номер в нём, −1 — нет), — её импульсы и цвет.
__device__ void finishPair(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const PreviousFrame& previous, const PairOutput& out, int at,
                           int i, int j, int m, const Patch& patch) {
    SolverPair& pair = out.found[at];
    preparePair(b, i, j, patch, k, pair, out.deepest);
    if (m >= 0 && k.carry) carryImpulses(pair, previous.solved[previous.slotOf[m]]);
    out.active[at] = pair.count > 0, out.inherited[at] = m >= 0 ? previous.color[m] : -1;
}

// Поиск площадки (hullContactOf, тот же код, что у CPU, с осью прошлого кадра axis) и четыре точки из найденных; площадка в
// осях тел и ось этого кадра — в local. Запас поиска — путь сближения тел за кадр dt поверх speculative, не больше maxMargin.
__device__ Patch searchPatch(const kp::gpu::RigidArrays& b, const kp::gpu::HullArrays& hulls, const kp::gpu::CubeConstants& k, int i, int j, kp::Real dt,
                             const kp::Transform& A, const kp::Transform& B, AxisCache axis, LocalPatch& local) {
    const kp::gpu::SolverState &a = b.state[i], &c = b.state[j];
    const kp::Real closing = (c.velocity - a.velocity).length() + a.spin.length() * b.halfExtent[i].length() + c.spin.length() * b.halfExtent[j].length();
    const kp::Real margin = k.speculative + dt * closing < k.maxMargin ? k.speculative + dt * closing : k.maxMargin;
    kp::gpu::HullContact contact;
    hullContactOf(hullOf(hulls, b.shapeOf[i]), A, hullOf(hulls, b.shapeOf[j]), B, margin, k.touching, k.boundary, k.recycle, contact, axis);
    const Patch patch = patchOf(contact);
    local = localOf(patch, A, B), local.b = j, local.axis = axis;
    return patch;
}

// Площадка пары и пара решателя: площадка пары, касавшейся в прошлом кадре, пока годится (stillValid), переносится в новые
// позы без поиска, иначе — поиск с осью прошлого кадра (есть и у пар без точек). Перенос и поиск — в одном ядре: отдельные проходы (перенос по всем парам, поиск по собранным подряд)
// вышли в 1,5–3 раза дольше — каждый заново читает разбросанные данные прошлого кадра (замер шага 2 M2).
extern "C" __global__ void cubeManifolds(kp::gpu::RigidArrays b, kp::gpu::HullArrays hulls, kp::gpu::CubeConstants k, const int* pairs, const int* pairStart,
                                         const int* pairsOf, int capacity, kp::Real dt, PreviousFrame previous, PairOutput out, int* counters) {
    const int at = threadNumber();
    if (at >= capacity) return;
    if (at == 0) { // переполнение мест под пары: counters[1] — кадров, counters[2] — наибольшее число пар, просивших места
        const int wanted = pairStart[b.dynamic - 1] + pairsOf[b.dynamic - 1];
        if (wanted > capacity) __atomic_fetch_add(counters + 1, 1, __ATOMIC_RELAXED);
        __atomic_fetch_max(counters + 2, wanted, __ATOMIC_RELAXED);
    }
    out.active[at] = 0, out.slotOf[at] = -1;
    if (at >= pairStart[b.dynamic - 1] + pairsOf[b.dynamic - 1]) return;
    const int i = pairs[2 * at], j = pairs[2 * at + 1];
    const int m = previousOf(previous.patches, previous.first[i], previous.count[i], j), touched = m >= 0 && previous.slotOf[m] >= 0 ? m : -1;
    const kp::Transform A{b.position[i], b.orientation[i]}, B{b.position[j], b.orientation[j]};
    LocalPatch& local = out.patches[at];
    Patch patch;
    if (touched >= 0 && stillValid(previous.patches[m], A, B, k.recycle)) {
        __atomic_fetch_add(counters, 1, __ATOMIC_RELAXED); // площадок без поиска
        local = previous.patches[m], patch = worldOf(local, A, B);
    } else
        patch = searchPatch(b, hulls, k, i, j, dt, A, B, m >= 0 ? previous.patches[m].axis : AxisCache{}, local);
    finishPair(b, k, previous, out, at, i, j, touched, patch);
}

// Скорости подшага: сила тяжести и вязкое затухание v ← (v + h g) / (1 + h c), скорость не больше maxSpeed — как в Box3D.
extern "C" __global__ void cubeIntegrateVelocities(kp::gpu::RigidArrays b, kp::Vector3 gravity, kp::Real h, kp::Real damping, kp::Real maxSpeed) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::Real keep = 1 / (1 + h * damping);
    kp::gpu::SolverState& s = b.state[i];
    s.velocity = keep * (s.velocity + h * gravity), s.spin = keep * s.spin;
    if (const kp::Real squared = s.velocity.lengthSquare(); squared > maxSpeed * maxSpeed) s.velocity = (maxSpeed / kp::sqrt(squared)) * s.velocity;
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

// Постоянная раскраска (Box3D constraint_graph.c: пара остаётся в своём цвете, пока касание длится): пара, касавшаяся и
// в прошлом кадре, берёт прошлый цвет и занимает его у своих тел. Прошлая раскраска была верной, поэтому у двух таких пар
// одного тела цвета разные; новые пары (−1) красятся раундами вокруг занятых цветов.
extern "C" __global__ void cubeInheritColors(const int* list, int count, const int* inherited, const void* solverPairs, int dynamic, int* color,
                                             unsigned long long* used) {
    const int p = threadNumber();
    if (p >= count) return;
    const int c = inherited[list[p]];
    color[p] = c;
    if (c < 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    __atomic_fetch_or(&used[pair.a], 1ull << c, __ATOMIC_RELAXED);
    if (pair.b < dynamic) __atomic_fetch_or(&used[pair.b], 1ull << c, __ATOMIC_RELAXED);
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
// не зависит. slotOf[номер] и pairColor[номер] — место и цвет пары: по ним её найдут тёплый старт и раскраска следующего кадра.
extern "C" __global__ void cubeColorScatter(const int* list, int count, const int* color, const int* colorStart, int* colorFill, int* slotOf, int* pairColor) {
    const int p = threadNumber();
    if (p >= count) return;
    slotOf[list[p]] = colorStart[color[p]] + __atomic_fetch_add(&colorFill[color[p]], 1, __ATOMIC_RELAXED), pairColor[list[p]] = color[p];
}

// Пары — на свои места, нить на четырёхбайтовое слово: соседние нити пишут соседние слова одной пары. Нить на пару писала
// бы 32 разбросанных куска на варп мелкими порциями — так копирование стоило 27 мс на 100 000 пар.
extern "C" __global__ void cubeCopyPairs(const int* list, int count, const int* slotOf, const unsigned* found, unsigned* colored, int words) {
    const long long t = static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (t >= static_cast<long long>(count) * words) return;
    const int p = int(t / words), word = int(t % words), k = list[p];
    colored[static_cast<long long>(slotOf[k]) * words + word] = found[static_cast<long long>(k) * words + word];
}

// Одна фаза (solvePair) для пар одного цвета — с first, count штук: нить на пару.
extern "C" __global__ void cubeSolvePairs(kp::gpu::RigidArrays b, void* colored, int first, int count, int phase, SolverStep step) {
    const int t = threadNumber();
    if (t < count) solvePair(b, static_cast<SolverPair*>(colored)[first + t], phase, step);
}

// Нечисла в позициях подвижных тел.
extern "C" __global__ void cubeBroken(kp::gpu::RigidArrays b, int* broken) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::Vector3 p = b.position[i];
    if (!kp::isFinite(p.x) || !kp::isFinite(p.y) || !kp::isFinite(p.z)) __atomic_fetch_add(broken, 1, __ATOMIC_RELAXED);
}

// Раскладка M2: размеры пары решателя, постоянных кадра, записи тела, площадки в осях тел и постоянных подшага в этом модуле.
extern "C" __global__ void cubeLayout(int* sizes) {
    sizes[0] = int(sizeof(SolverPair)), sizes[1] = int(sizeof(kp::gpu::CubeConstants)), sizes[2] = int(sizeof(kp::gpu::SolverState));
    sizes[3] = int(sizeof(LocalPatch)), sizes[4] = int(sizeof(SolverStep));
}
