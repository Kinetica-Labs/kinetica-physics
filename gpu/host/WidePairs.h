// Шаг пачки малых островов на широких числах — только у процессора (KP_HOST_KERNELS): пары одного цвета решаются по kWide
// штук одними командами над регистрами, как b3SolveContacts у Box3D (contact_solver_wide.inl). Пачка пар живёт весь кадр: что
// зависит только от поз тел (плечи, зазоры, массы вдоль нормали), считается раз на подшаг (place), а не в каждой из трёх фаз;
// постоянное за кадр (касательные, массы трения, плечи кручения) — один раз (derive). Формулы — те же, что у warmStart, push,
// relax и rub в CubeKernels.cu, действие в действие: ветвление заменено выбором значения (pick), числа у каждой пары свои —
// ответ бит в бит как у solvePair. Включается в CubeKernels.cu внутри его безымянного пространства имён.

#ifdef __AVX2__
constexpr int kWide = 8; // пар в пачке — чисел в регистре: у AVX2 восемь
#else
constexpr int kWide = 4; // у SSE2 и NEON — четыре
#endif
constexpr int kNarrow = 2; // пар цвета меньше — решаются по одной
static_assert(sizeof(kp::Real) == 4, "широкий решатель — во float: числа пачки лежат в одном регистре");
typedef kp::Real RealW __attribute__((vector_size(4 * kWide)));
typedef std::int32_t MaskW __attribute__((vector_size(4 * kWide))); // итог сравнения: −1 — да, 0 — нет

#define KP_WIDE __attribute__((always_inline)) inline

KP_WIDE RealW wide(kp::Real v) {
    RealW all = {};
    for (int lane = 0; lane < kWide; ++lane) all[lane] = v;
    return all;
}
KP_WIDE RealW pick(MaskW mask, RealW yes, RealW no) { return RealW((MaskW(yes) & mask) | (MaskW(no) & ~mask)); }
KP_WIDE RealW sqrtOf(RealW v) {
    RealW root = {};
    for (int lane = 0; lane < kWide; ++lane) root[lane] = kp::sqrt(v[lane]);
    return root;
}

// kp::Vector3, kp::Quaternion и WorldInertia пар пачки: те же формулы.
struct VectorW {
    RealW x, y, z;
    KP_WIDE RealW dot(VectorW other) const { return x * other.x + y * other.y + z * other.z; }
    KP_WIDE VectorW cross(VectorW other) const { return {y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x}; }
    KP_WIDE RealW length() const { return sqrtOf(dot(*this)); }
};
KP_WIDE VectorW operator+(VectorW a, VectorW b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
KP_WIDE VectorW operator-(VectorW a, VectorW b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
KP_WIDE VectorW operator*(RealW s, VectorW v) { return {s * v.x, s * v.y, s * v.z}; }
KP_WIDE VectorW pick(MaskW mask, VectorW yes, VectorW no) { return {pick(mask, yes.x, no.x), pick(mask, yes.y, no.y), pick(mask, yes.z, no.z)}; }

struct QuaternionW {
    RealW w, x, y, z;
    KP_WIDE VectorW rotate(VectorW v) const {
        const VectorW u{x, y, z};
        const VectorW t = wide(2) * u.cross(v);
        return v + w * t + u.cross(t);
    }
};
struct InertiaW {
    RealW xx, yy, zz, xy, xz, yz;
    KP_WIDE VectorW times(VectorW v) const { return {xx * v.x + xy * v.y + xz * v.z, xy * v.x + yy * v.y + yz * v.z, xz * v.x + yz * v.y + zz * v.z}; }
};

// Число, вектор, поворот и инерция одной пары — на дорожку lane пачки, и обратно.
KP_WIDE void put(VectorW& all, int lane, kp::Vector3 v) { all.x[lane] = v.x, all.y[lane] = v.y, all.z[lane] = v.z; }
KP_WIDE void put(QuaternionW& all, int lane, kp::Quaternion q) { all.w[lane] = q.w, all.x[lane] = q.x, all.y[lane] = q.y, all.z[lane] = q.z; }
KP_WIDE void put(InertiaW& all, int lane, const kp::gpu::WorldInertia& m) {
    all.xx[lane] = m.xx, all.yy[lane] = m.yy, all.zz[lane] = m.zz, all.xy[lane] = m.xy, all.xz[lane] = m.xz, all.yz[lane] = m.yz;
}
KP_WIDE kp::Vector3 take(const VectorW& all, int lane) { return {all.x[lane], all.y[lane], all.z[lane]}; }

struct ArmsW { // плечи точки у тел A и B (Arms)
    VectorW a, b;
};
struct FrictionMassW { // FrictionMass
    RealW tangent[3], twist;
};
struct SoftW { // Softness: у пары с неподвижным телом своя
    RealW biasRate, massScale, impulseScale;
};

// Пачка до kWide пар одного цвета без общих тел — на весь кадр.
struct PairsW {
    int first, n;                              // места пар в порядке цветов острова и их число; дорожки сверх n повторяют первую
    kp::gpu::SolverState *a[kWide], *b[kWide]; // тела дорожек
    unsigned writesB, bouncy;                  // по биту на дорожку: телу B решатель пишет скорость; у пары есть отскок
    // Постоянное за кадр: пара, массы её тел и то, что из них выводится (derive).
    MaskW count;
    VectorW normal, tangent, tangent2, centerA, centerB, anchorA[kSolverPoints], anchorB[kSolverPoints];
    RealW baseSeparation[kSolverPoints], lever[kSolverPoints], friction, inverseMassA, inverseMassB;
    InertiaW inertiaA, inertiaB;
    FrictionMassW frictionMass;
    SoftW soft;
    // Импульсы: из записей пар в начале кадра, обратно — после подшагов (keepImpulses).
    RealW normalImpulse[kSolverPoints], frictionImpulse[2], twistImpulse;
    // По позам тел, раз на подшаг (place): плечи точек и центра трения, зазоры, массы вдоль нормали.
    ArmsW arms[kSolverPoints], center;
    RealW separation[kSolverPoints], normalMass[kSolverPoints];
};

// Скорости тел пачки: читаются перед фазой и пишутся после неё — между фазами их меняют пачки других цветов.
struct MotionW {
    VectorW velocity, spin;
};
struct MotionsW {
    MotionW a, b;
};
KP_WIDE MotionsW motionsOf(const PairsW& w) {
    MotionsW m = {};
    for (int lane = 0; lane < kWide; ++lane) {
        put(m.a.velocity, lane, w.a[lane]->velocity), put(m.a.spin, lane, w.a[lane]->spin);
        put(m.b.velocity, lane, w.b[lane]->velocity), put(m.b.spin, lane, w.b[lane]->spin);
    }
    return m;
}
KP_WIDE void keepMotions(const PairsW& w, const MotionsW& m) {
    for (int lane = 0; lane < w.n; ++lane) {
        w.a[lane]->velocity = take(m.a.velocity, lane), w.a[lane]->spin = take(m.a.spin, lane);
        if (w.writesB >> lane & 1) w.b[lane]->velocity = take(m.b.velocity, lane), w.b[lane]->spin = take(m.b.spin, lane);
    }
}

// Импульс P в точке с плечами r — как apply.
KP_WIDE void apply(const PairsW& w, MotionsW& m, const ArmsW& r, VectorW P) {
    m.a.velocity = m.a.velocity - w.inverseMassA * P, m.a.spin = m.a.spin - w.inertiaA.times(r.a.cross(P));
    m.b.velocity = m.b.velocity + w.inverseMassB * P, m.b.spin = m.b.spin + w.inertiaB.times(r.b.cross(P));
}
KP_WIDE VectorW velocityAt(const MotionsW& m, const ArmsW& r) {
    return m.b.velocity + m.b.spin.cross(r.b) - m.a.velocity - m.a.spin.cross(r.a);
}
KP_WIDE RealW massAlong(const PairsW& w, const ArmsW& r, VectorW d) {
    const VectorW ra = r.a.cross(d), rb = r.b.cross(d);
    const RealW k = w.inverseMassA + w.inverseMassB + ra.dot(w.inertiaA.times(ra)) + rb.dot(w.inertiaB.times(rb));
    return pick(k > wide(0), wide(1) / k, wide(0));
}
KP_WIDE VectorW tangentOf(VectorW n) {
    const MaskW steep = (n.x > wide(kp::Real(0.5))) | (n.x < wide(kp::Real(-0.5)));
    const VectorW t{pick(steep, n.y, wide(0)), pick(steep, -n.x, n.z), pick(steep, wide(0), -n.y)};
    return (wide(1) / t.length()) * t;
}
KP_WIDE FrictionMassW frictionMassOf(const PairsW& w) {
    const VectorW a1 = w.centerA.cross(w.tangent), a2 = w.centerA.cross(w.tangent2), b1 = w.centerB.cross(w.tangent), b2 = w.centerB.cross(w.tangent2);
    const RealW m = w.inverseMassA + w.inverseMassB;
    const RealW k11 = m + a1.dot(w.inertiaA.times(a1)) + b1.dot(w.inertiaB.times(b1));
    const RealW k22 = m + a2.dot(w.inertiaA.times(a2)) + b2.dot(w.inertiaB.times(b2));
    const RealW k12 = a1.dot(w.inertiaA.times(a2)) + b1.dot(w.inertiaB.times(b2));
    const RealW det = k11 * k22 - k12 * k12, inverse = pick(det != wide(0), wide(1) / det, wide(0));
    const RealW twist = w.normal.dot(w.inertiaA.times(w.normal)) + w.normal.dot(w.inertiaB.times(w.normal));
    return {{inverse * k22, -inverse * k12, inverse * k11}, pick(twist > wide(0), wide(1) / twist, wide(0))};
}

// Дорожка lane пачки — пара p и её тела: постоянное за кадр и импульсы. Точек сверх счёта у пары нет — на их месте нули.
template <class Bodies>
KP_WIDE void loadLane(PairsW& w, int lane, const SolverPair& p, const Bodies& bodies, const SolverStep& step) {
    const kp::gpu::SolverState &a = bodies[p.a], &b = bodies[p.b];
    const Softness& soft = p.b >= bodies.dynamic ? step.fixed : step.contact;
    w.a[lane] = &bodies[p.a], w.b[lane] = &bodies[p.b];
    w.writesB |= unsigned(p.b < bodies.massive) << lane, w.bouncy |= unsigned(p.restitution > 0) << lane;
    w.count[lane] = p.count, w.friction[lane] = p.friction;
    put(w.normal, lane, p.normal), put(w.centerA, lane, p.centerA), put(w.centerB, lane, p.centerB);
    w.inverseMassA[lane] = a.inverseMass, w.inverseMassB[lane] = b.inverseMass, put(w.inertiaA, lane, a.inverseInertia), put(w.inertiaB, lane, b.inverseInertia);
    w.soft.biasRate[lane] = soft.biasRate, w.soft.massScale[lane] = soft.massScale, w.soft.impulseScale[lane] = soft.impulseScale;
    w.frictionImpulse[0][lane] = p.frictionImpulse[0], w.frictionImpulse[1][lane] = p.frictionImpulse[1], w.twistImpulse[lane] = p.twistImpulse;
    for (int q = 0; q < kSolverPoints; ++q) {
        const SolverPoint point = q < p.count ? p.points[q] : SolverPoint{};
        put(w.anchorA[q], lane, point.anchorA), put(w.anchorB[q], lane, point.anchorB);
        w.baseSeparation[q][lane] = point.baseSeparation, w.normalImpulse[q][lane] = point.normalImpulse;
    }
}

// Что выводится из пары и не меняется за кадр: касательные (tangentOf), плечи кручения точек (rub), массы трения.
KP_WIDE void derive(PairsW& w) {
    w.tangent = tangentOf(w.normal), w.tangent2 = w.tangent.cross(w.normal);
    for (int q = 0; q < kSolverPoints; ++q) w.lever[q] = (w.anchorA[q] - w.centerA).length();
    w.frictionMass = frictionMassOf(w);
}

// Плечи точки по позам тел (armsOf) и расхождение d точек B и A с начала кадра (separationOf): shift — сдвиг B против A.
struct PlacedW {
    ArmsW arms;
    VectorW d;
};
KP_WIDE PlacedW placed(VectorW shift, const QuaternionW& turnA, const QuaternionW& turnB, VectorW anchorA, VectorW anchorB) {
    const VectorW ra = turnA.rotate(anchorA), rb = turnB.rotate(anchorB);
    const VectorW d = shift + (rb - ra), apart = wide(kp::Real(0.5)) * (d - (anchorB - anchorA));
    return {{ra + apart, rb - apart}, d};
}

// Плечи, зазоры и массы вдоль нормали точек пачки и плечи центра трения — по позам тел: в начале кадра и после каждого сдвига
// тел. Фазы между сдвигами берут готовое: поза тела меняется только в integratePosition.
KP_WIDE void place(PairsW& w) {
    VectorW shiftA = {}, shiftB = {};
    QuaternionW turnA = {}, turnB = {};
    for (int lane = 0; lane < kWide; ++lane) {
        put(shiftA, lane, w.a[lane]->shift), put(turnA, lane, w.a[lane]->turn);
        put(shiftB, lane, w.b[lane]->shift), put(turnB, lane, w.b[lane]->turn);
    }
    const VectorW shift = shiftB - shiftA;
    for (int q = 0; q < kSolverPoints; ++q) {
        const PlacedW at = placed(shift, turnA, turnB, w.anchorA[q], w.anchorB[q]);
        w.arms[q] = at.arms, w.separation[q] = w.normal.dot(at.d) + w.baseSeparation[q], w.normalMass[q] = massAlong(w, at.arms, w.normal);
    }
    w.center = placed(shift, turnA, turnB, w.centerA, w.centerB).arms;
}

// Тёплый старт — как warmStart.
KP_WIDE void warmStart(const PairsW& w, MotionsW& m) {
    RealW total = wide(0);
    VectorW momentA{total, total, total}, momentB = momentA;
    for (int q = 0; q < kSolverPoints; ++q) {
        const MaskW has = w.count > q;
        const RealW impulse = w.normalImpulse[q];
        total = pick(has, total + impulse, total);
        momentA = pick(has, momentA + impulse * w.arms[q].a, momentA), momentB = pick(has, momentB + impulse * w.arms[q].b, momentB);
    }
    const VectorW f = w.frictionImpulse[0] * w.tangent + w.frictionImpulse[1] * w.tangent2, twist = w.twistImpulse * w.normal;
    const VectorW linear = f + total * w.normal;
    m.a.velocity = m.a.velocity - w.inverseMassA * linear, m.a.spin = m.a.spin - w.inertiaA.times(momentA.cross(w.normal) + w.center.a.cross(f) + twist);
    m.b.velocity = m.b.velocity + w.inverseMassB * linear, m.b.spin = m.b.spin + w.inertiaB.times(momentB.cross(w.normal) + w.center.b.cross(f) + twist);
}

// Новый импульс total точки q — телам и в пачку; только у пар, где такая точка есть.
KP_WIDE void setPoint(PairsW& w, MotionsW& m, int q, RealW total) {
    const MaskW has = w.count > q;
    MotionsW pushed = m;
    apply(w, pushed, w.arms[q], (total - w.normalImpulse[q]) * w.normal);
    m.a.velocity = pick(has, pushed.a.velocity, m.a.velocity), m.a.spin = pick(has, pushed.a.spin, m.a.spin);
    m.b.velocity = pick(has, pushed.b.velocity, m.b.velocity), m.b.spin = pick(has, pushed.b.spin, m.b.spin);
    w.normalImpulse[q] = pick(has, total, w.normalImpulse[q]);
}

// Толкание — как push.
KP_WIDE void push(PairsW& w, MotionsW& m, const SolverStep& step) {
    for (int q = 0; q < kSolverPoints; ++q) {
        const RealW separation = w.separation[q], softBias = w.soft.massScale * w.soft.biasRate * separation;
        const MaskW deep = separation <= wide(0);
        const RealW bias = pick(deep, pick(softBias > wide(-step.contactSpeed), softBias, wide(-step.contactSpeed)), separation * wide(step.inverseH));
        const RealW massScale = pick(deep, w.soft.massScale, wide(1)), impulseScale = pick(deep, w.soft.impulseScale, wide(0));
        const RealW vn = velocityAt(m, w.arms[q]).dot(w.normal);
        const RealW impulse = -w.normalMass[q] * (massScale * vn + bias) - impulseScale * w.normalImpulse[q];
        const RealW sum = w.normalImpulse[q] + impulse;
        setPoint(w, m, q, pick(sum > wide(0), sum, wide(0)));
    }
}

// Трение в центре площадки — как centralFriction.
KP_WIDE void centralFriction(PairsW& w, MotionsW& m, RealW totalNormal) {
    const VectorW vr = velocityAt(m, w.center);
    const RealW v1 = vr.dot(w.tangent), v2 = vr.dot(w.tangent2);
    const RealW raw1 = w.frictionImpulse[0] - (w.frictionMass.tangent[0] * v1 + w.frictionMass.tangent[1] * v2);
    const RealW raw2 = w.frictionImpulse[1] - (w.frictionMass.tangent[1] * v1 + w.frictionMass.tangent[2] * v2);
    const RealW limit = w.friction * totalNormal, squared = raw1 * raw1 + raw2 * raw2, scale = limit / sqrtOf(squared);
    const MaskW over = squared > limit * limit;
    const RealW f1 = pick(over, raw1 * scale, raw1), f2 = pick(over, raw2 * scale, raw2);
    apply(w, m, w.center, (f1 - w.frictionImpulse[0]) * w.tangent + (f2 - w.frictionImpulse[1]) * w.tangent2);
    w.frictionImpulse[0] = f1, w.frictionImpulse[1] = f2;
}

// Кручение и трение — как rub; сумму импульсов пар с отскоком (холодная запись) дописывает noteCompression.
KP_WIDE void rub(PairsW& w, MotionsW& m) {
    RealW totalNormal = wide(0), twistLimit = wide(0);
    for (int q = 0; q < kSolverPoints; ++q) {
        const MaskW has = w.count > q;
        totalNormal = pick(has, totalNormal + w.normalImpulse[q], totalNormal);
        twistLimit = pick(has, twistLimit + w.lever[q] * w.normalImpulse[q], twistLimit);
    }
    const RealW limit = w.friction * twistLimit, wanted = w.twistImpulse - w.frictionMass.twist * w.normal.dot(m.b.spin - m.a.spin);
    const RealW twist = pick(wanted > limit, limit, pick(wanted < -limit, -limit, wanted));
    const VectorW turn = (twist - w.twistImpulse) * w.normal;
    m.a.spin = m.a.spin - w.inertiaA.times(turn), m.b.spin = m.b.spin + w.inertiaB.times(turn);
    w.twistImpulse = twist;
    centralFriction(w, m, totalNormal);
}

// Расслабление — как relax.
KP_WIDE void relax(PairsW& w, MotionsW& m, kp::Real inverseH) {
    for (int q = 0; q < kSolverPoints; ++q) {
        const RealW bias = pick(w.separation[q] > wide(0), w.separation[q] * wide(inverseH), wide(0));
        const RealW vn = velocityAt(m, w.arms[q]).dot(w.normal);
        const RealW raw = w.normalImpulse[q] - w.normalMass[q] * (vn + bias);
        setPoint(w, m, q, pick(raw > wide(0), raw, wide(0)));
    }
    rub(w, m);
}

// Сжатие пар с отскоком: нормальные импульсы расслабления — в сумму холодной записи (у solvePair её копит rub).
template <class Island>
KP_WIDE void noteCompression(const Island& island, const PairsW& w) {
    for (unsigned lanes = w.bouncy; lanes != 0; lanes &= lanes - 1) {
        const int lane = __builtin_ctz(lanes);
        for (int q = 0; q < w.count[lane]; ++q) island.cold(w.first + lane)->points[q].totalNormalImpulse += w.normalImpulse[q][lane];
    }
}

// Импульсы пачки — в записи её пар (keepImpulses у solvePair).
template <class Island>
KP_WIDE void keepImpulses(const Island& island, const PairsW& w) {
    for (int lane = 0; lane < w.n; ++lane) {
        SolverPair& p = island.pair(w.first + lane);
        for (int q = 0; q < p.count; ++q) p.points[q].normalImpulse = w.normalImpulse[q][lane];
        p.frictionImpulse[0] = w.frictionImpulse[0][lane], p.frictionImpulse[1] = w.frictionImpulse[1][lane], p.twistImpulse = w.twistImpulse[lane];
    }
}

// Можно ли решать пары разом: ни одному телу скорость не пишут две из них (у общей раскраски группа пар одной пары тел — в
// одном цвете), у каждой есть точки и хоть одно тело с массой (иначе solvePair её не трогает).
template <class Island, class Bodies>
bool independent(const Island& island, const Bodies& bodies, int first, int n) {
    int written[2 * kWide], count = 0;
    for (int i = first; i < first + n; ++i) {
        const SolverPair& p = island.pair(i);
        if (p.count == 0 || (bodies[p.a].inverseMass == 0 && bodies[p.b].inverseMass == 0)) return false;
        written[count++] = p.a;
        if (p.b < bodies.massive) written[count++] = p.b;
    }
    for (int i = 1; i < count; ++i)
        for (int j = 0; j < i; ++j)
            if (written[i] == written[j]) return false;
    return true;
}

// Пары цвета подряд: места в порядке цветов, число и номер пачки (−1 — пары решаются по одной, solvePair).
struct Run {
    int first, n, pack;
};

// Раскладка пар острова: пары каждого цвета — подряд по kWide; пачкой становятся те, что можно решать разом.
template <class Island, class Bodies>
int packPairs(const Island& island, const Bodies& bodies, const IslandColors& colors, const SolverStep& step, Run* runs, PairsW* packs) {
    int count = 0, made = 0;
    for (int r = 0; r < colors.count; ++r)
        for (int first = colors.edge[r]; first < colors.edge[r + 1]; first += kWide) {
            const int left = colors.edge[r + 1] - first, n = left < kWide ? left : kWide;
            const bool together = n >= kNarrow && independent(island, bodies, first, n);
            runs[count++] = {first, n, together ? made : -1};
            if (!together) continue;
            PairsW& w = packs[made++];
            w.first = first, w.n = n, w.writesB = w.bouncy = 0;
            for (int lane = 0; lane < kWide; ++lane) loadLane(w, lane, island.pair(first + (lane < n ? lane : 0)), bodies, step);
            w.bouncy &= (1u << n) - 1;
            derive(w);
        }
    return count;
}

// Фаза решателя (0 — тёплый старт, 1 — толкание, 2 — расслабление) для пар одного куска цвета.
template <class Island, class Bodies>
KP_WIDE void solveRun(const Island& island, const Bodies& bodies, const Run& run, PairsW* packs, int phase, const SolverStep& step) {
    if (run.pack < 0) {
        for (int i = run.first; i < run.first + run.n; ++i) solvePair(bodies, island.pair(i), island.cold(i), phase, step);
        return;
    }
    PairsW& w = packs[run.pack];
    MotionsW m = motionsOf(w);
    if (phase == 0) warmStart(w, m);
    else if (phase == 1) push(w, m, step);
    else relax(w, m, step.inverseH), noteCompression(island, w);
    keepMotions(w, m);
}

// Подшаги и отскок пачки малых островов на пружинах — то же, что stepIsland без жёсткого решения и прохода по опорам.
template <class Island>
void stepWide(const Island& island, const IslandColors& colors, const IslandStep& k) {
    const auto bodies = island.bodies();
    Run runs[kIslandPairs];
    PairsW packs[kIslandPairs / kNarrow];
    const int count = packPairs(island, bodies, colors, k.step, runs, packs);
    const auto solve = [&](int phase) {
        for (int i = 0; i < count; ++i) solveRun(island, bodies, runs[i], packs, phase, k.step);
    };
    const auto placeAll = [&] {
        for (int i = 0; i < count; ++i)
            if (runs[i].pack >= 0) place(packs[runs[i].pack]);
    };
    placeAll();
    for (int s = 0; s < k.substeps; ++s) {
        eachBody(island, [&](int body) { integrateVelocity(bodies[body], k.gravity, k.h, k.damping, k.maxSpeed); });
        if (k.warmStart) solve(0);
        solve(1);
        eachBody(island, [&](int body) { integratePosition(bodies[body], k.h); });
        placeAll();
        if (k.relax) solve(2);
    }
    for (int i = 0; i < count; ++i)
        if (runs[i].pack >= 0) keepImpulses(island, packs[runs[i].pack]);
    for (int r = 0; r < k.restitutionIterations; ++r) islandPhase(island, colors, 3, k.step);
}

#undef KP_WIDE
