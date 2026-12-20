// Решатель пар на широких числах — только у процессора (KP_HOST_KERNELS): пары одного цвета решаются по kWide штук одними
// командами над регистрами, как b3SolveContacts у Box3D (contact_solver_wide.inl). Формулы — те же, что у warmStart, push,
// relax и rub в CubeSubstep.h, действие в действие: ветвление заменено выбором значения (pick), числа у каждой пары свои —
// ответ бит в бит как у solvePair. Пачки живут весь кадр — у малых островов в шаге пачки островов (stepWide), у больших — в
// массиве пачек (CubeWide), как подготовленные контакты Box3D: постоянное за кадр (касательные, массы трения, плечи кручения)
// считается раз, плечи, зазоры и массы вдоль нормали — раз на подшаг (place), фазы читают готовое и собирают только скорости
// тел. Включается в CubeIslandSolver.cu внутри его безымянного пространства имён.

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

KP_WIDE int packLength(int left) { return left < kWide ? left : kWide; } // пар в пачке, когда left пар ещё не разложены
KP_WIDE int packCount(int pairs) { return (pairs + kWide - 1) / kWide; } // пачек на pairs мест цвета

KP_WIDE RealW wide(kp::Real v) { // число на все дорожки одной командой (у цикла вставок по дорожке компилятор её не находил)
#if defined(__AVX2__)
    return RealW(_mm256_set1_ps(v));
#elif defined(__SSE__)
    return RealW(_mm_set1_ps(v));
#else
    RealW all = {};
    for (int lane = 0; lane < kWide; ++lane) all[lane] = v;
    return all;
#endif
}
KP_WIDE RealW pick(MaskW mask, RealW yes, RealW no) { return RealW((MaskW(yes) & mask) | (MaskW(no) & ~mask)); }
// Корень всех чисел регистра одной командой: IEEE 754 требует точно округлённого корня и от одиночной команды, и от широкой —
// ответ тот же, что у kp::sqrt по одному числу.
KP_WIDE RealW sqrtOf(RealW v) {
#if defined(__AVX2__)
    return RealW(_mm256_sqrt_ps(__m256(v))); // kWide = 8
#elif defined(__SSE__)
    return RealW(_mm_sqrt_ps(__m128(v)));    // kWide = 4
#else
    RealW root = {};
    for (int lane = 0; lane < kWide; ++lane) root[lane] = kp::sqrt(v[lane]);
    return root;
#endif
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

// Пачка до kWide пар одного цвета без общих тел.
struct PairsW {
    int slot[kWide], n, points;                // места пар дорожек, их число и наибольшее число точек у пар; дорожки сверх n
                                               // повторяют первую пару
    int rest[kWide], restCount;                // пачка пар групп (alone): пары групп без пачки — без точек или без тел с массой
    bool alone;                                // пачка пар групп: решает их от общих скоростей и пишет приращения (solveAlone)
    kp::gpu::SolverState *a[kWide], *b[kWide]; // тела дорожек
    unsigned writesB, bouncy;                  // по биту на дорожку: телу B решатель пишет скорость; у пары есть отскок
    // Постоянное за кадр: пара, массы её тел и то, что из них выводится (tangents, frictionOf).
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

// Записи тел дорожек — в регистры и обратно перестановкой, как b3GatherBodies и b3ScatterBodies у Box3D: восемь чисел записи
// подряд читаются одной командой, перестановки раскладывают их по регистрам — вместо вставки чисел по одному. Запись тела
// (SolverState): скорость и вращение — числа 0–5, сдвиг и поворот — 6–12.
static_assert(sizeof(kp::gpu::SolverState) == 20 * sizeof(float) && offsetof(kp::gpu::SolverState, spin) == 12 && offsetof(kp::gpu::SolverState, shift) == 24 &&
                  offsetof(kp::gpu::SolverState, turn) == 36, "запись тела: скорость, вращение, сдвиг, поворот подряд");

// Числа from … from + 7 записей тел дорожек: rows[k][lane] — число from + k тела дорожки lane.
KP_WIDE void gatherRows(kp::gpu::SolverState* const* bodies, int from, RealW rows[8]) {
#if defined(__AVX2__)
    __m256 r[8];
    for (int i = 0; i < 8; ++i) r[i] = _mm256_loadu_ps(reinterpret_cast<const float*>(bodies[i]) + from);
    transpose(r);
    for (int k = 0; k < 8; ++k) rows[k] = RealW(r[k]);
#elif defined(__SSE__)
    __m128 low[4], high[4];
    for (int i = 0; i < 4; ++i) {
        const float* at = reinterpret_cast<const float*>(bodies[i]) + from;
        low[i] = _mm_loadu_ps(at), high[i] = _mm_loadu_ps(at + 4);
    }
    _MM_TRANSPOSE4_PS(low[0], low[1], low[2], low[3]);
    _MM_TRANSPOSE4_PS(high[0], high[1], high[2], high[3]);
    for (int k = 0; k < 4; ++k) rows[k] = RealW(low[k]), rows[k + 4] = RealW(high[k]);
#else
    for (int k = 0; k < 8; ++k)
        for (int lane = 0; lane < kWide; ++lane) rows[k][lane] = reinterpret_cast<const float*>(bodies[lane])[from + k];
#endif
}

// Скорость и вращение (числа 0–5) — телам дорожек, где бит lanes стоит; сдвиг тела не трогается.
KP_WIDE void scatterMotion(kp::gpu::SolverState* const* bodies, const VectorW& velocity, const VectorW& spin, unsigned lanes) {
#if defined(__AVX2__)
    __m256 r[8] = {__m256(velocity.x), __m256(velocity.y), __m256(velocity.z), __m256(spin.x), __m256(spin.y), __m256(spin.z), _mm256_setzero_ps(), _mm256_setzero_ps()};
    transpose(r);
    const __m256i six = _mm256_setr_epi32(-1, -1, -1, -1, -1, -1, 0, 0);
    for (int i = 0; i < 8; ++i)
        if (lanes >> i & 1) _mm256_maskstore_ps(reinterpret_cast<float*>(bodies[i]), six, r[i]);
#elif defined(__SSE__)
    __m128 low[4] = {__m128(velocity.x), __m128(velocity.y), __m128(velocity.z), __m128(spin.x)}, high[4] = {__m128(spin.y), __m128(spin.z), _mm_setzero_ps(), _mm_setzero_ps()};
    _MM_TRANSPOSE4_PS(low[0], low[1], low[2], low[3]);
    _MM_TRANSPOSE4_PS(high[0], high[1], high[2], high[3]);
    for (int i = 0; i < 4; ++i)
        if (lanes >> i & 1) {
            float* at = reinterpret_cast<float*>(bodies[i]);
            _mm_storeu_ps(at, low[i]), _mm_storel_pi(reinterpret_cast<__m64*>(at + 4), high[i]);
        }
#else
    for (int lane = 0; lane < kWide; ++lane)
        if (lanes >> lane & 1) bodies[lane]->velocity = take(velocity, lane), bodies[lane]->spin = take(spin, lane);
#endif
}

// Скорости тел пачки: читаются перед фазой и пишутся после неё — между фазами их меняют пачки других цветов.
struct MotionW {
    VectorW velocity, spin;
};
struct MotionsW {
    MotionW a, b;
};
KP_WIDE MotionsW motionsOf(const PairsW& w) {
    RealW a[8], b[8];
    gatherRows(w.a, 0, a), gatherRows(w.b, 0, b);
    return {{{a[0], a[1], a[2]}, {a[3], a[4], a[5]}}, {{b[0], b[1], b[2]}, {b[3], b[4], b[5]}}};
}
KP_WIDE void keepMotions(const PairsW& w, const MotionsW& m) {
    const unsigned all = (1u << w.n) - 1;
    scatterMotion(w.a, m.a.velocity, m.a.spin, all), scatterMotion(w.b, m.b.velocity, m.b.spin, w.writesB & all);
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
    for (int q = 0; q < w.points; ++q) {
        const SolverPoint point = q < p.count ? p.points[q] : SolverPoint{};
        put(w.anchorA[q], lane, point.anchorA), put(w.anchorB[q], lane, point.anchorB);
        w.baseSeparation[q][lane] = point.baseSeparation, w.normalImpulse[q][lane] = point.normalImpulse;
    }
}

// Что выводится из пары и не меняется за кадр: касательные (tangentOf) — тёплому старту и трению, плечи кручения точек и
// массы трения (rub) — расслаблению.
KP_WIDE void tangents(PairsW& w) { w.tangent = tangentOf(w.normal), w.tangent2 = w.tangent.cross(w.normal); }
KP_WIDE void frictionOf(PairsW& w) {
    for (int q = 0; q < w.points; ++q) w.lever[q] = (w.anchorA[q] - w.centerA).length();
    w.frictionMass = frictionMassOf(w);
}

// Плечи точки по позам тел (armsOf) и расхождение d точек B и A с начала кадра (separationOf): shift — сдвиг B против A.
struct PlacedW {
    ArmsW arms;
    VectorW d;
};
KP_WIDE PlacedW placed(VectorW shift, const QuaternionW& turnA, const QuaternionW& turnB, VectorW anchorA, VectorW anchorB) {
    const VectorW ra = turnA.rotate(anchorA), rb = turnB.rotate(anchorB);
    const VectorW d = shift + (rb - ra), apart = wide(kp::Real(0.5)) * (d - (anchorB - anchorA)), both = apart + apart, none{};
    const MaskW roundA = turnA.w == wide(-1), roundB = turnB.w == wide(-1), onlyA = roundA & ~roundB, onlyB = roundB & ~roundA; // isRoundTurn
    return {{ra + pick(onlyA, none, pick(onlyB, both, apart)), rb - pick(onlyB, none, pick(onlyA, both, apart))}, d};
}

// Плечи, зазоры и массы вдоль нормали точек пачки и плечи центра трения — по позам тел: в начале кадра и после каждого сдвига
// тел. Фазы между сдвигами берут готовое: поза тела меняется только в integratePosition.
KP_WIDE void place(PairsW& w) {
    RealW a[8], b[8]; // сдвиг (6–8) и поворот w, x, y, z (9–12) записей тел
    gatherRows(w.a, 6, a), gatherRows(w.b, 6, b);
    const VectorW shiftA{a[0], a[1], a[2]}, shiftB{b[0], b[1], b[2]};
    const QuaternionW turnA{a[3], a[4], a[5], a[6]}, turnB{b[3], b[4], b[5], b[6]};
    const VectorW shift = shiftB - shiftA;
    for (int q = 0; q < w.points; ++q) {
        const PlacedW at = placed(shift, turnA, turnB, w.anchorA[q], w.anchorB[q]);
        w.arms[q] = at.arms, w.separation[q] = w.normal.dot(at.d) + w.baseSeparation[q], w.normalMass[q] = massAlong(w, at.arms, w.normal);
    }
    w.center = placed(shift, turnA, turnB, w.centerA, w.centerB).arms;
}

// Тёплый старт — как warmStart.
KP_WIDE void warmStart(const PairsW& w, MotionsW& m) {
    RealW total = wide(0);
    VectorW momentA{total, total, total}, momentB = momentA;
    for (int q = 0; q < w.points; ++q) {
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
    for (int q = 0; q < w.points; ++q) {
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
    for (int q = 0; q < w.points; ++q) {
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
    for (int q = 0; q < w.points; ++q) {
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
        for (int q = 0; q < w.count[lane]; ++q) island.cold(w.slot[lane])->points[q].totalNormalImpulse += w.normalImpulse[q][lane];
    }
}

// Импульсы пачки — в записи её пар (keepImpulses у solvePair).
template <class Island>
KP_WIDE void keepImpulses(const Island& island, const PairsW& w) {
    if (w.alone) return; // импульсы пар групп записи держат сами: их правит cubeSumGroups
    for (int lane = 0; lane < w.n; ++lane) {
        SolverPair& p = island.pair(w.slot[lane]);
        for (int q = 0; q < p.count; ++q) p.points[q].normalImpulse = w.normalImpulse[q][lane];
        p.frictionImpulse[0] = w.frictionImpulse[0][lane], p.frictionImpulse[1] = w.frictionImpulse[1][lane], p.twistImpulse = w.twistImpulse[lane];
    }
}

// Делят ли пары цвета тело, которому решатель пишет скорость (у общей раскраски группа пар одной пары тел — в одном цвете): тогда
// порядок пар в цвете важен, и они решаются по одной, по местам. Номера тел пачки островов — местные, меньше 128.
static_assert(kIslandBodies <= 128, "занятые тела цвета — двумя словами по 64 бита");
template <class Island, class Bodies>
bool sharedBodies(const Island& island, const Bodies& bodies, int first, int n) {
    unsigned long long taken[2] = {0, 0};
    const auto claim = [&](int body) {
        const unsigned long long bit = 1ull << (body & 63);
        const bool seen = (taken[body >> 6] & bit) != 0;
        taken[body >> 6] |= bit;
        return seen;
    };
    for (int i = first; i < first + n; ++i) {
        const SolverPair& p = island.pair(i);
        if (claim(p.a) || (p.b < bodies.massive && claim(p.b))) return true;
    }
    return false;
}

// Пачка из m пар по местам slots, у которых не больше points точек: постоянное за кадр и импульсы.
template <class Island, class Bodies>
KP_WIDE void loadPack(PairsW& w, const Island& island, const Bodies& bodies, const SolverStep& step, const int* slots, int m, int points) {
    w.n = m, w.points = points, w.writesB = w.bouncy = 0, w.alone = false, w.restCount = 0;
    for (int lane = 0; lane < kWide; ++lane) w.slot[lane] = slots[lane < m ? lane : 0], loadLane(w, lane, island.pair(w.slot[lane]), bodies, step);
    w.bouncy &= (1u << m) - 1;
}

// Пачка (pack ≥ 0) или одна пара на месте slot.
struct Run {
    int pack, slot;
};

// Раскладка пар острова: в каждом цвете пары с одинаковым числом точек — пачками по kWide (пачка считает только свои точки);
// остаток меньше kNarrow пар и цвет, где пары делят тело, — по одной. Порядок пар внутри цвета ответа не меняет: у них нет общих
// тел. Пара без точек и пара двух тел без массы пропускаются — solvePair их не меняет.
template <class Island, class Bodies>
int packPairs(const Island& island, const Bodies& bodies, const IslandColors& colors, const SolverStep& step, Run* runs, PairsW* packs) {
    int count = 0, made = 0;
    for (int r = 0; r < colors.count; ++r) {
        const int first = colors.edge[r], n = colors.edge[r + 1] - first;
        if (sharedBodies(island, bodies, first, n)) {
            for (int i = first; i < first + n; ++i) runs[count++] = {-1, i};
            continue;
        }
        int bucket[kSolverPoints + 1][kIslandPairs], size[kSolverPoints + 1] = {};
        for (int i = first; i < first + n; ++i) {
            const SolverPair& p = island.pair(i);
            if (bodies[p.a].inverseMass != 0 || bodies[p.b].inverseMass != 0) bucket[p.count][size[p.count]++] = i;
        }
        for (int points = 1; points <= kSolverPoints; ++points)
            for (int k = 0; k < size[points]; k += kWide) {
                const int m = packLength(size[points] - k);
                if (m < kNarrow)
                    for (int j = k; j < k + m; ++j) runs[count++] = {-1, bucket[points][j]};
                else {
                    PairsW& w = packs[made];
                    runs[count++] = {made++, -1}, loadPack(w, island, bodies, step, bucket[points] + k, m, points);
                    tangents(w), frictionOf(w);
                }
            }
    }
    return count;
}

// Фаза решателя (0 — тёплый старт, 1 — толкание, 2 — расслабление) пачки: скорости тел — в регистры, фаза, скорости — назад.
template <class Island>
KP_WIDE void solvePack(const Island& island, PairsW& w, int phase, const SolverStep& step) {
    MotionsW m = motionsOf(w);
    if (phase == 0) warmStart(w, m);
    else if (phase == 1) push(w, m, step);
    else relax(w, m, step.inverseH), noteCompression(island, w);
    keepMotions(w, m);
}

// Фаза решателя для пачки или одной пары.
template <class Island, class Bodies>
KP_WIDE void solveRun(const Island& island, const Bodies& bodies, const Run& run, PairsW* packs, int phase, const SolverStep& step) {
    if (run.pack < 0) solvePair(bodies, island.pair(run.slot), island.cold(run.slot), phase, step);
    else solvePack(island, packs[run.pack], phase, step);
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
        eachBody(island, [&](int body) { integratePosition(bodies[body], k.h, island.pose(body)); });
        placeAll();
        if (k.relax) solve(2);
    }
    for (int i = 0; i < count; ++i)
        if (runs[i].pack >= 0) keepImpulses(island, packs[runs[i].pack]);
    for (int r = 0; r < k.restitutionIterations; ++r) islandPhase(island, colors, 3, k.step);
}

// Пары по местам в памяти карты — проход по цвету большого острова.
struct MapSlots {
    SolverPair* colored;
    PairExtra* extra;
    SolverPair& pair(int i) const { return colored[i]; }
    PairExtra* cold(int i) const { return extra + i; }
};

// Пачки больших островов (CubeWide): массив пачек в памяти, выровненный под регистр; у процессора память выделяет calloc (16 байт).
constexpr size_t kPackAlignment = 64;
KP_WIDE PairsW* packsOf(void* raw) {
    return reinterpret_cast<PairsW*>((reinterpret_cast<std::uintptr_t>(raw) + kPackAlignment - 1) & ~std::uintptr_t(kPackAlignment - 1));
}

// Пачки w куска мест [first, first + n) цвета большого острова (n ≤ kWideChunk · kWide) на весь кадр. Дорожки — одиночные пары с
// точками (chain = 1, не малых островов, хоть одно тело с массой), по убыванию числа точек: пачка считает столько точек, сколько
// у её первой пары, — как packPairs у малых островов. Порядок пар внутри цвета ответа не меняет: у них нет общих тел. Меньше
// kNarrow пар — пачки нет (points = 0), они решаются по одной.
template <class Bodies>
void preparePacks(PairsW* w, PairsW* alone, const Bodies& bodies, const MapSlots& slots, const int* inIsland, const int* chain, int first, int n, const SolverStep& step) {
    constexpr int kSpan = kp::gpu::kWideChunk * kWide;
    int bucket[2][kSolverPoints + 1][kSpan], size[2][kSolverPoints + 1] = {}, sorted[2][kSpan], m[2] = {}, rest[kSpan], restCount = 0;
    for (int s = first; s < first + n; ++s) {
        const SolverPair& p = slots.pair(s);
        if (inIsland[s]) continue;
        const int kind = chain[s] == 1 ? 0 : 1;
        if (p.count > 0 && (bodies[p.a].inverseMass != 0 || bodies[p.b].inverseMass != 0)) bucket[kind][p.count][size[kind][p.count]++] = s;
        else if (kind == 1) rest[restCount++] = s;
    }
    for (int kind = 0; kind < 2; ++kind)
        for (int points = kSolverPoints; points > 0; --points)
            for (int k = 0; k < size[kind][points]; ++k) sorted[kind][m[kind]++] = bucket[kind][points][k];
    for (int t = 0, from = 0; t * kWide < n; ++t, from += kWide) {
        const int lanes = from < m[0] ? packLength(m[0] - from) : 0;
        w[t].alone = false, w[t].restCount = 0;
        if (lanes < kNarrow) {
            w[t].n = lanes, w[t].points = 0;
            for (int k = 0; k < lanes; ++k) w[t].slot[k] = sorted[0][from + k];
        } else loadPack(w[t], slots, bodies, step, sorted[0] + from, lanes, slots.pair(sorted[0][from]).count), tangents(w[t]), frictionOf(w[t]);
        // Пары групп решаются от общих скоростей и в тела не пишут: пачка берёт любое их число, хоть одну.
        PairsW& g = alone[t];
        const int own = from < m[1] ? packLength(m[1] - from) : 0;
        if (own == 0) g.n = 0, g.points = 0;
        else loadPack(g, slots, bodies, step, sorted[1] + from, own, slots.pair(sorted[1][from]).count), tangents(g), frictionOf(g);
        g.alone = true, g.restCount = from < restCount ? packLength(restCount - from) : 0;
        for (int k = 0; k < g.restCount; ++k) g.rest[k] = rest[from + k];
    }
}

// Импульсы пачки пар групп — из записей пар перед каждой фазой: между фазами их правит cubeSumGroups (loadLane).
KP_WIDE void loadImpulses(const MapSlots& slots, PairsW& w) {
    for (int lane = 0; lane < kWide; ++lane) {
        const SolverPair& p = slots.pair(w.slot[lane]);
        for (int q = 0; q < w.points; ++q) w.normalImpulse[q][lane] = q < p.count ? p.points[q].normalImpulse : SolverPoint{}.normalImpulse;
        w.frictionImpulse[0][lane] = p.frictionImpulse[0], w.frictionImpulse[1][lane] = p.frictionImpulse[1], w.twistImpulse[lane] = p.twistImpulse;
    }
}

// Фаза (0–2) пачки пар групп — как solveAlone у каждой: от общих скоростей тел, тела не трогаются; приращения скоростей и
// импульсов — в change, импульсы (кроме тёплого старта) — в записи пар.
KP_WIDE void solveAlonePack(const MapSlots& slots, PairsW& w, PairChange* change, int phase, const SolverStep& step) {
    loadImpulses(slots, w);
    RealW normal[kSolverPoints], friction[2] = {w.frictionImpulse[0], w.frictionImpulse[1]}, twist = w.twistImpulse;
    for (int q = 0; q < w.points; ++q) normal[q] = w.normalImpulse[q];
    MotionsW m = motionsOf(w);
    const MotionsW start = m;
    if (phase == 0) warmStart(w, m);
    else if (phase == 1) push(w, m, step);
    else relax(w, m, step.inverseH), noteCompression(slots, w);
    const auto diff = [](const VectorW& to, const VectorW& from, int lane) { return kp::Vector3{to.x[lane] - from.x[lane], to.y[lane] - from.y[lane], to.z[lane] - from.z[lane]}; };
    for (int lane = 0; lane < w.n; ++lane) {
        PairChange& c = change[w.slot[lane]];
        SolverPair& p = slots.pair(w.slot[lane]);
        for (int q = 0; q < kSolverPoints; ++q) c.normal[q] = q < p.count ? w.normalImpulse[q][lane] - normal[q][lane] : kp::Real(0);
        c.friction[0] = w.frictionImpulse[0][lane] - friction[0][lane], c.friction[1] = w.frictionImpulse[1][lane] - friction[1][lane];
        c.twist = w.twistImpulse[lane] - twist[lane];
        c.velocityA = diff(m.a.velocity, start.a.velocity, lane), c.spinA = diff(m.a.spin, start.a.spin, lane);
        c.velocityB = diff(m.b.velocity, start.b.velocity, lane), c.spinB = diff(m.b.spin, start.b.spin, lane);
        if (phase == 0) continue;
        for (int q = 0; q < p.count; ++q) p.points[q].normalImpulse = w.normalImpulse[q][lane];
        p.frictionImpulse[0] = w.frictionImpulse[0][lane], p.frictionImpulse[1] = w.frictionImpulse[1][lane], p.twistImpulse = w.twistImpulse[lane];
    }
}

// Фаза (0–2) куска цвета большого острова: пачка пар групп (chain > 1, alone) — разом от общих скоростей (solveAlonePack), её
// пары без пачки — по одной (solveAlone); пачка пар — разом, пары без пачки — по одной (solvePair). Пары малых островов
// (inIsland) решает их ядро. Пары групп одного цвета делят тела только внутри группы и в тела не пишут: порядок им не важен.
template <class Bodies>
void solveBigPack(PairsW& w, PairsW& alone, const Bodies& bodies, const MapSlots& slots, PairChange* change, int phase, const SolverStep& step) {
    for (int k = 0; k < alone.restCount; ++k) solveAlone(bodies, slots.pair(alone.rest[k]), slots.cold(alone.rest[k]), phase, step, change[alone.rest[k]]);
    if (alone.n > 0) solveAlonePack(slots, alone, change, phase, step);
    if (w.points > 0) return solvePack(slots, w, phase, step);
    for (int k = 0; k < w.n; ++k) solvePair(bodies, slots.pair(w.slot[k]), slots.cold(w.slot[k]), phase, step);
}

#undef KP_WIDE
