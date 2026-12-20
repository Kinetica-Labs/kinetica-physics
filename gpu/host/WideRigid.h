// Жёсткое решение нормалей пачки малых островов на широких числах — только у процессора (KP_HOST_KERNELS): те же шаги, что у
// rigidNormals (CubeRigidNormals.h), над kWide парами разом. Дорожки пачки — соседние пары одного цвета: общих тел у них нет, и
// отклик на направление пишется телам всех дорожек сразу. Плечи, сближение и след матрицы считаются здесь же на широких числах
// (те же формулы, что у rigidArms и rigidScale), приращения скоростей тел лежат записями по восемь чисел и читаются
// перестановкой, как скорости в WidePairs.h. Суммы шагов — в порядке карты, где нить ведёт пару: точки пары с
// нуля, затем пары по порядку (addPoints) — ответ бит в бит как у rigidNormals на карте. Включается в CubeIslandSolver.cu после WidePairs.h внутри его безымянного пространства имён.

#define KP_WIDE __attribute__((always_inline)) inline

struct RigidPackW {
    int first, n;                                      // первая пара дорожек (по порядку острова) и число дорожек; лишние
                                                       // дорожки повторяют первую пару
    int bodyA[kWide], bodyB[kWide];                    // номера тел в острове; у неподвижного — запись за подвижными
    kp::gpu::SolverState *a[kWide], *b[kWide];
    unsigned writesB;                                  // по биту на дорожку: тело B подвижно
    MaskW count;
    VectorW normal;
    RealW inverseMassA, inverseMassB;
    InertiaW inertiaA, inertiaB;
    ArmsW arms[kSolverPoints];
    RealW bias[kSolverPoints], impulse[kSolverPoints]; // сближение до касания; импульс точки (x)
    RealW gradient[kSolverPoints], direction[kSolverPoints], response[kSolverPoints];
};

struct RigidPacksW {
    RigidPackW pack[kIslandPairs];
    int packs;
    alignas(32) kp::Real delta[kIslandBodies][8]; // приращения скорости (0–2) и вращения (3–5) тел — dv и dw острова
};

KP_WIDE MaskW pointIn(const RigidPackW& k, int q) { return k.count > (MaskW{} + q); }

// Приращения тел дорожек — в регистры перестановкой, и обратно — телам дорожек, где бит lanes стоит.
KP_WIDE MotionW deltaOf(const RigidPacksW& w, const int* body) {
    RealW rows[8];
#if defined(__AVX2__)
    __m256 r[8];
    for (int i = 0; i < 8; ++i) r[i] = _mm256_loadu_ps(w.delta[body[i]]);
    transpose(r);
    for (int k = 0; k < 8; ++k) rows[k] = RealW(r[k]);
#else
    for (int k = 0; k < 6; ++k)
        for (int lane = 0; lane < kWide; ++lane) rows[k][lane] = w.delta[body[lane]][k];
#endif
    return {{rows[0], rows[1], rows[2]}, {rows[3], rows[4], rows[5]}};
}
KP_WIDE void keepDelta(RigidPacksW& w, const int* body, const MotionW& m, unsigned lanes) {
#if defined(__AVX2__)
    __m256 r[8] = {__m256(m.velocity.x), __m256(m.velocity.y), __m256(m.velocity.z), __m256(m.spin.x), __m256(m.spin.y), __m256(m.spin.z), _mm256_setzero_ps(), _mm256_setzero_ps()};
    transpose(r);
    for (int i = 0; i < 8; ++i)
        if (lanes >> i & 1) _mm256_storeu_ps(w.delta[body[i]], r[i]);
#else
    for (int lane = 0; lane < kWide; ++lane)
        if (lanes >> lane & 1) {
            const kp::Vector3 v = take(m.velocity, lane), s = take(m.spin, lane);
            kp::Real* row = w.delta[body[lane]];
            row[0] = v.x, row[1] = v.y, row[2] = v.z, row[3] = s.x, row[4] = s.y, row[5] = s.z;
        }
#endif
}

// Суммы точек пачки — в порядке карты, где нить ведёт одну пару (в пачке островов пар не больше 32): точки пары — с нуля на широких
// числах, затем пары по порядку — к sums. У точек сверх счёта пары в terms нули: +0 сумму не меняет (сумма с нуля отрицательным
// нулём не бывает).
template <int N>
KP_WIDE void addPoints(const RigidPackW& k, const RealW (&terms)[N][kSolverPoints], kp::Real* sums) {
    for (int s = 0; s < N; ++s) {
        RealW pair = wide(0);
        for (int q = 0; q < kSolverPoints; ++q) pair = pair + terms[s][q];
        for (int lane = 0; lane < k.n; ++lane) sums[s] += pair[lane];
    }
}

// Пары острова — в пачки по цветам: постоянное на подшаге, плечи и сближение (rigidArms) и след A (rigidScale) — в colors.sum.
KP_WIDE void loadRigid(RigidPacksW& w, const SharedIsland& island, IslandColors& colors, const SolverStep& step) {
    const auto bodies = island.bodies();
    LaneSums sums(1); // след, точек: пары по порядку — в одну строку (addPoints)
    w.packs = 0;
    for (int r = 0; r < colors.count; ++r)
        for (int first = colors.edge[r]; first < colors.edge[r + 1]; first += kWide) {
            RigidPackW& k = w.pack[w.packs++];
            k.first = first, k.n = packLength(colors.edge[r + 1] - first), k.writesB = 0;
            VectorW anchorA[kSolverPoints], anchorB[kSolverPoints];
            RealW base[kSolverPoints];
            for (int lane = 0; lane < kWide; ++lane) {
                const SolverPair& p = island.pair(first + (lane < k.n ? lane : 0));
                kp::gpu::SolverState &a = bodies[p.a], &b = bodies[p.b];
                k.a[lane] = &a, k.b[lane] = &b, k.bodyA[lane] = p.a, k.bodyB[lane] = p.b, k.count[lane] = p.count;
                k.writesB |= unsigned(lane < k.n && p.b < bodies.dynamic) << lane;
                put(k.normal, lane, p.normal), put(k.inertiaA, lane, a.inverseInertia), put(k.inertiaB, lane, b.inverseInertia);
                k.inverseMassA[lane] = a.inverseMass, k.inverseMassB[lane] = b.inverseMass;
                for (int q = 0; q < kSolverPoints; ++q) {
                    const bool real = q < p.count;
                    put(anchorA[q], lane, real ? p.points[q].anchorA : kp::Vector3{}), put(anchorB[q], lane, real ? p.points[q].anchorB : kp::Vector3{});
                    base[q][lane] = real ? p.points[q].baseSeparation : kp::Real(0), k.impulse[q][lane] = real ? p.points[q].normalImpulse : kp::Real(0);
                }
            }
            RealW a[8], b[8]; // сдвиг (6–8) и поворот w, x, y, z (9–12) записей тел
            gatherRows(k.a, 6, a), gatherRows(k.b, 6, b);
            const QuaternionW turnA{a[3], a[4], a[5], a[6]}, turnB{b[3], b[4], b[5], b[6]};
            const VectorW shift = VectorW{b[0], b[1], b[2]} - VectorW{a[0], a[1], a[2]};
            RealW inverse[kSolverPoints];
            for (int q = 0; q < kSolverPoints; ++q) {
                const PlacedW at = placed(shift, turnA, turnB, anchorA[q], anchorB[q]);
                const RealW separation = k.normal.dot(at.d) + base[q];
                const VectorW ra = at.arms.a.cross(k.normal), rb = at.arms.b.cross(k.normal);
                const RealW stiff = k.inverseMassA + k.inverseMassB + ra.dot(k.inertiaA.times(ra)) + rb.dot(k.inertiaB.times(rb));
                const RealW mass = pick(stiff > wide(0), wide(1) / stiff, wide(0));
                k.arms[q] = at.arms, k.bias[q] = pick(separation > wide(0), separation * wide(step.inverseH), wide(0));
                inverse[q] = pick(mass > wide(0), wide(1) / mass, wide(0));
                k.gradient[q] = wide(0), k.direction[q] = wide(0), k.response[q] = wide(0);
            }
            RealW terms[2][kSolverPoints];
            for (int q = 0; q < kSolverPoints; ++q) terms[0][q] = pick(pointIn(k, q), inverse[q], wide(0)), terms[1][q] = pick(pointIn(k, q), wide(1), wide(0));
            addPoints(k, terms, sums.of(0));
        }
    combine(colors, sums, kp::Real(1e30));
}

KP_WIDE void keepRigid(const RigidPacksW& w, const SharedIsland& island) {
    for (int j = 0; j < w.packs; ++j)
        for (int lane = 0; lane < w.pack[j].n; ++lane) {
            SolverPair& p = island.pair(w.pack[j].first + lane);
            for (int q = 0; q < p.count; ++q) p.points[q].normalImpulse = w.pack[j].impulse[q][lane];
        }
}

// rigidGradient: скорость точки вдоль нормали плюс сближение.
KP_WIDE void gradientW(RigidPacksW& w) {
    for (int j = 0; j < w.packs; ++j) {
        RigidPackW& k = w.pack[j];
        RealW a[8], b[8];
        gatherRows(k.a, 0, a), gatherRows(k.b, 0, b);
        const MotionsW m{{{a[0], a[1], a[2]}, {a[3], a[4], a[5]}}, {{b[0], b[1], b[2]}, {b[3], b[4], b[5]}}};
        for (int q = 0; q < kSolverPoints; ++q) k.gradient[q] = pick(pointIn(k, q), velocityAt(m, k.arms[q]).dot(k.normal) + k.bias[q], wide(0));
    }
}

// rigidResponse: импульсы направления на тела по цветам, затем скорости в точках. Запись неподвижного тела остаётся нулём.
KP_WIDE void responseW(RigidPacksW& w, const SharedIsland& island) {
    for (int body = 0; body <= island.moving(); ++body)
        for (int k = 0; k < 8; ++k) w.delta[body][k] = 0;
    for (int j = 0; j < w.packs; ++j) {
        const RigidPackW& k = w.pack[j];
        MotionsW m{deltaOf(w, k.bodyA), deltaOf(w, k.bodyB)};
        for (int q = 0; q < kSolverPoints; ++q) {
            const MaskW on = pointIn(k, q);
            const VectorW P = k.direction[q] * k.normal;
            m.a.velocity = pick(on, m.a.velocity - k.inverseMassA * P, m.a.velocity), m.a.spin = pick(on, m.a.spin - k.inertiaA.times(k.arms[q].a.cross(P)), m.a.spin);
            m.b.velocity = pick(on, m.b.velocity + k.inverseMassB * P, m.b.velocity), m.b.spin = pick(on, m.b.spin + k.inertiaB.times(k.arms[q].b.cross(P)), m.b.spin);
        }
        keepDelta(w, k.bodyA, m.a, (1u << k.n) - 1), keepDelta(w, k.bodyB, m.b, k.writesB);
    }
    for (int j = 0; j < w.packs; ++j) {
        RigidPackW& k = w.pack[j];
        const MotionsW m{deltaOf(w, k.bodyA), deltaOf(w, k.bodyB)};
        for (int q = 0; q < kSolverPoints; ++q) {
            const ArmsW& r = k.arms[q];
            k.response[q] = pick(pointIn(k, q), k.normal.dot(m.b.velocity + m.b.spin.cross(r.b) - m.a.velocity - m.a.spin.cross(r.a)), wide(0));
        }
    }
}

// rigidAdvance: скорости тел −= alpha · отклик, импульсы −= alpha · направление, не ниже нуля.
KP_WIDE void advanceW(RigidPacksW& w, const SharedIsland& island, kp::Real alpha) {
    const auto bodies = island.bodies();
    for (int body = 0; body < island.moving(); ++body) {
        const kp::Real* d = w.delta[body];
        bodies[body].velocity -= alpha * kp::Vector3{d[0], d[1], d[2]}, bodies[body].spin -= alpha * kp::Vector3{d[3], d[4], d[5]};
    }
    for (int j = 0; j < w.packs; ++j) {
        RigidPackW& k = w.pack[j];
        for (int q = 0; q < kSolverPoints; ++q) {
            const RealW x = k.impulse[q] - wide(alpha) * k.direction[q];
            k.impulse[q] = pick(pointIn(k, q), pick(x > wide(0), x, wide(0)), k.impulse[q]);
        }
    }
}

KP_WIDE kp::Real leastOf(RealW v) {
    kp::Real least = v[0];
    for (int lane = 1; lane < kWide; ++lane) least = v[lane] < least ? v[lane] : least;
    return least;
}

// rigidSplit: суммы разбиения градиента.
KP_WIDE void splitW(const RigidPacksW& w, IslandColors& colors, kp::Real expand, bool conjugate) {
    LaneSums sums(1); // пары по порядку — в одну строку (addPoints): Σ β², Σ φ̃ φ, Σ (φ + β)², Σ φ · отклик
    for (int j = 0; j < w.packs; ++j) {
        const RigidPackW& k = w.pack[j];
        RealW terms[4][kSolverPoints];
        for (int q = 0; q < kSolverPoints; ++q) {
            const MaskW on = pointIn(k, q), pressed = k.impulse[q] > wide(0);
            const RealW x = k.impulse[q], g = k.gradient[q];
            const RealW phi = pick(pressed, g, wide(0)), beta = pick(pressed, wide(0), pick(g < wide(0), g, wide(0)));
            const RealW reduced = pick(pressed & (x < wide(expand) * phi), x / wide(expand), phi);
            terms[0][q] = pick(on, beta * beta, wide(0)), terms[1][q] = pick(on, reduced * phi, wide(0));
            terms[2][q] = pick(on, (phi + beta) * (phi + beta), wide(0)), terms[3][q] = pick(on, conjugate ? phi * k.response[q] : wide(0), wide(0));
        }
        addPoints(k, terms, sums.of(0));
    }
    combine(colors, sums, kp::Real(1e30));
}

// rigidDirection.
KP_WIDE void directionW(RigidPacksW& w, bool proportional, kp::Real gamma) {
    for (int j = 0; j < w.packs; ++j) {
        RigidPackW& k = w.pack[j];
        for (int q = 0; q < kSolverPoints; ++q) {
            const RealW x = k.impulse[q], g = k.gradient[q], carried = gamma != 0 ? wide(gamma) * k.direction[q] : wide(0);
            const MaskW pressed = x > wide(0);
            const RealW d = proportional ? pick(pressed, g, wide(0)) - carried : pick(pressed, wide(0), pick(g < wide(0), g, wide(0)));
            k.direction[q] = pick(pointIn(k, q), d, wide(0));
        }
    }
}

// rigidSlope: наклон, кривизна, длина и наибольший шаг (наименьшее от порядка не зависит — по дорожкам разом).
KP_WIDE void slopeW(const RigidPacksW& w, IslandColors& colors) {
    LaneSums sums(1); // пары по порядку — в одну строку (addPoints): наклон, кривизна, длина
    RealW reach = wide(kp::Real(1e30));
    for (int j = 0; j < w.packs; ++j) {
        const RigidPackW& k = w.pack[j];
        const MaskW real = (MaskW{} + (k.n - 1)) >= MaskW{0, 1, 2, 3
#if defined(__AVX2__)
                                                           , 4, 5, 6, 7
#endif
                                                       };
        RealW terms[3][kSolverPoints];
        for (int q = 0; q < kSolverPoints; ++q) {
            const MaskW on = pointIn(k, q);
            const RealW d = k.direction[q], ratio = k.impulse[q] / d;
            terms[0][q] = pick(on, k.gradient[q] * d, wide(0)), terms[1][q] = pick(on, d * k.response[q], wide(0)), terms[2][q] = pick(on, d * d, wide(0));
            const MaskW bounds = on & real & (d > wide(0)) & (ratio < reach);
            reach = pick(bounds, ratio, reach);
        }
        addPoints(k, terms, sums.of(0));
    }
    combine(colors, sums, leastOf(reach));
}

// rigidExpand: расширение набора проекцией x ← max(x − expand g, 0).
KP_WIDE void expandW(RigidPacksW& w, const SharedIsland& island, kp::Real expand) {
    gradientW(w);
    for (int j = 0; j < w.packs; ++j) {
        RigidPackW& k = w.pack[j];
        for (int q = 0; q < kSolverPoints; ++q) {
            const RealW x = k.impulse[q], next = x - wide(expand) * pick(x > wide(0), k.gradient[q], wide(0));
            k.direction[q] = x - pick(next > wide(0), next, wide(0));
        }
    }
    responseW(w, island);
    advanceW(w, island, 1);
}

// rigidNormals пачки малых островов.
void rigidNormalsWide(const SharedIsland& island, IslandColors& colors, const SolverStep& step, int turns) {
    static thread_local RigidPacksW packs;
    RigidPacksW& w = packs;
    loadRigid(w, island, colors, step);
    const kp::Real trace = colors.sum[0], points = colors.sum[1], expand = trace > 0 ? 1 / trace : kp::Real(0);
    kp::Real curvature = 1;
    bool conjugate = false;
    for (int turn = 0; turn < turns; ++turn) {
        gradientW(w);
        splitW(w, colors, expand, conjugate);
        if (turn >= kRigidLeast && !(colors.sum[2] > kRigidResidual * kRigidResidual * points)) break;
        const bool proportional = colors.sum[0] <= colors.sum[1];
        directionW(w, proportional, conjugate && proportional ? colors.sum[3] / curvature : kp::Real(0));
        responseW(w, island);
        slopeW(w, colors);
        curvature = colors.sum[1];
        if (!(curvature * points > kp::Real(1e-6) * trace * colors.sum[2])) break;
        const kp::Real alpha = colors.sum[0] / curvature, limit = colors.sum[4];
        conjugate = proportional && alpha <= limit;
        advanceW(w, island, !proportional || alpha <= limit ? alpha : limit);
        if (proportional && !conjugate) expandW(w, island, expand);
    }
    keepRigid(w, island);
}

#undef KP_WIDE
