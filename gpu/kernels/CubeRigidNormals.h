// Нормали острова одной жёсткой задачей (Т25): min ½ xᵀ A x + xᵀ b при x ≥ 0, x — импульсы точек, A = J M⁻¹ Jᵀ. Мягкий
// контакт — пружина: столбик выше предела складывается (раздел 3 отчёта gpu-contact-recycling), а обход пар передаёт опору по
// звену за проход. Здесь условия жёсткие и решаются разом: градиент A x + b — скорость точки вдоль нормали плюс сдвиг — берётся
// прямо из скоростей тел, произведение A d — импульсы d на тела и скорости в точках; матрица не строится. Метод — MPRGP
// (Dostál, Schöberl, 2005): шаги сопряжённых градиентов по давящим точкам, расширение набора проекцией, освобождение точек с
// тянущим импульсом. Условие жёсткой задачи — «точки не сближаются быстрее, чем до касания» — выполнимо всегда; выталкивание
// точек, уже вошедших в тело, — отдельным проходом после неё (pushOut): условия выталкивания у тел, вошедших друг в друга при
// ударе, бывают несовместны, и в жёсткой задаче импульсы росли бы без предела.
// Включается в CubeIslandSolver.cu внутри его безымянного пространства имён.

// Плечи точки q и её сближение до касания: у процессора — из строки пары (rigidArms), у карты — заново.
__device__ Arms armsAt(const PairBodies& s, const SolverPair& p, const kp::Real* row, int q) {
    if (!kKeepArms) return armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
    const kp::Real *a = row + kArmA + 3 * q, *b = row + kArmB + 3 * q;
    return {{a[0], a[1], a[2]}, {b[0], b[1], b[2]}};
}
__device__ kp::Real biasAt(const PairBodies& s, const SolverPair& p, const kp::Real* row, int q, kp::Real inverseH) {
    if (kKeepArms) return row[kBias + q];
    const kp::Real separation = separationOf(s, p, p.points[q]);
    return separation > 0 ? separation * inverseH : kp::Real(0);
}

// Постоянное на подшаге — в строку пары (только у процессора, kKeepArms): плечи точек и сближение до касания у точки с зазором.
template <class Island>
__device__ void rigidArms(const Island& island, const SolverStep& step) {
    if (!kKeepArms) return;
    const auto bodies = island.bodies();
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        kp::Real* row = island.row(i);
        for (int q = 0; q < p.count; ++q) {
            const kp::Real separation = separationOf(s, p, p.points[q]);
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
            kp::Real *a = row + kArmA + 3 * q, *b = row + kArmB + 3 * q;
            a[0] = r.a.x, a[1] = r.a.y, a[2] = r.a.z, b[0] = r.b.x, b[1] = r.b.y, b[2] = r.b.z;
            row[kBias + q] = separation > 0 ? separation * step.inverseH : kp::Real(0);
        }
    });
}

// Градиент точек пары: скорость вдоль нормали плюс сближение до касания у точки с зазором.
template <class Island>
__device__ void rigidGradient(const Island& island, const SolverStep& step) {
    const auto bodies = island.bodies();
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        kp::Real* row = island.row(i);
        for (int q = 0; q < kSolverPoints; ++q) {
            row[kGradient + q] = 0;
            if (q >= p.count) continue;
            const Arms r = armsAt(s, p, row, q);
            row[kGradient + q] = velocityAt(s, r.a, r.b).dot(p.normal) + biasAt(s, p, row, q, step.inverseH);
        }
    });
}

// Отклик на импульсы направления: приращения скоростей тел (dv, dw) и скорости в точках — A d.
template <class Island>
__device__ void rigidResponse(const Island& island, const IslandColors& colors) {
    const auto bodies = island.bodies();
    eachBody(island, [&](int body) { island.dv(body) = kp::Vector3{}, island.dw(body) = kp::Vector3{}; });
    eachColor(island, colors, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const bool free = p.b < bodies.dynamic;
        const kp::Real* row = island.row(i);
        kp::Vector3 va = island.dv(p.a), wa = island.dw(p.a), vb, wb;
        if (free) vb = island.dv(p.b), wb = island.dw(p.b);
        for (int q = 0; q < p.count; ++q) {
            const Arms r = armsAt(s, p, row, q);
            const kp::Vector3 P = row[kDirection + q] * p.normal;
            va -= s.a.inverseMass * P, wa -= s.a.inverseInertia.times(r.a.cross(P));
            vb += s.b.inverseMass * P, wb += s.b.inverseInertia.times(r.b.cross(P));
        }
        island.dv(p.a) = va, island.dw(p.a) = wa;
        if (free) island.dv(p.b) = vb, island.dw(p.b) = wb;
    });
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const bool free = p.b < bodies.dynamic;
        const kp::Vector3 va = island.dv(p.a), wa = island.dw(p.a), vb = free ? island.dv(p.b) : kp::Vector3{}, wb = free ? island.dw(p.b) : kp::Vector3{};
        kp::Real* row = island.row(i);
        for (int q = 0; q < kSolverPoints; ++q) {
            row[kResponse + q] = 0;
            if (q >= p.count) continue;
            const Arms r = armsAt(s, p, row, q);
            row[kResponse + q] = p.normal.dot(vb + wb.cross(r.b) - va - wa.cross(r.a));
        }
    });
}

// Шаг длины alpha: импульсы точек −= alpha · направление (не ниже нуля), скорости тел −= alpha · отклик.
template <class Island>
__device__ void rigidAdvance(const Island& island, kp::Real alpha) {
    const auto bodies = island.bodies();
    const int lane = blockLane();
    for (int k = lane; k < island.moving(); k += kLanes) {
        const int body = island.body(k);
        bodies[body].velocity -= alpha * island.dv(body), bodies[body].spin -= alpha * island.dw(body);
    }
    for (int i = lane; i < island.pairs(); i += kLanes) {
        SolverPair& p = island.pair(i);
        const kp::Real* row = island.row(i);
        for (int q = 0; q < p.count; ++q) {
            const kp::Real x = p.points[q].normalImpulse - alpha * row[kDirection + q];
            p.points[q].normalImpulse = x > 0 ? x : kp::Real(0);
        }
    }
    __nvvm_bar_sync(0);
}

// След A и число точек острова: шаг расширения — не больше 1 / ‖A‖, а ‖A‖ не больше следа.
template <class Island>
__device__ void rigidScale(const Island& island, IslandColors& colors) {
    const auto bodies = island.bodies();
    LaneSums sums(island.pairs()); // след, точек
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const kp::Real* row = island.row(i);
        kp::Real* sum = sums.of(i);
        for (int q = 0; q < p.count; ++q) {
            const Arms r = armsAt(s, p, row, q);
            const kp::Real mass = massAlong(s, r.a, r.b, p.normal);
            sum[0] += mass > 0 ? 1 / mass : kp::Real(0), sum[1] += 1;
        }
    }
    combine(colors, sums, kp::Real(1e30));
}

// Разбиение градиента точек (MPRGP): у давящей точки (x > 0) — φ = g, у свободной — тянущая часть β = min(g, 0). В colors.sum —
// Σ β², Σ φ̃ φ (φ̃ — φ, урезанная допустимым шагом expand), Σ (φ + β)² и Σ φ · отклик прошлого направления — только после шага
// сопряжённых градиентов (conjugate): до него в строке отклика лежит чужое.
template <class Island>
__device__ void rigidSplit(const Island& island, IslandColors& colors, kp::Real expand, bool conjugate) {
    LaneSums sums(island.pairs()); // Σ β², Σ φ̃ φ, Σ (φ + β)², Σ φ · отклик
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real* row = island.row(i);
        kp::Real* sum = sums.of(i);
        for (int q = 0; q < p.count; ++q) {
            const kp::Real x = p.points[q].normalImpulse, g = row[kGradient + q];
            const kp::Real phi = x > 0 ? g : kp::Real(0), beta = x > 0 ? kp::Real(0) : g < 0 ? g : kp::Real(0);
            const kp::Real reduced = x > 0 && x < expand * phi ? x / expand : phi;
            sum[0] += beta * beta, sum[1] += reduced * phi, sum[2] += (phi + beta) * (phi + beta), sum[3] += conjugate ? phi * row[kResponse + q] : kp::Real(0);
        }
    }
    combine(colors, sums, kp::Real(1e30));
}

// Направление шага: пропорциональный шаг — φ минус доля gamma прошлого направления (сопряжённые градиенты), иначе — освобождение
// тянущих точек: β.
template <class Island>
__device__ void rigidDirection(const Island& island, bool proportional, kp::Real gamma) {
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        kp::Real* row = island.row(i);
        for (int q = 0; q < kSolverPoints; ++q) {
            const kp::Real x = q < p.count ? p.points[q].normalImpulse : kp::Real(0), g = row[kGradient + q];
            const kp::Real carried = gamma != 0 ? gamma * row[kDirection + q] : kp::Real(0);
            row[kDirection + q] = q >= p.count ? kp::Real(0) : proportional ? (x > 0 ? g : kp::Real(0)) - carried : x > 0 ? kp::Real(0) : g < 0 ? g : kp::Real(0);
        }
    });
}

// Направление d в colors.sum: наклон g · d, кривизна d · A d, длина d · d и наибольший шаг, после которого импульсы ещё не
// отрицательны.
template <class Island>
__device__ void rigidSlope(const Island& island, IslandColors& colors) {
    LaneSums sums(island.pairs()); // наклон, кривизна, длина
    kp::Real reach = kp::Real(1e30);
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real* row = island.row(i);
        kp::Real* sum = sums.of(i);
        for (int q = 0; q < p.count; ++q) {
            const kp::Real d = row[kDirection + q], x = p.points[q].normalImpulse;
            sum[0] += row[kGradient + q] * d, sum[1] += d * row[kResponse + q], sum[2] += d * d;
            if (d > 0 && x / d < reach) reach = x / d;
        }
    }
    combine(colors, sums, reach);
}

// Шаг упёрся в x ≥ 0: расширение набора проекцией x ← max(x − expand g, 0).
template <class Island>
__device__ void rigidExpand(const Island& island, IslandColors& colors, const SolverStep& step, kp::Real expand) {
    rigidGradient(island, step);
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        kp::Real* row = island.row(i);
        for (int q = 0; q < kSolverPoints; ++q) {
            const kp::Real x = q < p.count ? p.points[q].normalImpulse : kp::Real(0), next = x - expand * (x > 0 ? row[kGradient + q] : kp::Real(0));
            row[kDirection + q] = x - (next > 0 ? next : kp::Real(0));
        }
    });
    rigidResponse(island, colors);
    rigidAdvance(island, 1);
}

// Нормали острова на подшаге — жёстко. Решение идёт, пока проекция градиента заметна: средняя по точкам скорость нарушения
// больше kRigidResidual. Направление с нулевой кривизной (лишние точки одной грани) шага не даёт — решение найдено. Строки
// направления и отклика читаются только после шага сопряжённых градиентов (conjugate): до него в них лежит чужое — память блока
// после другого блока; нечисло оттуда обнуляло кривизну, решение обрывалось без шага, и ответ не повторялся.
// Допуск проверяется после kRigidLeast шагов: ниже допуска решение бездействовало, и остаток — качание колонны со скоростью
// 0,1 мм/с — никто не гасил. Шаг сопряжённых градиентов ошибку только уменьшает, поэтому несколько шагов в каждом подшаге
// стягивают её к нулю: за 900 кадров скорость покоя 0,0002 мм/с. Меньше шести шагов мало — 0,03–0,07 мм/с.
constexpr kp::Real kRigidResidual = kp::Real(1e-5); // м/с
constexpr int kRigidLeast = 6;
template <class Island>
__device__ void rigidNormals(const Island& island, IslandColors& colors, const SolverStep& step, int turns) {
    rigidArms(island, step);
    rigidScale(island, colors);
    const kp::Real trace = colors.sum[0], points = colors.sum[1], expand = trace > 0 ? 1 / trace : kp::Real(0);
    kp::Real curvature = 1;
    bool conjugate = false;
    for (int turn = 0; turn < turns; ++turn) {
        rigidGradient(island, step);
        rigidSplit(island, colors, expand, conjugate);
        if (turn >= kRigidLeast && !(colors.sum[2] > kRigidResidual * kRigidResidual * points)) return;
        const bool proportional = colors.sum[0] <= colors.sum[1];
        rigidDirection(island, proportional, conjugate && proportional ? colors.sum[3] / curvature : kp::Real(0));
        rigidResponse(island, colors);
        rigidSlope(island, colors);
        curvature = colors.sum[1];
        if (!(curvature * points > kp::Real(1e-6) * trace * colors.sum[2])) return;
        const kp::Real alpha = colors.sum[0] / curvature, limit = colors.sum[4];
        conjugate = proportional && alpha <= limit;
        rigidAdvance(island, !proportional || alpha <= limit ? alpha : limit);
        if (proportional && !conjugate) rigidExpand(island, colors, step, expand);
    }
}
