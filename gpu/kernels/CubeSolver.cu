// Шаг 5 кадра — подшаги по всем телам и парам (Box3D solver.c): начало кадра, скорости, проходы по парам цвет за цветом,
// позиции, конец кадра. Пары одной пары тел (группы у составных тел) решаются по очереди в одной нити (cubeSolveGroups).

// Начало кадра: сдвиг и поворот тела с начала кадра — нули, инерция — в мировых осях. Спящее тело решателю — тело без массы
// (SleepKernels.cu): массу ему вернёт решение кадра, если оно проснётся.
extern "C" __global__ void cubeFrameStart(kp::gpu::RigidArrays b) {
    const int i = threadNumber();
    if (i >= b.count) return;
    kp::gpu::SolverState& s = b.state[i];
    s.shift = {}, s.turn = i < b.dynamic && roundPose(b, i) ? kp::Quaternion{-1, 0, 0, 0} : kp::Quaternion{}; // −1 — метка шара (armsOf)
    if (i < b.dynamic && b.asleep && b.asleep[i]) s.inverseMass = 0, s.inverseInertia = {};
    else s.inverseMass = b.inverseMass[i], s.inverseInertia = kp::gpu::worldInertiaOf(b.orientation[i], b.inverseInertia[i]);
}

// Полёт кадра (flight = 1): у тела нет пар с точками, сочленений и внешней силы — подшаги меняют его скорость только тяжестью и
// затуханием. Шаг 1, по телам: летят все, кроме тел под силой (wrench — шесть чисел на тело, CubeBodies; без сил — нуль).
extern "C" __global__ void cubeFlightStart(const kp::Real* wrench, int dynamic, int* flight) {
    const int i = threadNumber();
    if (i >= dynamic) return;
    bool pushed = false;
    for (int k = 0; wrench && k < 6; ++k) pushed = pushed || wrench[6 * i + k] != 0;
    flight[i] = !pushed;
}

// Шаг 2: тела пар с точками (первые touching мест colored) и тела сочленений (jointed, CubeJoints) не летят.
extern "C" __global__ void cubeFlightGrounded(const SolverPair* colored, int touching, const int* jointed, int held, int dynamic, int* flight) {
    const int k = threadNumber();
    if (k < touching) {
        __atomic_store_n(&flight[colored[k].a], 0, __ATOMIC_RELAXED);
        if (colored[k].b < dynamic) __atomic_store_n(&flight[colored[k].b], 0, __ATOMIC_RELAXED);
    } else if (k < touching + held) __atomic_store_n(&flight[jointed[k - touching]], 0, __ATOMIC_RELAXED);
}

// Скорости подшага (integrateVelocity, гироскопический момент) — тела вне малых островов: те считает cubeSolveIslands (islandOf ≥ 0). Летящее тело
// сдвигается за подшаг со средней скоростью подшага: Δx = h (v₀ + v) / 2 — парабола, а не h v. Сдвиг h v полунеявного Эйлера
// терял h v / 2 высоты на подъёме и на падении: мяч Зенона отскакивал на 2 % ниже при 8 подшагах.
extern "C" __global__ void cubeIntegrateVelocities(kp::gpu::RigidArrays b, const int* islandOf, const int* flight, kp::Vector3 gravity, kp::Real h, kp::Real damping,
                                                   kp::Real maxSpeed) {
    const int i = threadNumber();
    if (i >= b.dynamic || islandOf[i] >= 0) return;
    kp::gpu::SolverState& s = b.state[i];
    const kp::Vector3 before = s.velocity;
    integrateVelocity(s, gravity, h, damping, maxSpeed);
    if (s.inverseMass > 0) {
        const kp::Quaternion* pose = roundPose(b, i);
        s.spin = gyroscopic(s.spin, pose ? *pose : s.turn * b.orientation[i], b.inverseInertia[i], h);
    }
    if (flight[i]) s.shift = s.shift - (h / 2) * (s.velocity - before);
}

// Позиции подшага (integratePosition) — тела вне малых островов.
extern "C" __global__ void cubeIntegratePositions(kp::gpu::RigidArrays b, const int* islandOf, kp::Real h) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) integratePosition(b.state[i], h, roundPose(b, i));
}

// Составляющая a вектора v (0 — x, 1 — y, 2 — z).
__device__ kp::Real component(kp::Vector3 v, int a) { return a == 0 ? v.x : a == 1 ? v.y : v.z; }

// Доля пути shift (сдвиг куска q за вычетом сдвига куска p), на которой брусок q впервые касается бруска p. Оба бруска — в осях p:
// полуразмер p плюс брусок q вдоль оси, Σ |axis · R eₖ| hₖ. 1 — не касается за кадр или касался уже в начале: это дело точек.
__device__ kp::Real sweepHit(const kp::gpu::RigidArrays& b, int q, int p, kp::Vector3 shift) {
    const kp::Quaternion turn = b.pieceOrientation[p];
    const kp::Vector3 start = turn.rotateInverse(b.piecePosition[q] - b.piecePosition[p]), path = turn.rotateInverse(shift);
    kp::Real enter = -1, leave = 1;
    for (int a = 0; a < 3; ++a) {
        const kp::Vector3 axis = turn.rotate({kp::Real(a == 0), kp::Real(a == 1), kp::Real(a == 2)}), own = b.pieceOrientation[q].rotateInverse(axis);
        const kp::Vector3 h = b.halfExtent[q];
        const kp::Real reach = (own.x < 0 ? -own.x : own.x) * h.x + (own.y < 0 ? -own.y : own.y) * h.y + (own.z < 0 ? -own.z : own.z) * h.z;
        const kp::Real half = component(b.halfExtent[p], a) + reach, o = component(start, a), d = component(path, a);
        if (d == 0) {
            if (o < -half || o > half) return 1;
            continue;
        }
        const kp::Real one = (-half - o) / d, other = (half - o) / d, first = one < other ? one : other, last = one < other ? other : one;
        enter = enter > first ? enter : first, leave = leave < last ? leave : last;
    }
    return enter > 0 && enter <= leave ? enter : 1;
}

// Подвижные куски из сеток начала кадра, чьи центры ближе reach (и половины ячейки) к отрезку от from до from + path:
// visit(запись); один кусок может встретиться дважды. Отрезок идёт частями не длиннее ячейки (частей не больше kPathParts):
// брусок всего косого пути накрыл бы куб ячеек, а не их цепочку.
constexpr int kPathParts = 64;
template <class Visit>
__device__ void alongPath(const kp::gpu::CubeConstants& k, const CellGrid& grid, kp::Vector3 from, kp::Vector3 path, kp::Vector3 reach, Visit&& visit) {
    const kp::Real length = path.length();
    const auto walk = [&](kp::Real cell, int nx, int ny, int nz, int first) {
        const int parts = length < cell * (kPathParts - 1) ? int(length / cell) + 1 : kPathParts;
        const kp::Vector3 half = (kp::Real(0.5) / parts) * path;
        const kp::Real pad = cell / 2 + cell / 64;
        const kp::Vector3 room{(half.x < 0 ? -half.x : half.x) + reach.x + pad, (half.y < 0 ? -half.y : half.y) + reach.y + pad, (half.z < 0 ? -half.z : half.z) + reach.z + pad};
        for (int part = 0; part < parts; ++part) {
            const kp::Vector3 centre = from + kp::Real(2 * part + 1) * half;
            const GridCell low = cellAt(centre - room, k.lower, cell, nx, ny, nz), high = cellAt(centre + room, k.lower, cell, nx, ny, nz);
            for (int z = low.z; z <= high.z; ++z)
                for (int y = low.y; y <= high.y; ++y) {
                    const int row = first + (z * ny + y) * nx;
                    for (int m = grid.start[row + low.x]; m < grid.start[row + high.x] + grid.count[row + high.x]; ++m) visit(grid.cells[m]);
                }
        }
    };
    walk(k.cell, k.nx, k.ny, k.nz, 0);
    if (k.nxLarge > 0) walk(k.cellLarge, k.nxLarge, k.nyLarge, k.nzLarge, k.nx * k.ny * k.nz);
}

// Путь тела с массой за кадр против неподвижных и подвижных кусков: тело, ушедшее дальше, чем сетка ищет пары
// (longest = (maxMargin − speculative) / 2), встаёт там, где брусок его куска впервые касается чужого, — доля t. Путь считается
// относительно препятствия (Mirtich 1996; Catto, GDC 2013), его поза — начала кадра. Остаток кадра тело едет с медленным
// препятствием, (1 − t) его сдвига: иначе куб, идущий навстречу, наехал бы на пулю. Скорость прежняя — удар примет упреждающая
// точка следующего кадра; поворот за кадр не учтён. Два быстрых тела, чьи пути скрещиваются вдали от начал, друг друга не видят.
__device__ kp::Vector3 sweptShift(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const CellGrid& grid, int body, kp::Vector3 shift) {
    const kp::Real longest = (k.maxMargin - k.speculative) / 2;
    if (body >= b.massive || shift.lengthSquare() <= longest * longest) return shift;
    kp::Real fraction = 1;
    int hit = b.pieces; // кусок, до которого путь короче всех; при равенстве — меньший номер: ответ не зависит от порядка обхода
    kp::Vector3 carried{};
    piecesOf(b, body, [&](int q) {
        const auto meet = [&](int p, int other, kp::Vector3 moved) {
            const kp::Real t = mayPair(b, body, other) ? sweepHit(b, q, p, shift - moved) : 1;
            if (t > fraction || t == 1 || (t == fraction && p >= hit)) return;
            fraction = t, hit = p, carried = moved.lengthSquare() <= longest * longest ? moved : kp::Vector3{};
        };
        for (int p = b.dynamicPieces; p < b.pieces; ++p) meet(p, b.bodyOf[p], {});
        alongPath(k, grid, b.piecePosition[q], shift, b.extent[q], [&](const CellRecord& r) {
            if (r.body != body) meet(r.piece, r.body, b.state[r.body].shift);
        });
    });
    return fraction < 1 ? fraction * shift + (1 - fraction) * carried : shift;
}

// Конец кадра: поза тела — поза начала кадра со сдвигом и поворотом за кадр (быстрое тело — до куска на пути,
// sweptShift). Поза спящего тела не меняется ни на бит.
extern "C" __global__ void cubeFrameEnd(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, CellGrid grid) {
    const int i = threadNumber();
    if (i >= b.dynamic || (b.asleep && b.asleep[i])) return;
    const kp::gpu::SolverState& s = b.state[i];
    b.position[i] += sweptShift(b, k, grid, i, s.shift);
    if (!roundPose(b, i)) b.orientation[i] = (s.turn * b.orientation[i]).unit(); // шар повёрнут на подшагах (integratePosition)
}

// Удары упругих пар до подшагов (strike; поза начала кадра ударенного тела сдвигается) — одна нить: обходы всех пар с отскоком по порядку мест, пока были удары, не больше
// sweeps; после ударов сближение в миг касания (PairExtra::relativeVelocity, от него взводится отскок) пересчитывается.
extern "C" __global__ void cubeImpacts(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, int count, kp::Real dt, kp::Real threshold, int sweeps,
                                       kp::Vector3 gravity) {
    if (threadNumber() != 0) return;
    SolverPair* pairs = static_cast<SolverPair*>(colored);
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    bool struck = true, any = false;
    for (int sweep = 0; sweep < sweeps && struck; ++sweep) {
        struck = false;
        for (int t = 0; t < count; ++t) {
            const SolverPair& p = pairs[t];
            if (p.count == 0 || !(p.restitution > 0)) continue;
            PairBodies s{bodies[p.a], bodies[p.b]};
            kp::Vector3 moved[2] = {};
            bool hit = false;
            for (int q = 0; q < p.count; ++q) hit = strike(s, p, p.points[q], dt, threshold, gravity, moved) || hit;
            if (!hit) continue;
            bodies[p.a].velocity = s.a.velocity, bodies[p.a].spin = s.a.spin, b.position[p.a] += moved[0];
            if (p.b < bodies.massive) bodies[p.b].velocity = s.b.velocity, bodies[p.b].spin = s.b.spin, b.position[p.b] += moved[1];
            struck = any = true;
        }
    }
    for (int t = 0; any && t < count; ++t) {
        const SolverPair& p = pairs[t];
        if (p.count == 0 || !(p.restitution > 0)) continue;
        const PairBodies s{bodies[p.a], bodies[p.b]};
        for (int q = 0; q < p.count; ++q) {
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
            const kp::Real speed = velocityAt(s, r.a, r.b).dot(p.normal);
            static_cast<PairExtra*>(coloredExtra)[t].points[q].relativeVelocity = approachAt(speed, separationOf(s, p, p.points[q]), pullOf(s, p.normal, gravity));
        }
    }
}

// Фаза пар переполнения — одна нить, пары по очереди (Гаусс — Зейдель): у них общие тела; пары малых и спящих островов
// (inIsland) — пропуск, как в cubeSolvePairs.
extern "C" __global__ void cubeSolveOverflow(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, int first, int count, int phase,
                                             SolverStep step) {
    if (threadNumber() != 0) return;
    for (int t = first; t < first + count; ++t)
        if (!inIsland[t]) solvePair(MapBodies{b.state, b.dynamic, b.massive}, static_cast<SolverPair*>(colored)[t], static_cast<PairExtra*>(coloredExtra) + t, phase, step);
}

// Одна фаза для пар одного цвета — с места first, count штук, нить на пару; пары малых островов (inIsland) — пропуск. Решает пару,
// одну у своей пары тел (chain = 1); пары групп — cubeSolveGroups.
extern "C" __global__ void cubeSolvePairs(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, int first, int count,
                                          int phase, SolverStep step) {
    const int slot = first + threadNumber();
    if (slot >= first + count || inIsland[slot]) return;
    SolverPair& p = static_cast<SolverPair*>(colored)[slot];
    PairExtra* extra = static_cast<PairExtra*>(coloredExtra) + slot;
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    if (chain[slot] == 1) solvePair(bodies, p, extra, phase, step);
}

// Пары группы g (кусков составного тела у одной пары тел, места groupSlots) — по очереди в одной нити, Гаусс — Зейдель, как M;
// на нечётном кадре с конца (step.backward). Решение всех разом (H139) оставляло внутреннее ведро висеть на стенках внешнего.
template <class Bodies>
__device__ void chainGroup(const Bodies& bodies, SolverPair* pairs, PairExtra* extra, const int* inIsland, const int* groupSlots, int g, int phase, const SolverStep& step) {
    const int start = groupSlots[2 * g], size = groupSlots[2 * g + 1];
    if (size == 1 || inIsland[start]) return;
    for (int i = 0; i < size; ++i) {
        const int k = step.backward != 0 ? start + size - 1 - i : start + i;
        solvePair(bodies, pairs[k], extra + k, phase, step);
    }
}

#ifdef KP_HOST_KERNELS
// Большие острова у процессора (CubeWide, WidePairs.h): раз за кадр — пачка на каждые kWide мест цвета, раз на подшаг — плечи,
// зазоры и массы вдоль нормали, на фазу — решение пачками, после подшагов — импульсы пачек в записи пар. packs — начало массива
// пачек (выравнивает packsOf), packBase — первая пачка цвета. Запуск — нить на пачку, как у остальных ядер пачек; кусок из
// kWideChunk пачек, которые решатель берёт разом, готовит его первая нить.
extern "C" __global__ void cubeWidePrepare(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, int first, int count,
                                           void* packs, int packBase, SolverStep step) {
    constexpr int kSpan = kp::gpu::kWideChunk * kWide;
    const int t = threadNumber(), from = t * kWide;
    if (t % kp::gpu::kWideChunk != 0 || from >= count) return;
    preparePacks(packsOf(packs) + packBase + t, MapBodies{b.state, b.dynamic, b.massive},
                 MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)},
                 inIsland, chain, first + from, count - from < kSpan ? count - from : kSpan, step);
}

extern "C" __global__ void cubeWidePlace(void* packs, int total) {
    const int t = threadNumber();
    if (t < total && packsOf(packs)[t].points > 0) place(packsOf(packs)[t]);
}

extern "C" __global__ void cubeWideSolve(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, int first, int count,
                                         void* packs, int packBase, int phase, SolverStep step) {
    const int t = threadNumber();
    if (t * kWide >= count) return;
    solveBigPack(packsOf(packs)[packBase + t], MapBodies{b.state, b.dynamic, b.massive}, MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)},
                 phase, step);
}

// Все цвета одним запуском (CubeWide::solveColors), как стадии решателя Box3D (b3ExecuteMainStage): поток берёт кусок из
// kWideChunk пачек счётчиком, куски цвета r ждут, пока решены все куски цвета r − 1 (kCounterStride). Цвета идут в том же порядке,
// что и запусками по цвету, — ответ бит в бит; ждать без сна дешевле, чем будить пул на каждый цвет. Взятый кусок ждёт только
// взятые раньше, поэтому ожидание кончается при любом числе потоков; долгое — уступает ядро (relax). runs — цвета и строка-
// ограничитель (WideRun). fresh ≠ 0 — позы сдвинулись: пачка сперва размещается (place) здесь же, без отдельного прохода. Группы
// пар цвета (составные тела) делят куски: кусок j решает после своих пачек группы j, j + кусков, … (chainGroup, как cubeSolveGroups).
// У групп и пачек цвета нет общих тел — порядок ответа не меняет.
extern "C" __global__ void cubeWideSolveColors(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain,
                                               const int* groupSlots, void* packs, const kp::gpu::WideRun* runs, int runCount, int* claims, int phase, SolverStep step, int fresh) {
    using kp::gpu::kCounterStride;
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    const MapSlots slots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)};
    int* const taken = claims + kCounterStride;
    const auto done = [&](int r) { return claims + kCounterStride * (r + 2); }; // готовых кусков цвета r
    for (int r = 0, k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED);; k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED)) {
        while (r < runCount && k >= runs[r + 1].chunk) ++r;
        if (r >= runCount) return;
        const auto ready = [&](int c) { return runs[c + 1].chunk - runs[c].chunk; }; // куски цвета c
        for (long spins = 0; r > 0 && __atomic_load_n(done(r - 1), __ATOMIC_ACQUIRE) < ready(r - 1); ++spins) kp::relax(spins);
        const kp::gpu::WideRun& run = runs[r];
        for (int t = (k - run.chunk) * kp::gpu::kWideChunk, end = t + kp::gpu::kWideChunk; t < end && t * kWide < run.count; ++t) {
            PairsW& pack = packsOf(packs)[run.packBase + t];
            if (fresh && pack.points > 0) place(pack);
            solveBigPack(pack, bodies, slots, phase, step);
        }
        const int chunks = runs[r + 1].chunk - run.chunk;
        for (int g = run.groupFirst + (k - run.chunk); g < run.groupFirst + run.groupCount; g += chunks)
            chainGroup(bodies, slots.colored, slots.extra, inIsland, groupSlots, g, phase, step);
        __atomic_fetch_add(done(r), 1, __ATOMIC_RELEASE);
    }
}

extern "C" __global__ void cubeWideKeep(void* colored, void* packs, int total) {
    const int t = threadNumber();
    if (t < total && packsOf(packs)[t].points > 0) keepImpulses(MapSlots{static_cast<SolverPair*>(colored), nullptr}, packsOf(packs)[t]);
}
#endif

// Группы цвета — с first, count штук, нить на группу (chainGroup).
extern "C" __global__ void cubeSolveGroups(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* groupSlots, int first, int count,
                                         int phase, SolverStep step) {
    const int t = threadNumber();
    if (t < count) chainGroup(MapBodies{b.state, b.dynamic, b.massive}, static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra), inIsland, groupSlots, first + t, phase, step);
}

// Нечисла в позициях подвижных тел.
extern "C" __global__ void cubeBroken(kp::gpu::RigidArrays b, int* broken) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const kp::Vector3 p = b.position[i];
    if (!kp::isFinite(p.x) || !kp::isFinite(p.y) || !kp::isFinite(p.z)) __atomic_fetch_add(broken, 1, __ATOMIC_RELAXED);
}

// Раскладка M2: размеры пары решателя, постоянных кадра, записи тела, площадки в осях тел, постоянных подшага, подшагов острова и
// холодной записи пары; ширина и размер пачки больших островов (у карты нули).
extern "C" __global__ void cubeLayout(int* sizes) {
    sizes[0] = int(sizeof(SolverPair)), sizes[1] = int(sizeof(kp::gpu::CubeConstants)), sizes[2] = int(sizeof(kp::gpu::SolverState));
    sizes[3] = int(sizeof(LocalPatch)), sizes[4] = int(sizeof(SolverStep)), sizes[5] = int(sizeof(IslandStep)), sizes[6] = int(sizeof(PairExtra));
#ifdef KP_HOST_KERNELS
    sizes[7] = kWide, sizes[8] = int(sizeof(PairsW)); // пачки больших островов (CubeWide) — только у процессора
#else
    sizes[7] = sizes[8] = 0;
#endif
}
