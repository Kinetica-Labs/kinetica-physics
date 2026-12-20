// Шаг 5 кадра — подшаги по всем телам и парам (Box3D solver.c): начало кадра, скорости, проходы по парам цвет за цветом,
// позиции, конец кадра. Пары одной пары тел (группы у составных тел) решаются каждая в полную силу, а их приращения складывает
// cubeSumGroups.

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

// Скорости подшага (integrateVelocity) — тела вне малых островов: те считает cubeSolveIslands (islandOf ≥ 0).
extern "C" __global__ void cubeIntegrateVelocities(kp::gpu::RigidArrays b, const int* islandOf, kp::Vector3 gravity, kp::Real h, kp::Real damping, kp::Real maxSpeed) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) integrateVelocity(b.state[i], gravity, h, damping, maxSpeed);
}

// Позиции подшага (integratePosition) — тела вне малых островов.
extern "C" __global__ void cubeIntegratePositions(kp::gpu::RigidArrays b, const int* islandOf, kp::Real h) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) integratePosition(b.state[i], h, roundPose(b, i));
}

// Конец кадра: поза тела — поза начала кадра со сдвигом и поворотом за кадр. Поза спящего тела не меняется ни на бит.
extern "C" __global__ void cubeFrameEnd(kp::gpu::RigidArrays b) {
    const int i = threadNumber();
    if (i >= b.dynamic || (b.asleep && b.asleep[i])) return;
    const kp::gpu::SolverState& s = b.state[i];
    b.position[i] += s.shift;
    if (!roundPose(b, i)) b.orientation[i] = (s.turn * b.orientation[i]).unit(); // шар повёрнут на подшагах (integratePosition)
}

// Удары упругих пар до подшагов (strike) — одна нить: обходы всех пар с отскоком по порядку мест, пока были удары, не больше
// sweeps; после ударов сближение в начале кадра (PairExtra::relativeVelocity, от него взводится отскок) пересчитывается.
extern "C" __global__ void cubeImpacts(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, int count, kp::Real dt, kp::Real threshold, int sweeps) {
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
            bool hit = false;
            for (int q = 0; q < p.count; ++q) hit = strike(s, p, p.points[q], dt, threshold) || hit;
            if (!hit) continue;
            bodies[p.a].velocity = s.a.velocity, bodies[p.a].spin = s.a.spin;
            if (p.b < bodies.massive) bodies[p.b].velocity = s.b.velocity, bodies[p.b].spin = s.b.spin;
            struck = any = true;
        }
    }
    for (int t = 0; any && t < count; ++t) {
        const SolverPair& p = pairs[t];
        if (p.count == 0 || !(p.restitution > 0)) continue;
        const PairBodies s{bodies[p.a], bodies[p.b]};
        for (int q = 0; q < p.count; ++q) {
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
            static_cast<PairExtra*>(coloredExtra)[t].points[q].relativeVelocity = velocityAt(s, r.a, r.b).dot(p.normal);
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

// Одна фаза для пар одного цвета — с места first, count штук, нить на пару; пары малых островов (inIsland) — пропуск. Пара,
// одна у своей пары тел (chain = 1), решается на месте (solvePair); пара из группы — в полную силу от общих скоростей тел
// (solveAlone), телам её приращение отдаст cubeSumGroups.
extern "C" __global__ void cubeSolvePairs(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, PairChange* change,
                                          int first, int count, int phase, SolverStep step) {
    const int slot = first + threadNumber();
    if (slot >= first + count || inIsland[slot]) return;
    SolverPair& p = static_cast<SolverPair*>(colored)[slot];
    PairExtra* extra = static_cast<PairExtra*>(coloredExtra) + slot;
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    if (chain[slot] == 1) solvePair(bodies, p, extra, phase, step);
    else solveAlone(bodies, p, extra, phase, step, change[slot]);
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
    preparePacks(packsOf(packs) + packBase + t, packsOf(packs) + packBase + packCount(count) + t, MapBodies{b.state, b.dynamic, b.massive},
                 MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)},
                 inIsland, chain, first + from, count - from < kSpan ? count - from : kSpan, step);
}

extern "C" __global__ void cubeWidePlace(void* packs, int total) {
    const int t = threadNumber();
    if (t < total && packsOf(packs)[t].points > 0) place(packsOf(packs)[t]);
}

extern "C" __global__ void cubeWideSolve(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, PairChange* change, int first,
                                         int count, void* packs, int packBase, int phase, SolverStep step) {
    const int t = threadNumber();
    if (t * kWide >= count) return;
    solveBigPack(packsOf(packs)[packBase + t], packsOf(packs)[packBase + packCount(count) + t], MapBodies{b.state, b.dynamic, b.massive},
                 MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)}, change, phase, step);
}

// Все цвета одним запуском (CubeWide::solveColors), как стадии решателя Box3D (b3ExecuteMainStage): поток берёт кусок из
// kWideChunk пачек счётчиком, куски цвета r ждут, пока решены все куски цвета r − 1 (kCounterStride). Цвета идут в том же порядке,
// что и запусками по цвету, — ответ бит в бит; ждать без сна дешевле, чем будить пул на каждый цвет. Взятый кусок ждёт только
// взятые раньше, поэтому ожидание кончается при любом числе потоков; долгое — уступает ядро (relax). runs — цвета и строка-
// ограничитель (WideRun). fresh ≠ 0 — позы сдвинулись: пачка сперва размещается (place) здесь же, без отдельного прохода. Группы
// пар цвета (составные тела) принимает поток, решивший последний кусок цвета (sumGroup, как cubeSumGroups), и лишь затем цвет готов:
// группы пишут каждая в свои тела, порядок групп ответа не меняет.
__device__ void sumGroup(kp::gpu::RigidArrays& b, SolverPair* pairs, const int* inIsland, const int* groupSlots, const PairChange* change, int g, int phase);
extern "C" __global__ void cubeWideSolveColors(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, PairChange* change,
                                               const int* groupSlots, void* packs, const kp::gpu::WideRun* runs, int runCount, int* claims, int phase, SolverStep step, int fresh) {
    using kp::gpu::kCounterStride;
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    const MapSlots slots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)};
    int* const taken = claims + kCounterStride;
    const auto done = [&](int r) { return claims + kCounterStride * (r + 2); }; // готовых кусков цвета r
    for (int r = 0, k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED);; k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED)) {
        while (r < runCount && k >= runs[r + 1].chunk) ++r;
        if (r >= runCount) return;
        const auto ready = [&](int c) { return runs[c + 1].chunk - runs[c].chunk + (runs[c].groupCount > 0); }; // куски цвета c и его суммы
        for (long spins = 0; r > 0 && __atomic_load_n(done(r - 1), __ATOMIC_ACQUIRE) < ready(r - 1); ++spins) kp::relax(spins);
        const kp::gpu::WideRun& run = runs[r];
        for (int t = (k - run.chunk) * kp::gpu::kWideChunk, end = t + kp::gpu::kWideChunk; t < end && t * kWide < run.count; ++t) {
            PairsW& pack = packsOf(packs)[run.packBase + t];
            PairsW& alone = packsOf(packs)[run.packBase + packCount(run.count) + t];
            if (fresh && pack.points > 0) place(pack);
            if (fresh && alone.n > 0) place(alone);
            solveBigPack(pack, alone, bodies, slots, change, phase, step);
        }
        if (__atomic_fetch_add(done(r), 1, __ATOMIC_ACQ_REL) + 1 == runs[r + 1].chunk - run.chunk && run.groupCount > 0) {
            for (int g = run.groupFirst; g < run.groupFirst + run.groupCount; ++g) sumGroup(b, slots.colored, inIsland, groupSlots, change, g, phase);
            __atomic_fetch_add(done(r), 1, __ATOMIC_RELEASE);
        }
    }
}

extern "C" __global__ void cubeWideKeep(void* colored, void* packs, int total) {
    const int t = threadNumber();
    if (t < total && packsOf(packs)[t].points > 0) keepImpulses(MapSlots{static_cast<SolverPair*>(colored), nullptr}, packsOf(packs)[t]);
}
#endif

// Непринятая доля back приращения импульсов пары — назад (cubeSumGroups).
__device__ void giveBack(SolverPair& p, const PairChange& c, kp::Real back) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < p.count) p.points[q].normalImpulse -= back * c.normal[q];
    p.frictionImpulse[0] -= back * c.friction[0], p.frictionImpulse[1] -= back * c.friction[1], p.twistImpulse -= back * c.twist;
}

// Приращения пар группы — её телам: нить на группу цвета (с first, count штук), пары — по порядку мест. Каждая пара решена в
// полную силу, будто она одна; от её приращения берётся доля, которой ещё не сделали пары до неё: 1 − (сделанное · нужное) /
// нужное², где «нужное» — приращение относительной скорости в центре трения пары от неё самой, «сделанное» — от уже принятых
// (Гаусс — Зейдель на готовых решениях: шаг очереди — два векторных произведения вместо решения пары, ~0,3 мкс против 2,8).
// Пары в одном месте не складываются впустую (первая берёт всё, остальным — ноль), не связанные между собой проходят целиком;
// непринятая доля приращения импульсов возвращается. Тёплый старт — сумма: принимается всё. Суммы импульсов сжатия у пар с
// отскоком (PairExtra) копятся в полную силу — у пар групп отскоку разрешено чуть больше.
// Группа g (места groupSlots) принимает приращения своих пар — тело cubeSumGroups.
__device__ void sumGroup(kp::gpu::RigidArrays& b, SolverPair* pairs, const int* inIsland, const int* groupSlots, const PairChange* change, int g, int phase) {
    const int start = groupSlots[2 * g], size = groupSlots[2 * g + 1];
    if (size == 1 || inIsland[start]) return;
    kp::Vector3 velocityA, spinA, velocityB, spinB; // принятые приращения скоростей тел
    for (int k = start; k < start + size; ++k) {
        // Всё нужное шагу очереди читается разом, до счёта: нить, читающая по числу, ждала память на каждом (2–4 мкс на пару).
        const kp::Vector3 changeVelocityA = change[k].velocityA, changeSpinA = change[k].spinA, changeVelocityB = change[k].velocityB, changeSpinB = change[k].spinB;
        const kp::Vector3 centerA = pairs[k].centerA, centerB = pairs[k].centerB;
        const kp::Vector3 wanted = changeVelocityB + changeSpinB.cross(centerB) - changeVelocityA - changeSpinA.cross(centerA);
        const kp::Vector3 done = velocityB + spinB.cross(centerB) - velocityA - spinA.cross(centerA);
        const kp::Real length = wanted.lengthSquare(), left = phase != 0 && length > 0 ? 1 - done.dot(wanted) / length : kp::Real(1);
        const kp::Real part = left < 0 ? kp::Real(0) : left < 1 ? left : kp::Real(1);
        velocityA += part * changeVelocityA, spinA += part * changeSpinA, velocityB += part * changeVelocityB, spinB += part * changeSpinB;
        if (part < 1) giveBack(pairs[k], change[k], 1 - part);
    }
    const SolverPair& head = pairs[start];
    b.state[head.a].velocity += velocityA, b.state[head.a].spin += spinA;
    if (head.b < b.massive) b.state[head.b].velocity += velocityB, b.state[head.b].spin += spinB;
}

extern "C" __global__ void cubeSumGroups(kp::gpu::RigidArrays b, void* colored, const int* inIsland, const int* groupSlots, const PairChange* change, int first,
                                         int count, int phase) {
    const int t = threadNumber();
    if (t < count) sumGroup(b, static_cast<SolverPair*>(colored), inIsland, groupSlots, change, first + t, phase);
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
