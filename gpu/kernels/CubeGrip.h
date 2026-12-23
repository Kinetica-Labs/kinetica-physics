// Опора и трение острова одной задачей — то же, что IslandGrip у шагов процессора: где тяжёлое тело стоит на лёгком, трение
// проходами (rub) лёгкого не держит — верх столбика «тонна на кубах» уводило на 83 мм тягой в десять раз слабее трения покоя
// (gpu-tug G). Решает тот же метод, что нормали (MPRGP, CubeRigidNormals.h), но линий у пары семь: четыре нормали, две касательные
// в центре трения и кручение. Трение стоящей площадки — неизвестное без знака, у скользящей импульс стоит на пределе. Матрица
// по импульсам обусловлена лёгкими телами, а не отношением масс, поэтому сопряжённым градиентам хватает float.
// Предел трения — по опоре до решения и внутри него только уменьшается: по новой опоре он раскручивал бы сам себя.
// Включается в CubeIslandSolver.cu внутри его безымянного пространства имён.

constexpr int kGripLines = kSolverPoints + 3, kTangent = kSolverPoints, kTwist = kSolverPoints + 2; // линии пары
constexpr int kGripGradient = 0, kGripDirection = kGripLines, kGripResponse = 2 * kGripLines, kGripState = 3 * kGripLines;
// Состояние пары после чисел линий: предел силы и предел кручения, стоит ли площадка, сколько раз вернулась к покою — по паре на
// касательную силу и на кручение.
constexpr int kLimit = kGripState, kStands = kGripState + 2, kTurns = kGripState + 4;
static_assert(kGripState + 6 <= kRow, "строке пары не хватает места под общее решение");

constexpr kp::Real kGripRatio = 50;                   // отношение масс касающихся тел, с которого трению проходов верить нельзя
constexpr kp::Real kGripSlides = kp::Real(1e-5);      // м/с: стоящая площадка скользит быстрее — решать
constexpr kp::Real kGripResidual = kp::Real(2e-6);    // м/с: средняя по линиям скорость нарушения, на которой решение кончается
constexpr kp::Real kGripLoose = kp::Real(1e-2);       // доля предела: опора, ослабшая меньше, решения не меняет
constexpr int kGripTurns = 200, kGripRounds = 8, kGripReturns = 2; // шагов на круг, кругов, возвратов площадки к покою

__device__ kp::Real larger(kp::Real a, kp::Real b) { return a > b ? a : b; }
__device__ kp::Real smaller(kp::Real a, kp::Real b) { return a < b ? a : b; }

// Среднее плечо точек площадки, м: кручение — сила на этом плече, и у всех линий пары одни единицы.
__device__ kp::Real gripLever(const SolverPair& p) {
    kp::Real sum = 0;
    for (int q = 0; q < p.count; ++q) sum += (p.points[q].anchorA - p.centerA).length();
    return p.count > 0 ? sum / kp::Real(p.count) : kp::Real(0);
}

// Линия пары: направление силы и её моменты на единицу импульса у тел A и B.
struct GripLine {
    kp::Vector3 force, momentA, momentB;
};
struct GripLines {
    GripLine line[kGripLines];
    kp::Real lever;
};
__device__ GripLines gripLinesOf(const PairBodies& s, const SolverPair& p) {
    GripLines all{};
    for (int q = 0; q < p.count; ++q) {
        const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
        all.line[q] = {p.normal, r.a.cross(p.normal), r.b.cross(p.normal)};
    }
    const Arms c = armsOf(s, p.centerA, p.centerB);
    const kp::Vector3 t1 = tangentOf(p.normal), t2 = t1.cross(p.normal);
    all.line[kTangent] = {t1, c.a.cross(t1), c.b.cross(t1)}, all.line[kTangent + 1] = {t2, c.a.cross(t2), c.b.cross(t2)};
    all.lever = gripLever(p);
    all.line[kTwist] = {{}, all.lever * p.normal, all.lever * p.normal};
    return all;
}
__device__ kp::Real speedAlong(const GripLine& l, kp::Vector3 va, kp::Vector3 wa, kp::Vector3 vb, kp::Vector3 wb) {
    return l.force.dot(vb - va) + (l.momentB.dot(wb) - l.momentA.dot(wa));
}

__device__ kp::Real gripImpulse(const SolverPair& p, int j, kp::Real lever) {
    if (j < kTangent) return j < p.count ? p.points[j].normalImpulse : kp::Real(0);
    if (j < kTwist) return p.frictionImpulse[j - kTangent];
    return lever > 0 ? p.twistImpulse / lever : kp::Real(0);
}
// Ищется ли сила линии: у нормали — если точка есть, у трения — если площадка стоит.
__device__ bool gripFree(const SolverPair& p, const kp::Real* row, int j) { return j < kTangent ? j < p.count : row[kStands + (j == kTwist)] != 0; }

// Предел трения пары по её нынешней опоре: силы (0), Н·с, и кручения на плече lever (1).
__device__ void gripBound(const SolverPair& p, kp::Real lever, kp::Real (&bound)[2]) {
    bound[0] = bound[1] = 0;
    for (int q = 0; q < p.count; ++q) bound[0] += p.points[q].normalImpulse, bound[1] += (p.points[q].anchorA - p.centerA).length() * p.points[q].normalImpulse;
    bound[0] *= p.friction, bound[1] = lever > 0 ? p.friction * bound[1] / lever : kp::Real(0);
}

// Есть ли в острове касание тяжёлого с лёгким.
template <class Island>
__device__ bool gripUneven(const Island& island, IslandColors& colors) {
    const auto bodies = island.bodies();
    LaneSums sums(island.pairs());
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real a = bodies[p.a].inverseMass, b = bodies[p.b].inverseMass;
        if (p.count > 0 && smaller(a, b) > 0 && larger(a, b) >= kGripRatio * smaller(a, b)) sums.of(i)[0] += 1;
    }
    combine(colors, sums, kp::Real(1e30));
    return colors.sum[0] > 0;
}

// Стоящая площадка скользит или поворачивается, хотя трения ей хватает; след матрицы линий и их число — для шага расширения.
template <class Island>
__device__ bool gripSlides(const Island& island, IslandColors& colors) {
    const auto bodies = island.bodies();
    LaneSums sums(island.pairs());
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        if (p.count == 0) continue;
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const GripLines all = gripLinesOf(s, p);
        kp::Real bound[2], *sum = sums.of(i);
        gripBound(p, all.lever, bound);
        const auto speed = [&](int j) { return speedAlong(all.line[j], s.a.velocity, s.a.spin, s.b.velocity, s.b.spin); };
        const kp::Real v1 = speed(kTangent), v2 = speed(kTangent + 1), w = speed(kTwist), f1 = p.frictionImpulse[0], f2 = p.frictionImpulse[1];
        const kp::Real twist = gripImpulse(p, kTwist, all.lever), held = kp::Real(0.999);
        const bool slips = f1 * f1 + f2 * f2 < held * held * bound[0] * bound[0] && v1 * v1 + v2 * v2 > kGripSlides * kGripSlides;
        const bool turns = twist * twist < held * held * bound[1] * bound[1] && w * w > kGripSlides * kGripSlides;
        if (slips || turns) sum[0] += 1;
        for (int j = 0; j < kGripLines; ++j) {
            const GripLine& l = all.line[j];
            sum[1] += (s.a.inverseMass + s.b.inverseMass) * l.force.dot(l.force) + l.momentA.dot(s.a.inverseInertia.times(l.momentA)) + l.momentB.dot(s.b.inverseInertia.times(l.momentB));
            sum[2] += 1;
        }
    }
    combine(colors, sums, kp::Real(1e30));
    return colors.sum[0] > 0;
}

// Начало решения: пределы — по нынешней опоре, все площадки стоят.
template <class Island>
__device__ void gripStart(const Island& island) {
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const kp::Real lever = gripLever(p);
        kp::Real bound[2], *row = island.row(i);
        gripBound(p, lever, bound);
        for (int k = 0; k < 2; ++k) row[kLimit + k] = bound[k], row[kStands + k] = p.count > 0 && (k == 0 || lever > 0) ? 1 : 0, row[kTurns + k] = 0;
    });
}

// Скорости вдоль линий; у нормали — плюс сближение до касания.
template <class Island>
__device__ void gripGradient(const Island& island, const SolverStep& step) {
    const auto bodies = island.bodies();
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const GripLines all = gripLinesOf(s, p);
        kp::Real* row = island.row(i);
        for (int j = 0; j < kGripLines; ++j) {
            row[kGripGradient + j] = speedAlong(all.line[j], s.a.velocity, s.a.spin, s.b.velocity, s.b.spin);
            if (j >= p.count) continue;
            const kp::Real separation = separationOf(s, p, p.points[j]);
            if (separation > 0) row[kGripGradient + j] += separation * step.inverseH;
        }
    });
}

// Отклик на импульсы направления: приращения скоростей тел и скорости вдоль линий.
template <class Island>
__device__ void gripResponse(const Island& island, const IslandColors& colors) {
    const auto bodies = island.bodies();
    eachBody(island, [&](int body) { island.dv(body) = kp::Vector3{}, island.dw(body) = kp::Vector3{}; });
    eachColor(island, colors, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const GripLines all = gripLinesOf(s, p);
        const kp::Real* row = island.row(i);
        kp::Vector3 force, momentA, momentB;
        for (int j = 0; j < kGripLines; ++j) {
            const kp::Real d = row[kGripDirection + j];
            force += d * all.line[j].force, momentA += d * all.line[j].momentA, momentB += d * all.line[j].momentB;
        }
        island.dv(p.a) -= s.a.inverseMass * force, island.dw(p.a) -= s.a.inverseInertia.times(momentA);
        if (p.b < bodies.dynamic) island.dv(p.b) += s.b.inverseMass * force, island.dw(p.b) += s.b.inverseInertia.times(momentB);
    });
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        const GripLines all = gripLinesOf(s, p);
        const bool free = p.b < bodies.dynamic;
        const kp::Vector3 vb = free ? island.dv(p.b) : kp::Vector3{}, wb = free ? island.dw(p.b) : kp::Vector3{};
        for (int j = 0; j < kGripLines; ++j) island.row(i)[kGripResponse + j] = speedAlong(all.line[j], island.dv(p.a), island.dw(p.a), vb, wb);
    });
}

// Шаг длины alpha против направления: импульсы линий (нормали — не ниже нуля) и скорости тел.
template <class Island>
__device__ void gripAdvance(const Island& island, kp::Real alpha) {
    const auto bodies = island.bodies();
    eachBody(island, [&](int body) { bodies[body].velocity -= alpha * island.dv(body), bodies[body].spin -= alpha * island.dw(body); });
    eachPair(island, [&](int i) {
        SolverPair& p = island.pair(i);
        const kp::Real *d = island.row(i) + kGripDirection, lever = gripLever(p);
        for (int q = 0; q < p.count; ++q) p.points[q].normalImpulse = larger(p.points[q].normalImpulse - alpha * d[q], 0);
        p.frictionImpulse[0] -= alpha * d[kTangent], p.frictionImpulse[1] -= alpha * d[kTangent + 1], p.twistImpulse -= alpha * d[kTwist] * lever;
    });
}

// Разбиение градиента, как rigidSplit: трение стоящей площадки знаком не ограничено — у него только φ.
template <class Island>
__device__ void gripSplit(const Island& island, IslandColors& colors, kp::Real expand, bool conjugate) {
    LaneSums sums(island.pairs());
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real* row = island.row(i);
        kp::Real* sum = sums.of(i);
        for (int j = 0; j < kGripLines; ++j) {
            if (!gripFree(p, row, j)) continue;
            const kp::Real x = j < kTangent ? p.points[j].normalImpulse : kp::Real(1e30), g = row[kGripGradient + j];
            const kp::Real phi = x > 0 ? g : kp::Real(0), beta = x > 0 ? kp::Real(0) : smaller(g, 0), reduced = x > 0 && x < expand * phi ? x / expand : phi;
            sum[0] += beta * beta, sum[1] += reduced * phi, sum[2] += (phi + beta) * (phi + beta), sum[3] += conjugate ? phi * row[kGripResponse + j] : kp::Real(0);
        }
    }
    combine(colors, sums, kp::Real(1e30));
}

template <class Island>
__device__ void gripDirection(const Island& island, bool proportional, kp::Real gamma) {
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        kp::Real* row = island.row(i);
        for (int j = 0; j < kGripLines; ++j) {
            const bool free = gripFree(p, row, j), presses = j >= kTangent || (free && p.points[j].normalImpulse > 0);
            const kp::Real g = row[kGripGradient + j], carried = gamma != 0 ? gamma * row[kGripDirection + j] : kp::Real(0);
            row[kGripDirection + j] = !free ? kp::Real(0) : proportional ? (presses ? g : kp::Real(0)) - carried : presses ? kp::Real(0) : smaller(g, 0);
        }
    });
}

template <class Island>
__device__ void gripSlope(const Island& island, IslandColors& colors) {
    LaneSums sums(island.pairs());
    kp::Real reach = kp::Real(1e30);
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real* row = island.row(i);
        kp::Real* sum = sums.of(i);
        for (int j = 0; j < kGripLines; ++j) {
            const kp::Real d = row[kGripDirection + j];
            sum[0] += row[kGripGradient + j] * d, sum[1] += d * row[kGripResponse + j];
            if (j < p.count && d > 0) reach = smaller(reach, p.points[j].normalImpulse / d);
        }
    }
    combine(colors, sums, reach);
}

template <class Island>
__device__ void gripExpand(const Island& island, const IslandColors& colors, const SolverStep& step, kp::Real expand) {
    gripGradient(island, step);
    eachPair(island, [&](int i) {
        const SolverPair& p = island.pair(i);
        kp::Real* row = island.row(i);
        for (int j = 0; j < kGripLines; ++j) {
            const kp::Real x = j < p.count ? p.points[j].normalImpulse : kp::Real(0), g = expand * row[kGripGradient + j];
            row[kGripDirection + j] = !gripFree(p, row, j) ? kp::Real(0) : j >= kTangent ? g : x > 0 ? x - larger(x - g, 0) : kp::Real(0);
        }
    });
    gripResponse(island, colors), gripAdvance(island, 1);
}

// Нормали и стоящие площадки при заданных силах скользящих — шаги rigidNormals. scale — след матрицы, count — число линий.
template <class Island>
__device__ void gripHeld(const Island& island, IslandColors& colors, const SolverStep& step, kp::Real scale, kp::Real count) {
    const kp::Real expand = scale > 0 ? 1 / scale : kp::Real(0);
    kp::Real curvature = 1;
    bool conjugate = false;
    for (int turn = 0; turn < kGripTurns; ++turn) {
        gripGradient(island, step);
        gripSplit(island, colors, expand, conjugate);
        const kp::Real left = colors.sum[2];
        if (!(left > kGripResidual * kGripResidual * count)) return;
        const bool proportional = colors.sum[0] <= colors.sum[1];
        gripDirection(island, proportional, conjugate && proportional ? colors.sum[3] / curvature : kp::Real(0));
        gripResponse(island, colors);
        gripSlope(island, colors);
        curvature = colors.sum[1];
        if (!(curvature * count > kp::Real(1e-6) * scale * left)) return;
        const kp::Real alpha = colors.sum[0] / curvature, limit = colors.sum[4];
        conjugate = proportional && alpha <= limit;
        gripAdvance(island, !proportional || alpha <= limit ? alpha : limit);
        if (proportional && !conjugate) gripExpand(island, colors, step, expand);
    }
}

// Площадка за пределом скользит, её сила — на пределе; скользящая, чья сила тянет по ходу движения, стоит. last — круги кончились:
// только в пределы. Перемены — направлением: их прикладывают отклик и шаг длины 1. true — перемен нет.
template <class Island>
__device__ bool gripRegroup(const Island& island, IslandColors& colors, const SolverStep& step, bool last) {
    gripGradient(island, step);
    LaneSums sums(island.pairs());
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        kp::Real *row = island.row(i), *d = row + kGripDirection;
        const kp::Real lever = gripLever(p);
        for (int j = 0; j < kGripLines; ++j) d[j] = 0;
        for (int k = 0; k < 2 && p.count > 0; ++k) {
            const int first = k ? kTwist : kTangent, end = k ? kGripLines : kTwist;
            kp::Real size = 0, power = 0;
            for (int j = first; j < end; ++j) size += gripImpulse(p, j, lever) * gripImpulse(p, j, lever), power += gripImpulse(p, j, lever) * row[kGripGradient + j];
            size = kp::sqrt(size);
            const kp::Real most = row[kLimit + k];
            if (size > most * (1 + kp::Real(1e-5))) {
                for (int j = first; j < end; ++j) d[j] = gripImpulse(p, j, lever) * (1 - most / size);
                row[kStands + k] = 0, sums.of(i)[0] += 1;
            } else if (!last && row[kStands + k] == 0 && power > 0 && row[kTurns + k] < kGripReturns) row[kStands + k] = 1, row[kTurns + k] += 1, sums.of(i)[0] += 1;
        }
    }
    combine(colors, sums, kp::Real(1e30));
    const bool settled = !(colors.sum[0] > 0);
    if (!settled) gripResponse(island, colors), gripAdvance(island, 1);
    return settled;
}

// Опора площадки ослабла — ослаб и предел, и площадка снова ищется стоящей. true — пределы прежние.
template <class Island>
__device__ bool gripLower(const Island& island, IslandColors& colors) {
    LaneSums sums(island.pairs());
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const kp::Real lever = gripLever(p);
        kp::Real bound[2], *row = island.row(i);
        gripBound(p, lever, bound);
        if (bound[0] >= row[kLimit] * (1 - kGripLoose) && bound[1] >= row[kLimit + 1] * (1 - kGripLoose)) continue;
        for (int k = 0; k < 2; ++k) row[kLimit + k] = smaller(row[kLimit + k], bound[k]), row[kStands + k] = k == 0 || lever > 0 ? 1 : 0;
        sums.of(i)[0] += 1;
    }
    combine(colors, sums, kp::Real(1e30));
    return !(colors.sum[0] > 0);
}

// Опора и трение острова вместе — если стоящие площадки скользят. Пишет в строки пар: после него rigidNormals начинает с нуля.
template <class Island>
__device__ void gripIsland(const Island& island, IslandColors& colors, const SolverStep& step) {
    if (!gripSlides(island, colors)) return;
    const kp::Real scale = colors.sum[1], count = colors.sum[2];
    gripStart(island);
    for (int round = 0; round < kGripRounds; ++round) {
        gripHeld(island, colors, step, scale, count);
        if (gripRegroup(island, colors, step, false) && gripLower(island, colors)) return;
    }
    gripRegroup(island, colors, step, true);
}
