// Шаг 2 кадра — площадки пар (Box3D manifold.c, contact.c). Площадка пары, касавшейся в прошлом кадре, переносится в новые позы,
// пока тела сдвинулись мало (stillValid); иначе её ищет hullContactOf — тот же код, что у CPU (у шара и капсулы — roundContactOf). Из площадки — запись пары
// решателя с импульсами прошлого кадра: тёплый старт между кадрами.

#include "CubeRoundContacts.h"

namespace {

// Площадка пары: до четырёх точек в мире — ответ поиска или перенесённая постоянная площадка.
struct Patch {
    kp::Vector3 normal;
    int count = 0;
    kp::Vector3 onA[kSolverPoints], onB[kSolverPoints];
    kp::Real separation[kSolverPoints];
    std::uint32_t id[kSolverPoints];
};

// Площадка в осях кусков пары — постоянная площадка (PhysX PCM; Bullet btPersistentManifold; на CPU — ManifoldMemory, H118):
// следующий кадр переносит её в новые позы без поиска, пока точки тела B сдвинулись в осях A меньше допуска.
struct LocalPatch {
    int a, b;                                           // куски пары
    kp::Vector3 normal;                                 // в осях куска A
    kp::Vector3 onA[kSolverPoints], onB[kSolverPoints]; // в осях своих кусков
    std::uint32_t id[kSolverPoints];
    int count;
    kp::Vector3 shift;                                  // поза тела B в осях A, когда площадку нашёл поиск
    kp::Quaternion turn;
    AxisCache axis;                                     // ось, по которой площадку нашёл поиск (Box3D b3SATCache)
};

// Точка k заслонена, если у более близкой к опоре точки она дальше вдоль нормали, чем вдоль плоскости касания: опоры она
// не коснётся раньше той. При запасе больше ребра в поиск попадает задняя вершина куба, и без этой проверки отбор брал её
// вместо ближнего угла (mass-yawed-cube-wall). Box3D до отбора отбрасывает точки дальше запаса (b3ClipPolygons).
__device__ bool hidden(const kp::gpu::HullContact& c, int n, int k) {
    for (int j = 0; j < n; ++j) {
        const kp::Real behind = c.separation[k] - c.separation[j];
        const kp::Vector3 d = c.onA[k] - c.onA[j], along = d - d.dot(c.normal) * c.normal;
        if (behind > 0 && along.lengthSquare() < behind * behind) return true;
    }
    return false;
}

// Четыре точки площадки из многих незаслонённых: самая глубокая, самая далёкая от неё, самые далёкие от их прямой по обе
// стороны — наибольшая площадь, как у манифольда Bullet (btPersistentManifold) и PhysX (contactReduction.cuh).
__device__ Patch patchOf(const kp::gpu::HullContact& c) {
    Patch patch;
    const int n = c.count < kp::gpu::HullContact::kPoints ? c.count : kp::gpu::HullContact::kPoints;
    int chosen[kSolverPoints], open[kp::gpu::HullContact::kPoints], m = 0;
    for (int k = 0; k < n; ++k)
        if (n <= kSolverPoints || !hidden(c, n, k)) open[m++] = k;
    if (m <= kSolverPoints)
        for (int q = 0; q < m; ++q) chosen[patch.count++] = open[q];
    else {
        int deepest = open[0], far = open[0], left = -1, right = -1;
        for (int q = 1; q < m; ++q) deepest = c.separation[open[q]] < c.separation[deepest] ? open[q] : deepest;
        const kp::Vector3 origin = c.onA[deepest];
        for (int q = 1; q < m; ++q) far = (c.onA[open[q]] - origin).lengthSquare() > (c.onA[far] - origin).lengthSquare() ? open[q] : far;
        kp::Real most = 0, least = 0;
        for (int q = 0; q < m; ++q) {
            const kp::Real area = (c.onA[open[q]] - origin).cross(c.onA[far] - origin).dot(c.normal);
            if (area > most) most = area, left = open[q];
            if (area < least) least = area, right = open[q];
        }
        for (int k : {deepest, far, left, right})
            if (k >= 0 && (patch.count == 0 || chosen[patch.count - 1] != k)) chosen[patch.count++] = k;
    }
    patch.normal = c.normal;
    for (int q = 0; q < patch.count; ++q)
        patch.onA[q] = c.onA[chosen[q]], patch.onB[q] = c.onB[chosen[q]], patch.separation[q] = c.separation[chosen[q]], patch.id[q] = c.id[chosen[q]];
    return patch;
}

// Площадка в осях кусков пары при позах A и B; поза B в осях A — опора проверки stillValid.
__device__ LocalPatch localOf(const Patch& p, const kp::Transform& A, const kp::Transform& B) {
    LocalPatch l;
    l.normal = A.orientation.rotateInverse(p.normal), l.count = p.count;
    for (int q = 0; q < p.count; ++q)
        l.onA[q] = A.orientation.rotateInverse(p.onA[q] - A.position), l.onB[q] = B.orientation.rotateInverse(p.onB[q] - B.position), l.id[q] = p.id[q];
    l.shift = A.orientation.rotateInverse(B.position - A.position), l.turn = A.orientation.conjugate() * B.orientation;
    return l;
}

// Путь переноса площадки (H133): функции встраиваются, циклы по точкам — до постоянной kSolverPoints с проверкой внутри. Так
// массивы площадки и пары остаются в регистрах; с границей q < count они уходили в стек нити — в память карты.

// Постоянная площадка в нынешних позах: точки — вместе со своими телами, нормаль — с телом A, зазор — вдоль неё.
__device__ __attribute__((always_inline)) Patch worldOf(const LocalPatch& l, const kp::Transform& A, const kp::Transform& B) {
    Patch p;
    p.normal = A.orientation.rotate(l.normal), p.count = l.count;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < l.count) {
            p.onA[q] = A.position + A.orientation.rotate(l.onA[q]), p.onB[q] = B.position + B.orientation.rotate(l.onB[q]);
            p.separation[q] = p.normal.dot(p.onB[q] - p.onA[q]), p.id[q] = l.id[q];
        }
    return p;
}

// Годится ли площадка: с тех пор, как её нашёл поиск, каждая её точка тела B сдвинулась в осях A меньше tolerance, и поворот B в
// осях A сдвинул точку на расстоянии reach (охват меньшего куска) меньше tolerance: 2 reach sin(θ / 2). Без второго условия
// площадка из одной точки не видела поворота вокруг неё — тело опиралось углом, и остальные углы уходили в соседа без контакта (H149).
__device__ __attribute__((always_inline)) bool stillValid(const LocalPatch& l, const kp::Transform& A, const kp::Transform& B, kp::Real tolerance, kp::Real reach) {
    const kp::Vector3 shift = A.orientation.rotateInverse(B.position - A.position);
    const kp::Quaternion turn = A.orientation.conjugate() * B.orientation, turned = l.turn.conjugate() * turn;
    if (4 * reach * reach * (turned.x * turned.x + turned.y * turned.y + turned.z * turned.z) >= tolerance * tolerance) return false;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < l.count && ((shift + turn.rotate(l.onB[q])) - (l.shift + l.turn.rotate(l.onB[q]))).lengthSquare() >= tolerance * tolerance) return false;
    return true;
}

// Счётчик площадок без поиска — по полосам: нити одного блока (128 подряд) пишут в свою полосу, полосы лежат в разных строках
// кэша — на процессоре потоки иначе толкаются на одном слове. Полоса пары at — в counters после первой строки; сумму полос
// берёт отчёт (CubeSystem::report).
constexpr int kStripes = 64, kStripe = 16; // полос и чисел в полосе
__device__ __attribute__((always_inline)) int* stripeOf(int* counters, int at) {
    return counters + kStripe * (1 + (at >> 7 & (kStripes - 1)));
}

// Перекрытие точки depth — в счёт отчёта: deepest[0] — наибольшее (биты float), deepest[1] — число точек глубже 5 мм; frames —
// за сколько кадров точка идёт в счёт.
__device__ __attribute__((always_inline)) void noteDepth(unsigned* deepest, kp::Real depth, unsigned frames = 1) {
    if (depth <= 0) return;
    unsigned bits;
    __builtin_memcpy(&bits, &depth, sizeof(bits));
    if (bits > __atomic_load_n(deepest, __ATOMIC_RELAXED)) __atomic_fetch_max(deepest, bits, __ATOMIC_RELAXED); // запись — только у рекорда
    if (depth > kp::Real(0.005)) __atomic_fetch_add(deepest + 1, frames, __ATOMIC_RELAXED);
}

// Перекрытие точки q решённой пары — как его считает решатель: запись точки хранит плечи и остаток зазора.
__device__ __attribute__((always_inline)) kp::Real depthOf(const SolverPair& pair, int q) {
    return -pair.points[q].baseSeparation - pair.normal.dot(pair.points[q].anchorB - pair.points[q].anchorA);
}

// Точки пары из площадки c: плечи, сближение в миг касания (холодная запись, approachAt); перекрытия — в счёт отчёта
// (noteDepth). Центр трения — среднее плеч с
// весом clamp(2 − s / τ, 1e-10, 1): точки дальше двух запасов почти не сдвигают его (Box3D, «C0 friction center decay»).
__device__ __attribute__((always_inline)) void preparePoints(const PairBodies& s, const Patch& c, kp::Vector3 xA, kp::Vector3 xB, kp::Real tau, kp::Vector3 gravity,
                                                              SolverPair& p, PairExtra& extra, unsigned* deepest) {
    kp::Real total = 0;
    const kp::Real pull = pullOf(s, p.normal, gravity);
    p.centerA = p.centerB = {};
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        PointExtra& cold = extra.points[q];
        point.anchorA = c.onA[q] - xA, point.anchorB = c.onB[q] - xB;
        point.baseSeparation = c.separation[q] - p.normal.dot(point.anchorB - point.anchorA);
        cold.relativeVelocity = approachAt(velocityAt(s, point.anchorA, point.anchorB).dot(p.normal), c.separation[q], pull);
        point.normalImpulse = cold.totalNormalImpulse = cold.restitutionImpulse = 0, cold.id = c.id[q];
        const kp::Real raw = 2 - c.separation[q] / tau, weight = raw > 1 ? kp::Real(1) : raw < kp::Real(1e-10) ? kp::Real(1e-10) : raw;
        p.centerA += weight * point.anchorA, p.centerB += weight * point.anchorB, total += weight;
        noteDepth(deepest, -c.separation[q]);
    }
    p.centerA = (1 / total) * p.centerA, p.centerB = (1 / total) * p.centerB;
}

// Пара решателя тел кусков i и j из площадки c; материал пары — как у Box3D: трение — среднее геометрическое, отскок —
// наибольший.
__device__ __attribute__((always_inline)) void preparePair(const kp::gpu::RigidArrays& b, int i, int j, const Patch& c, const kp::gpu::CubeConstants& k, SolverPair& p,
                                                            PairExtra& extra, unsigned* deepest) {
    const int bodyA = b.bodyOf[i], bodyB = b.bodyOf[j];
    p.a = bodyA, p.b = bodyB, p.count = c.count > 0 ? c.count : 0;
    p.friction = kp::sqrt(b.friction[i] * b.friction[j]), p.restitution = b.restitution[i] > b.restitution[j] ? b.restitution[i] : b.restitution[j];
    p.frictionImpulse[0] = p.frictionImpulse[1] = p.twistImpulse = 0;
    if (p.count == 0) return;
    p.normal = c.normal;
    const PairBodies s{b.state[bodyA], b.state[bodyB]};
    preparePoints(s, c, b.position[bodyA], b.position[bodyB], k.speculative, k.gravity, p, extra, deepest);
}

// Пара кусков (i, j) прошлого кадра: пары тела куска i в нём — номера first … first + count (пары пишет тело с меньшим
// номером в обоих кадрах). Ответ — её номер, −1 — такой не было. Касалась ли она (была ли среди решённых) — slotOf[номер] ≥ 0.
__device__ int previousOf(const LocalPatch* patches, int first, int count, int i, int j) {
    for (int m = first; m < first + count; ++m)
        if (patches[m].b == j && patches[m].a == i) return m;
    return -1;
}

// Тёплый старт между кадрами (Box3D b3PrepareContactsTask): точке — нормальный импульс точки прошлого кадра с тем же
// номером; паре — её импульс трения (вектором в мире — на новые касательные) и кручения.
__device__ __attribute__((always_inline)) void carryImpulses(SolverPair& p, const PairExtra& extra, const SolverPair& old, const PairExtra& oldExtra) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
#pragma unroll
        for (int r = 0; r < kSolverPoints; ++r)
            if (q < p.count && r < old.count && oldExtra.points[r].id == extra.points[q].id) p.points[q].normalImpulse = old.points[r].normalImpulse;
    const kp::Vector3 oldTangent = tangentOf(old.normal), tangent = tangentOf(p.normal);
    const kp::Vector3 f = old.frictionImpulse[0] * oldTangent + old.frictionImpulse[1] * oldTangent.cross(old.normal);
    p.frictionImpulse[0] = f.dot(tangent), p.frictionImpulse[1] = f.dot(tangent.cross(p.normal)), p.twistImpulse = old.twistImpulse;
}

} // namespace

// Точки контакта пары k и её подготовка. Запас — путь возможного сближения тел за кадр dt поверх speculative, не больше maxMargin.
// Прошлый кадр, нужный этому: площадки пар по номерам (patches), решённые пары по цветам (solved — их перезапишет только
// раскраска этого кадра, после точек), места пар среди них (slotOf), номера пар каждого тела (first, count), цвета пар.
struct PreviousFrame {
    const LocalPatch* patches;
    const SolverPair* solved;
    const PairExtra* solvedExtra;
    const int *slotOf, *first, *count;
    const int* color; // цвет пары по номеру — постоянная раскраска простых тел
};

// Пара этого кадра: где лежит она сама, её площадка в осях тел и признаки (found, patches, active, slotOf, inherited — по
// номеру пары).
struct PairOutput {
    SolverPair* found;
    PairExtra* foundExtra;
    LocalPatch* patches;
    int *active, *slotOf;
    int* inherited; // цвет пары в прошлом кадре; −1 — пара новая
    unsigned* deepest;
};

// Пара решателя из площадки; у пары, касавшейся в прошлом кадре (m — её номер в нём, −1 — нет), — её импульсы и цвет.
__device__ __attribute__((always_inline)) void finishPair(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const PreviousFrame& previous,
                                                           const PairOutput& out, int at, int i, int j, int m, const Patch& patch) {
    SolverPair& pair = out.found[at];
    preparePair(b, i, j, patch, k, pair, out.foundExtra[at], out.deepest);
    if (m >= 0 && k.carry) carryImpulses(pair, out.foundExtra[at], previous.solved[previous.slotOf[m]], previous.solvedExtra[previous.slotOf[m]]);
    out.active[at] = pair.count > 0, out.inherited[at] = m >= 0 ? previous.color[m] : -1;
}

// Пара двух стоящих тел (спят или неподвижны): позы те же, что в прошлом кадре, — её площадка, а у касавшейся (touched) и
// решённая пара с импульсами, копией: пересчёт дал бы те же числа, а импульс трения уплывал бы от проекции на касательные.
__device__ __attribute__((always_inline)) void keepPair(const PreviousFrame& previous, const PairOutput& out, int at, int m, bool touched, int* counters) {
    out.patches[at] = previous.patches[m], out.inherited[at] = touched ? previous.color[m] : -1;
    if (!touched) return;
    const SolverPair pair = previous.solved[previous.slotOf[m]];
    out.found[at] = pair, out.foundExtra[at] = previous.solvedExtra[previous.slotOf[m]], out.active[at] = pair.count > 0;
    __atomic_fetch_add(stripeOf(counters, at), 1, __ATOMIC_RELAXED); // площадок без поиска
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < pair.count) noteDepth(out.deepest, depthOf(pair, q));
}

// Отчёту — счёт кадра (colored, count пар), который frames кадров повторялся без пересчёта (CubeSystem::step): перекрытия точек
// и площадки без поиска (reused) — те же числа, что дал бы keepPair в каждом из них.
extern "C" __global__ void cubeRepeatDepths(const SolverPair* colored, int count, unsigned frames, unsigned* deepest, int* reused) {
    const int slot = threadNumber();
    if (slot >= count) return;
    if (slot == 0) __atomic_fetch_add(reused, int(frames) * count, __ATOMIC_RELAXED);
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < colored[slot].count) noteDepth(deepest, depthOf(colored[slot], q), frames);
}

// Скорость, с которой куски i и j могут сойтись за кадр, м/с: скорость сближения в начале кадра |v_j − v_i| или, если она больше,
// сумма движений каждого тела в сторону другого (between — от центра куска i к центру j) — другое тело может встать внутри
// кадра. Кубы колонны падают с одной скоростью: скорость сближения нулевая, нижний встаёт на стопку, и следующий входил в него без
// контакта (H146). К ним — вращение по охвату. Направление — по центрам кусков: у длинной плиты с грузом над её краем оно неточно.
__device__ kp::Real approachOf(const kp::gpu::RigidArrays& b, int i, int j, kp::Vector3 between) {
    const kp::gpu::SolverState &a = b.state[b.bodyOf[i]], &c = b.state[b.bodyOf[j]];
    const kp::Real apart = between.length(), forth = apart > 0 ? a.velocity.dot(between) / apart : 0, back = apart > 0 ? -c.velocity.dot(between) / apart : 0;
    const kp::Real halted = (forth > 0 ? forth : 0) + (back > 0 ? back : 0), closing = (c.velocity - a.velocity).length();
    return (closing > halted ? closing : halted) + a.spin.length() * reachOf(b, i) + c.spin.length() * reachOf(b, j);
}

// Поиск площадки (hullContactOf, тот же код, что у CPU, с осью прошлого кадра axis) и четыре точки из найденных; площадка в
// осях тел и ось этого кадра — в local. Запас поиска — путь возможного сближения тел за кадр dt (approachOf) поверх speculative,
// не больше maxMargin.
__device__ Patch searchPatch(const kp::gpu::RigidArrays& b, const kp::gpu::HullArrays& hulls, const kp::gpu::CubeConstants& k, int i, int j, kp::Real dt,
                             const kp::Transform& A, const kp::Transform& B, AxisCache axis, LocalPatch& local) {
    const kp::Real path = k.speculative + dt * approachOf(b, i, j, B.position - A.position), margin = path < k.maxMargin ? path : k.maxMargin;
    kp::gpu::HullContact contact;
    if (isRound(hulls.shapes[b.shapeOf[i]]) || isRound(hulls.shapes[b.shapeOf[j]])) roundContactOf(hulls, b.shapeOf[i], A, b.shapeOf[j], B, margin, contact), axis = {};
    else hullContactOf(hullOf(hulls, b.shapeOf[i]), A, hullOf(hulls, b.shapeOf[j]), B, margin, k.touching, k.boundary, k.recycle, contact, axis);
    const Patch patch = patchOf(contact);
    local = localOf(patch, A, B), local.a = i, local.b = j, local.axis = axis;
    return patch;
}

// Площадка пары и пара решателя: площадка пары, касавшейся в прошлом кадре, пока годится (stillValid), переносится в новые
// позы без поиска, иначе — поиск с осью прошлого кадра (есть и у пар без точек). Перенос и поиск — в одном ядре: отдельные
// проходы читали бы разбросанные данные прошлого кадра дважды.
extern "C" __global__ void cubeManifolds(kp::gpu::RigidArrays b, kp::gpu::HullArrays hulls, kp::gpu::CubeConstants k, const int* pairs, const int* pairStart,
                                         const int* pairsOf, int capacity, kp::Real dt, PreviousFrame previous, PairOutput out, int* counters) {
    const int at = threadNumber();
    if (at >= capacity) return;
    out.active[at] = 0, out.slotOf[at] = -1;
    if (at >= pairStart[b.dynamicPieces - 1] + pairsOf[b.dynamicPieces - 1]) return;
    const int i = pairs[2 * at], j = pairs[2 * at + 1];
    const int first = b.firstPiece[b.bodyOf[i]]; // пары тела — у его первого куска
    const int m = previousOf(previous.patches, previous.first[first], previous.count[first], i, j), touched = m >= 0 && previous.slotOf[m] >= 0 ? m : -1;
    if (m >= 0 && restsOf(b, b.bodyOf[i]) && restsOf(b, b.bodyOf[j])) // тела стоят: пара — как в прошлом кадре, без счёта
        return keepPair(previous, out, at, m, touched >= 0, counters);
    const kp::Transform A{b.piecePosition[i], b.pieceOrientation[i]}, B{b.piecePosition[j], b.pieceOrientation[j]}; // i, j — куски
    LocalPatch& local = out.patches[at];
    const kp::Real reachI = b.halfExtent[i].length(), reachJ = b.halfExtent[j].length();
    const bool rolls = isRound(hulls.shapes[b.shapeOf[i]]) || isRound(hulls.shapes[b.shapeOf[j]]); // точка катящегося шара уходит с телом: площадка — заново
    if (touched >= 0 && !rolls && stillValid(previous.patches[m], A, B, k.recycle, reachI < reachJ ? reachI : reachJ)) { // у каждой ветки своя площадка: перенос — в регистрах
        __atomic_fetch_add(stripeOf(counters, at), 1, __ATOMIC_RELAXED); // площадок без поиска
        local = previous.patches[m];
        finishPair(b, k, previous, out, at, i, j, touched, worldOf(local, A, B));
    } else
        finishPair(b, k, previous, out, at, i, j, touched, searchPatch(b, hulls, k, i, j, dt, A, B, m >= 0 ? previous.patches[m].axis : AxisCache{}, local));
}
