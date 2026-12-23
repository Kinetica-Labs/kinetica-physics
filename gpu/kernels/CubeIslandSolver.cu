// Малый остров — не больше kIslandPairs пар — решается целиком в общей памяти блоком из одного варпа (A2a,
// docs/reports/gpu-avbd-roadmap-2026-11-26.md): тела и пары читаются из памяти карты раз за кадр, а не на каждом из 24 проходов
// (граница Хонга — Кунга). Пары острова идут по цветам той же раскраски, что у прохода по всей карте, — у пар одного цвета нет
// общих тел, поэтому ответ тот же бит в бит.

namespace {

// Блок острова: у карты — варп из 32 нитей (лент), у процессора — одна нить, и номер ленты ей читать незачем.
#ifdef KP_HOST_KERNELS
constexpr int kLanes = 1;
__device__ int blockLane() { return 0; }
#else
constexpr int kLanes = 32;
__device__ int blockLane() { return int(threadIdx.x); }
#endif
constexpr int kIslandPairs = 32;                  // пар пачки островов — по нити на пару (H128: несколько островов на варп)
constexpr int kIslandBodies = 2 * kIslandPairs + 1; // подвижных тел пачки — не больше 64 (набирает процессор) и одна запись всех
                                                    // неподвижных: у них одно состояние (CubeSystem проверяет, что они не движутся)

// Пачки малых островов (H128): тела и места пар островов пачки в colored лежат подряд — пачка решается как один остров (пары
// одного цвета из разных островов независимы); начала и числа — по номерам пачек; цвет каждого места.
struct IslandLists {
    const int *bodies, *bodyStart, *bodyCount, *pairs, *pairStart, *pairCount, *slotColor;
    const int* pairOfSlot; // номер пары на месте: порядок пар острова — по нему, места внутри цвета раздаются наперегонки
};

// Записи в общей памяти с нечётным числом четырёхбайтовых слов (тело — 21, пара — 81 во float): нити варпа, читающие одно поле
// разных записей, попадают в разные банки, а не в два из 32 (H128).
struct PaddedState {
    kp::gpu::SolverState state;
    std::uint32_t pad;
};

struct IslandBodies { // в общей памяти острова: ведомое тело — член острова, свои цвета ему даёт recolor
    PaddedState* body;
    int dynamic, massive;
    __device__ kp::gpu::SolverState& operator[](int i) const { return body[i].state; }
};

// Остров в общей памяти: тела (подвижные, за ними неподвижные из его пар), пары по возрастанию места — это порядок цветов.
struct IslandShared {
    PaddedState body[kIslandBodies];
    SolverPair pair[kIslandPairs];
    int global[kIslandBodies], slot[kIslandPairs], color[kIslandPairs], order[kIslandPairs];
    int support[kIslandPairs];    // пары по высоте точки касания, от пола вверх — порядок прохода по опорам (rankSupports)
    int lagging;                  // в острове есть отстающая точка: проход по опорам нужен (sweepSupports)
    unsigned used[kIslandBodies]; // занятые цвета тел при раскраске пачки заново
    int bodies, pairs;
};

// Раскраска пачки заново (H129): общая раскраска дробит остров на 10–15 цветов (цвета держатся с посадки), а колонне хватает
// двух. Пара получает наименьший цвет, не занятый её подвижными телами среди уже окрашенных, — по возрастанию места;
// order — пары по возрастанию нового цвета. Одна нить: пар не больше 32. Порядок Гаусса — Зейделя меняется — ответ уже не
// бит в бит с проходами по карте (режим общей раскраски — Settings::islandColors = false).
__device__ void recolor(IslandShared& isle) {
    for (int i = 0; i < isle.bodies; ++i) isle.used[i] = 0;
    for (int q = 0; q < isle.pairs; ++q) {
        const SolverPair& p = isle.pair[q];
        const bool both = p.b < isle.bodies;
        const unsigned taken = isle.used[p.a] | (both ? isle.used[p.b] : 0u);
        const int c = __builtin_ctz(~taken);
        isle.color[q] = c, isle.used[p.a] |= 1u << c;
        if (both) isle.used[p.b] |= 1u << c;
    }
    int at = 0;
    for (int c = 0; at < isle.pairs; ++c)
        for (int q = 0; q < isle.pairs; ++q)
            if (isle.color[q] == c) isle.order[at++] = q;
}

// Номера тел пар — местные; все неподвижные тела — одна запись за подвижными (у них одно состояние: нули и тождественный
// поворот): solvePair узнаёт её по номеру не меньше числа подвижных и только читает. Одна нить: пар не больше 32.
__device__ void localize(const kp::gpu::RigidArrays& b, IslandShared& isle) {
    const auto local = [&](int body) {
        if (body >= b.dynamic) return isle.body[isle.bodies].state = b.state[body], isle.bodies;
        for (int m = 0;; ++m)
            if (isle.global[m] == body) return m;
    };
    for (int q = 0; q < isle.pairs; ++q) isle.pair[q].b = local(isle.pair[q].b), isle.pair[q].a = local(isle.pair[q].a);
}

__device__ void loadIsland(const kp::gpu::RigidArrays& b, const SolverPair* colored, const IslandLists& lists, int island, bool fresh, IslandShared& isle) {
    const int lane = blockLane();
    if (lane == 0) isle.bodies = lists.bodyCount[island], isle.pairs = lists.pairCount[island];
    __nvvm_bar_sync(0);
    for (int i = lane; i < isle.bodies; i += kLanes) isle.global[i] = lists.bodies[lists.bodyStart[island] + i], isle.body[i].state = b.state[isle.global[i]];
#ifdef KP_HOST_KERNELS
    int mineOf[kIslandPairs], rankOf[kIslandPairs]; // то же по всем парам одной нитью: у карты лента — пара
    for (int q = 0; q < isle.pairs; ++q) mineOf[q] = lists.pairs[lists.pairStart[island] + q], isle.slot[q] = lists.pairOfSlot[mineOf[q]];
    for (int q = 0; q < isle.pairs; ++q) {
        rankOf[q] = 0;
        for (int m = 0; m < isle.pairs; ++m) rankOf[q] += isle.slot[m] < isle.slot[q];
    }
    for (int q = 0; q < isle.pairs; ++q) {
        const int mine = mineOf[q], rank = rankOf[q];
        isle.slot[rank] = mine, isle.pair[rank] = colored[mine], isle.color[rank] = lists.slotColor[mine], isle.order[rank] = rank;
    }
#else
    const int mine = lane < isle.pairs ? lists.pairs[lists.pairStart[island] + lane] : 0, key = lane < isle.pairs ? lists.pairOfSlot[mine] : 0;
    if (lane < isle.pairs) isle.slot[lane] = key;
    __nvvm_bar_sync(0);
    int rank = 0; // место пары среди пар острова по возрастанию номера пары: не зависит от того, кто первым взял место в цвете
    for (int m = 0; m < isle.pairs; ++m) rank += isle.slot[m] < key;
    __nvvm_bar_sync(0);
    if (lane < isle.pairs) isle.slot[rank] = mine, isle.pair[rank] = colored[mine], isle.color[rank] = lists.slotColor[mine], isle.order[rank] = rank;
    __nvvm_bar_sync(0);
#endif
    if (lane == 0) localize(b, isle);
    if (lane == 0 && fresh) recolor(isle);
    __nvvm_bar_sync(0);
}

__device__ void storeIsland(const kp::gpu::RigidArrays& b, SolverPair* colored, IslandShared& isle) {
    const int lane = blockLane();
    for (int i = lane; i < isle.bodies; i += kLanes) b.state[isle.global[i]] = isle.body[i].state;
    for (int each = lane; each < isle.pairs; each += kLanes) {
        SolverPair& q = isle.pair[each];
        const int localB = q.b; // неподвижное тело — прежний номер из памяти карты: у всех неподвижных одна местная запись
        q.a = isle.global[q.a], q.b = localB < isle.bodies ? isle.global[localB] : colored[isle.slot[each]].b;
        colored[isle.slot[each]] = q;
    }
}

// Порядок прохода по опорам: пары пачки по высоте точки касания против тяжести — от пола вверх, при равной высоте — по месту.
// Одна нить: пар не больше 32. Номер тела A пары — уже местный (localize).
__device__ void rankSupports(const kp::gpu::RigidArrays& b, IslandShared& isle, kp::Vector3 gravity) {
    kp::Real height[kIslandPairs];
    isle.lagging = 0;
    for (int q = 0; q < isle.pairs; ++q) {
        height[q] = -gravity.dot(b.position[isle.global[isle.pair[q].a]] + isle.pair[q].centerA);
        int at = q;
        for (; at > 0 && height[isle.support[at - 1]] > height[q]; --at) isle.support[at] = isle.support[at - 1];
        isle.support[at] = q;
    }
}

// Подшаги для острова: то же, что получают проход по всей карте и ядра скоростей и позиций. rigidTurns — шагов жёсткого решения
// нормалей на подшаг, не больше; 0 — нормали парами на пружинах.
struct IslandStep {
    SolverStep step;
    kp::Vector3 gravity;
    kp::Real h, damping, maxSpeed;
    kp::Real supportBand; // проход по опорам: отставание сближения точки за подшаг, с которого он её правит, м; 0 — прохода нет
    int substeps, restitutionIterations, warmStart, relax, recolor, rigidTurns;
    const BodyWrench* wrench; // внешние силы по номерам тел; 0 — их нет
};

// Числа точки в жёстком решении: градиент, направление шага, отклик на него.
// Строка пары жёсткого решения: градиент, направление, отклик по точкам; у процессора ещё плечи точек и сближение до касания —
// постоянные на подшаге (тела сдвигаются после решения), раз за подшаг (rigidArms): повороты на каждом шаге решения стоили ему
// 40 % кадра. Карте строка втрое длиннее обходится дороже поворотов (кадр дождя +8 %): она считает их заново.
#ifdef KP_HOST_KERNELS
constexpr bool kKeepArms = true;
#else
constexpr bool kKeepArms = false;
#endif
constexpr int kGradient = 0, kDirection = kSolverPoints, kResponse = 2 * kSolverPoints, kArmA = 3 * kSolverPoints, kArmB = 6 * kSolverPoints,
              kBias = 9 * kSolverPoints, kRow = kKeepArms ? 10 * kSolverPoints : 27; // 27 — общее решение опоры и трения (CubeGrip.h)

// Память большого острова в памяти карты (CubeSystem отводит её под rigidPairs): по kRow чисел на пару; по три числа на пару —
// место пары по порядку номеров, её цвет, место по порядку цветов; отклик тел и занятые цвета — по номеру тела; начало памяти
// пачки (−1 — пачка малых островов в общей памяти блока).
struct IslandMemory {
    kp::Real* rows;
    int* marks;
    kp::Vector3 *dv, *dw;
    unsigned long long* used;
    const int* rowStart;
};

// То же у пачки малых островов — в общей памяти блока.
struct SharedRows {
    kp::Real rows[kIslandPairs][kRow];
    kp::Vector3 dv[kIslandBodies], dw[kIslandBodies];
};

// Границы цветов острова: пары цвета r — места edge[r] … edge[r + 1]; crowded — последний цвет — переполнение: его пары делят
// тела, и ведёт их одна нить. Суммы жёсткого решения по нитям варпа.
struct IslandColors {
    int edge[kColorSlots + 1], count;
    bool crowded;
    kp::Real part[32][5], sum[5];
};

// Остров глазами решателя. Пары — по местам в порядке цветов: у пар одного цвета нет общих тел, их решают разные нити.
struct SharedIsland { // пачка малых островов в общей памяти блока
    IslandShared& isle;
    SharedRows& memory;
    PairExtra* extra;
    const kp::gpu::RigidArrays& rigid;
    __device__ kp::Quaternion* pose(int body) const { return roundPose(rigid, isle.global[body]); }
    __device__ int pairs() const { return isle.pairs; }
    __device__ SolverPair& pair(int i) const { return isle.pair[isle.order[i]]; }
    __device__ PairExtra* cold(int i) const { return extra + isle.slot[isle.order[i]]; }
    __device__ int color(int i) const { return isle.color[isle.order[i]]; }
    __device__ IslandBodies bodies() const { return {isle.body, isle.bodies, isle.bodies}; }
    __device__ int moving() const { return isle.bodies; }
    __device__ int body(int k) const { return k; }
    __device__ int global(int body) const { return isle.global[body]; }
    __device__ kp::Real* row(int i) const { return memory.rows[i]; }
    __device__ kp::Vector3& dv(int body) const { return memory.dv[body]; }
    __device__ kp::Vector3& dw(int body) const { return memory.dw[body]; }
};

struct MapIsland { // большой остров: пары и тела — на своих местах в памяти карты
    const kp::gpu::RigidArrays& rigid;
    kp::gpu::SolverState* state;
    int dynamic;
    SolverPair* colored;
    PairExtra* extra;
    const int* members; // подвижные тела острова
    int total, count;   // их число и число пар
    kp::Real* rows;
    int* marks;
    kp::Vector3 *dvOf, *dwOf;
    __device__ int pairs() const { return count; }
    __device__ SolverPair& pair(int i) const { return colored[marks[3 * i + 2]]; }
    __device__ PairExtra* cold(int i) const { return extra + marks[3 * i + 2]; }
    __device__ MapBodies bodies() const { return {state, dynamic, dynamic}; } // ведомых тел жёсткое решение не принимает
    __device__ int moving() const { return total; }
    __device__ int body(int k) const { return members[k]; }
    __device__ int global(int body) const { return body; }
    __device__ kp::Real* row(int i) const { return rows + kRow * i; }
    __device__ kp::Vector3& dv(int body) const { return dvOf[body]; }
    __device__ kp::Vector3& dw(int body) const { return dwOf[body]; }
    __device__ kp::Quaternion* pose(int body) const { return roundPose(rigid, body); }
};

// Цвета пачки малых островов: пары одного цвета идут подряд (после recolor — по возрастанию цвета).
__device__ void markColors(const SharedIsland& island, IslandColors& colors) {
    if (blockLane() == 0) {
        int count = 0;
        for (int i = 0; i < island.pairs(); ++i)
            if (i == 0 || island.color(i) != island.color(i - 1)) colors.edge[count++] = i;
        colors.edge[count] = island.pairs(), colors.count = count, colors.crowded = false;
    }
    __nvvm_bar_sync(0);
}

// Порядок и цвета большого острова: пары — по возрастанию номера (от того, кто первым взял место в цвете, не зависит), каждой —
// наименьший цвет, не занятый её подвижными телами (общая раскраска красит группы пар одной пары тел в один цвет — нитям так
// нельзя), затем пары по цветам. Место пары — работа всех нитей, цвета и раскладка — одной.
__device__ void orderIsland(const MapIsland& island, const int* slots, const int* pairOfSlot, unsigned long long* used, IslandColors& colors) {
    const int lane = blockLane(), n = island.pairs();
    for (int i = lane; i < n; i += kLanes) {
        int rank = 0;
        for (int j = 0; j < n; ++j) rank += pairOfSlot[slots[j]] < pairOfSlot[slots[i]];
        island.marks[3 * rank] = slots[i];
    }
    for (int k = lane; k < island.moving(); k += kLanes) used[island.body(k)] = 0;
    __nvvm_bar_sync(0);
    if (lane == 0) {
        int size[kColorSlots] = {};
        for (int i = 0; i < n; ++i) {
            const SolverPair& p = island.colored[island.marks[3 * i]];
            const unsigned long long taken = used[p.a] | (p.b < island.dynamic ? used[p.b] : 0ull);
            const int c = taken == ~0ull ? kOverflow : __builtin_ctzll(~taken);
            island.marks[3 * i + 1] = c, ++size[c];
            if (c < kOverflow) used[p.a] |= 1ull << c;
            if (c < kOverflow && p.b < island.dynamic) used[p.b] |= 1ull << c;
        }
        int at = 0, count = 0, place[kColorSlots];
        for (int c = 0; c < kColorSlots; ++c) {
            place[c] = at;
            if (size[c] > 0) colors.edge[count++] = at;
            at += size[c];
        }
        colors.edge[count] = n, colors.count = count, colors.crowded = size[kOverflow] > 0;
        for (int i = 0; i < n; ++i) island.marks[3 * place[island.marks[3 * i + 1]]++ + 2] = island.marks[3 * i];
    }
    __nvvm_bar_sync(0);
}

// Работа над парами по цветам: пары цвета — разом по нитям, цвета — друг за другом.
template <class Island, class Each>
__device__ void eachColor(const Island& island, const IslandColors& colors, Each&& each) {
    const int lane = blockLane();
    for (int r = 0; r < colors.count; ++r) {
        const bool alone = colors.crowded && r == colors.count - 1;
        for (int i = colors.edge[r] + (alone ? 0 : lane); i < colors.edge[r + 1] && (!alone || lane == 0); i += alone ? 1 : kLanes) each(i);
        __nvvm_bar_sync(0);
    }
}

// Работа над всеми парами разом — когда пара пишет только в своё; и над подвижными телами.
template <class Island, class Each>
__device__ void eachPair(const Island& island, Each&& each) {
    for (int i = blockLane(); i < island.pairs(); i += kLanes) each(i);
    __nvvm_bar_sync(0);
}

template <class Island, class Each>
__device__ void eachBody(const Island& island, Each&& each) {
    for (int k = blockLane(); k < island.moving(); k += kLanes) each(island.body(k));
    __nvvm_bar_sync(0);
}

// Скорости подшага: внешняя сила, затем тяжесть и затухание — порядок прохода по карте (cubeApplyForces, cubeIntegrateVelocities).
template <class Island>
__device__ void accelerate(const Island& island, const IslandStep& k) {
    const auto bodies = island.bodies();
    eachBody(island, [&](int body) {
        if (k.wrench) pushBody(bodies[body], k.wrench[island.global(body)], k.h);
        integrateVelocity(bodies[body], k.gravity, k.h, k.damping, k.maxSpeed);
    });
}

// Четыре суммы по точкам острова из pairs пар: нить карты копит свои пары (i, i + 32, …), потом нить 0 складывает нити по порядку.
// Процессор (одна нить) копит так же — пару в частичную сумму её нити, — и ответ бит в бит как у карты. Складывает он только нити с
// парами: у остальных сумма +0, а её прибавка не меняет ни числа, ни знака нуля.
constexpr int kWarpLanes = 32;
struct LaneSums {
#ifdef KP_HOST_KERNELS
    __device__ explicit LaneSums(int pairs) : lanes(pairs < 1 ? 1 : pairs < kWarpLanes ? pairs : kWarpLanes) {
        for (int t = 0; t < lanes; ++t) part[t][0] = part[t][1] = part[t][2] = part[t][3] = 0;
    }
    int lanes;
    kp::Real part[kWarpLanes][4];
    __device__ kp::Real* of(int pair) { return part[pair % kWarpLanes]; }
#else
    __device__ explicit LaneSums(int) {}
    static constexpr int lanes = kWarpLanes;
    kp::Real part[1][4] = {};
    __device__ kp::Real* of(int) { return part[0]; }
#endif
};

// Суммы нитей по порядку и наименьшее least по всем нитям — в colors.sum.
__device__ void combine(IslandColors& colors, const LaneSums& sums, kp::Real least) {
    const int lane = blockLane();
    for (int t = lane; t < sums.lanes; t += kLanes)
        for (int j = 0; j < 5; ++j) colors.part[t][j] = j < 4 ? sums.part[t - lane][j] : t == lane ? least : kp::Real(1e30);
    __nvvm_bar_sync(0);
    if (lane == 0) {
        kp::Real total[4] = {0, 0, 0, 0}, lowest = kp::Real(1e30);
        for (int t = 0; t < sums.lanes; ++t) {
            for (int j = 0; j < 4; ++j) total[j] += colors.part[t][j];
            lowest = colors.part[t][4] < lowest ? colors.part[t][4] : lowest;
        }
        for (int j = 0; j < 4; ++j) colors.sum[j] = total[j];
        colors.sum[4] = lowest;
    }
    __nvvm_bar_sync(0);
}

#include "CubeGrip.h" // опора и трение вместе — острову с тяжёлым на лёгком
#include "CubeRigidNormals.h" // нормали острова одной жёсткой задачей (Settings::rigidPairs; по умолчанию — острова до 64 пар)

// На сколько сближение точки отстаёт от цели, м/с (правило SupportNormals.cpp у процессора): цель — сближение не дальше касания
// за подшаг, при перекрытии — никакого.
__device__ kp::Real supportExcess(const PairBodies& s, const SolverPair& p, const SolverPoint& point, kp::Real inverseH) {
    const kp::Real separation = separationOf(s, p, point);
    const Arms r = armsOf(s, point.anchorA, point.anchorB);
    return -velocityAt(s, r.a, r.b).dot(p.normal) - (separation > 0 ? separation * inverseH : kp::Real(0));
}

// Точка, отстающая больше чем на lag, м/с, получает импульс, гасящий отставание целиком, без пружины. back — точки в обратном
// порядке (обратный ход прохода).
__device__ void support(PairBodies& s, SolverPair& p, kp::Real inverseH, kp::Real lag, bool back) {
    for (int k = 0; k < p.count; ++k) {
        SolverPoint& point = p.points[back ? p.count - 1 - k : k];
        const kp::Real excess = supportExcess(s, p, point, inverseH);
        if (excess <= lag) continue;
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real impulse = massAlong(s, r.a, r.b, p.normal) * excess;
        apply(s, r.a, r.b, impulse * p.normal), point.normalImpulse += impulse;
    }
}

// Проход по опорам пачки малых островов (shock propagation): пары по высоте — от пола вверх и обратно, одна нить: порядок и
// есть суть прохода, поправка нижней пары доходит до верхней за один ход. Сначала нити разом смотрят, есть ли отстающая точка:
// без неё проход ничего не меняет, а подряд он стоит 2 × пар решений — кадр стоящих колонн был дольше в 4 раза.
__device__ __attribute__((always_inline)) void sweepSupports(const SharedIsland& island, kp::Real inverseH, kp::Real band) {
    const IslandBodies bodies = island.bodies();
    const int pairs = island.pairs(), lane = blockLane();
    const kp::Real lag = band * inverseH;
    for (int each = lane; each < pairs; each += kLanes) {
        const SolverPair p = island.isle.pair[each];
        const PairBodies s{bodies[p.a], bodies[p.b]};
        for (int k = 0; k < p.count; ++k)
            if (supportExcess(s, p, p.points[k], inverseH) > lag) island.isle.lagging = 1;
    }
    __nvvm_bar_sync(0);
    for (int t = 0; t < 2 * pairs && lane == 0 && island.isle.lagging; ++t) {
        const bool back = t >= pairs;
        SolverPair& stored = island.isle.pair[island.isle.support[back ? 2 * pairs - 1 - t : t]];
        SolverPair p = stored;
        PairBodies s{bodies[p.a], bodies[p.b]};
        support(s, p, inverseH, lag, back);
        keepImpulses(stored, p);
        bodies[p.a].velocity = s.a.velocity, bodies[p.a].spin = s.a.spin;
        if (p.b < bodies.dynamic) bodies[p.b].velocity = s.b.velocity, bodies[p.b].spin = s.b.spin;
    }
    if (lane == 0) island.isle.lagging = 0;
    __nvvm_bar_sync(0);
}

// Фаза решателя пар по цветам острова.
template <class Island>
__device__ void islandPhase(const Island& island, const IslandColors& colors, int phase, const SolverStep& step) {
    const auto bodies = island.bodies();
    eachColor(island, colors, [&](int i) { solvePair(bodies, island.pair(i), island.cold(i), phase, step); });
}

// Подшаги острова и отскок: скорости, тёплый старт, нормали (толкание — или жёсткое решение и выталкивание глубоких точек),
// позиции, расслабление (у жёсткого острова — только кручение и трение: второе решение нормалей после сдвига низким островам ничего не давало, а колонну из 200 кубов роняло). supports — проход по опорам
// после толкания, перед сдвигом тел, как у процессора (SoftStep): только у пачки малых островов и только на пружинах.
#ifdef KP_HOST_KERNELS
void rigidNormalsWide(const SharedIsland& island, IslandColors& colors, const SolverStep& step, int turns); // host/WideRigid.h
#endif

// Нормали острова жёстко: у процессора пачка малых островов — на широких числах, ответ тот же.
template <class Island>
__device__ __attribute__((always_inline)) void solveRigid(const Island& island, IslandColors& colors, const SolverStep& step, int turns) {
#ifdef KP_HOST_KERNELS
    if constexpr (std::is_same<Island, SharedIsland>::value) return rigidNormalsWide(island, colors, step, turns);
#endif
    rigidNormals(island, colors, step, turns);
}

template <bool kGrip, class Island, class Supports>
__device__ void stepIsland(const Island& island, IslandColors& colors, const IslandStep& k, Supports&& supports) {
    const auto bodies = island.bodies();
    const int turns = k.rigidTurns;
    bool uneven = false;
    if constexpr (kGrip) uneven = turns > 0 && gripUneven(island, colors);
    for (int s = 0; s < k.substeps; ++s) {
        accelerate(island, k);
        if (k.warmStart) islandPhase(island, colors, 0, k.step);
        if (turns > 0) {
            // Скорости до выталкивания — в отклик тел жёсткого решения (он больше не нужен): выталкивание сдвигает только позы.
            solveRigid(island, colors, k.step, turns);
            if constexpr (kGrip)
                if (uneven) gripIsland(island, colors, k.step);
            eachBody(island, [&](int body) { island.dv(body) = bodies[body].velocity, island.dw(body) = bodies[body].spin; });
            islandPhase(island, colors, 5, k.step);
        } else islandPhase(island, colors, 1, k.step), supports();
        eachBody(island, [&](int body) {
            integratePosition(bodies[body], k.h, island.pose(body));
            if (turns > 0) bodies[body].velocity = island.dv(body), bodies[body].spin = island.dw(body);
        });
        if (k.relax && turns > 0) {
            islandPhase(island, colors, 4, k.step);
            if constexpr (kGrip)
                if (uneven) gripIsland(island, colors, k.step);
        }
        else if (k.relax) islandPhase(island, colors, 2, k.step);
    }
    for (int r = 0; r < k.restitutionIterations; ++r) islandPhase(island, colors, 3, k.step);
}

#ifdef KP_HOST_KERNELS
#include "../host/WidePairs.h" // stepWide: тот же шаг острова на пружинах, пары цвета — пачками на широких числах
#include "../host/WideRigid.h" // rigidNormalsWide: жёсткое решение пачки малых островов на широких числах
#endif

template <bool kGrip>
__device__ __attribute__((always_inline)) void solveBatch(const kp::gpu::RigidArrays& b, SolverPair* colored, PairExtra* coloredExtra, const IslandLists& lists,
                                                          const IslandStep& k, const IslandMemory& memory, IslandShared& isle, SharedRows& rows, IslandColors& colors) {
    const int batch = int(blockIdx.x), start = memory.rowStart[batch];
    if (start < 0) {
        loadIsland(b, colored, lists, batch, k.recolor != 0, isle);
        const SharedIsland island{isle, rows, coloredExtra, b};
        markColors(island, colors);
        if (k.supportBand > 0 && blockLane() == 0) rankSupports(b, isle, k.gravity);
#ifdef KP_HOST_KERNELS
        if (k.rigidTurns == 0 && k.supportBand <= 0) stepWide(island, colors, k);
        else
#endif
            stepIsland<kGrip>(island, colors, k, [&] { if (k.supportBand > 0) sweepSupports(island, k.step.inverseH, k.supportBand); });
        storeIsland(b, colored, isle);
        return;
    }
    const MapIsland island{b, b.state, b.dynamic, colored, coloredExtra, lists.bodies + lists.bodyStart[batch], lists.bodyCount[batch], lists.pairCount[batch],
                           memory.rows + kRow * start, memory.marks + 3 * start, memory.dv, memory.dw};
    orderIsland(island, lists.pairs + lists.pairStart[batch], lists.pairOfSlot, memory.used, colors);
    stepIsland<kGrip>(island, colors, k, [] {});
}

} // namespace

// Все подшаги и отскок острова — блок из одного варпа. Малый — в общей памяти блока, большой жёсткий — в памяти карты; kGrip — опора и трение вместе
// (CubeGrip.h) там, где тяжёлое тело стоит на лёгком. Два ядра, а не одно с проверкой: само присутствие общего решения в ядре замедляло
// на карте кадр любой сцены на 6–8 %. Какое запускать, известно по массам сцены (CubeSystem::m_uneven).
// solveRigid и sweepSupports встраиваются принудительно: с двумя ядрами компилятор сделал из них вызовы — ещё 5–7 % кадра.
#define KP_SOLVE_ISLANDS(name, kGrip)                                                                                                                  \
    extern "C" __global__ void name(kp::gpu::RigidArrays b, SolverPair* colored, PairExtra* coloredExtra, IslandLists lists, IslandStep k,             \
                                    IslandMemory memory) {                                                                                             \
        alignas(16) __attribute__((shared)) unsigned char raw[sizeof(IslandShared)];                                                                   \
        alignas(16) __attribute__((shared)) unsigned char rawRows[sizeof(SharedRows)];                                                                 \
        __attribute__((shared)) IslandColors colors;                                                                                                   \
        solveBatch<kGrip>(b, colored, coloredExtra, lists, k, memory, *reinterpret_cast<IslandShared*>(raw), *reinterpret_cast<SharedRows*>(rawRows), colors); \
    }
KP_SOLVE_ISLANDS(cubeSolveIslands, false)
KP_SOLVE_ISLANDS(cubeSolveUnevenIslands, true)
#undef KP_SOLVE_ISLANDS
