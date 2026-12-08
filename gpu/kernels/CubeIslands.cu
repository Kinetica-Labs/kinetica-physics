// Шаг 4 кадра — острова (Box3D island.c): тела, связанные парами с точками (неподвижное тело острова не связывает). Объединение
// множеств, затем тела и пары малых островов — подряд по островам: их решает CubeIslandSolver.cu, пары больших — проход по всей
// карте (CubeSolver.cu).

namespace {

constexpr int kAsleep = 0x7fffffff; // номер острова спящего тела (islandOf): ни малый остров, ни проходы по карте

// Корень острова — наименьший номер его тела: объединение вешает больший корень на меньший, поэтому ответ не зависит от
// порядка нитей.
__device__ int rootOf(const int* parent, int x) {
    const volatile int* p = parent;
    for (int up = p[x]; up != x; up = p[x]) x = up;
    return x;
}

__device__ void unite(int* parent, int a, int b) {
    for (;;) {
        a = rootOf(parent, a), b = rootOf(parent, b);
        if (a == b) return;
        const int low = a < b ? a : b, high = a < b ? b : a;
        int expected = high;
        if (__atomic_compare_exchange_n(&parent[high], &expected, low, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) return;
    }
}

} // namespace

// Острова кадра, шаг 1: каждое тело — свой корень; счётчики — с нуля.
extern "C" __global__ void cubeIslandReset(int* parent, int* touched, int* bodiesIn, int* pairsIn, int* islandOf, int* bodyFill, int* pairFill, int dynamic) {
    const int i = threadNumber();
    if (i < dynamic) parent[i] = i, touched[i] = 0, bodiesIn[i] = 0, pairsIn[i] = 0, islandOf[i] = -1, bodyFill[i] = 0, pairFill[i] = 0;
}

// Шаг 2: пары с точками связывают свои подвижные тела; touched — сколько таких пар у тела, loaded (со сном) — сколько из них
// несут нагрузку: с импульсом, перенесённым из прошлого кадра.
extern "C" __global__ void cubeIslandUnite(const SolverPair* colored, int count, int dynamic, int* parent, int* touched, int* loaded) {
    const int k = threadNumber();
    if (k >= count) return;
    const SolverPair& p = colored[k];
    kp::Real pressed = 0;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) pressed += q < p.count ? p.points[q].normalImpulse : kp::Real(0);
    const int carries = loaded && pressed > 0;
    __atomic_fetch_add(&touched[p.a], 1, __ATOMIC_RELAXED);
    if (carries) __atomic_fetch_add(&loaded[p.a], 1, __ATOMIC_RELAXED);
    if (p.b >= dynamic) return;
    __atomic_fetch_add(&touched[p.b], 1, __ATOMIC_RELAXED), unite(parent, p.a, p.b);
    if (carries) __atomic_fetch_add(&loaded[p.b], 1, __ATOMIC_RELAXED);
}

// Шаг 3: корень тела — сразу в parent (он и так предок: гонки безвредны); тела каждого корня.
extern "C" __global__ void cubeIslandBodies(int* parent, const int* touched, int* bodiesIn, int dynamic) {
#ifdef KP_HOST_KERNELS
    int first, last;
    if (!blockRange(dynamic, first, last)) return;
    RunSum sum{bodiesIn};
    for (int i = first; i < last; ++i)
        if (touched[i]) parent[i] = rootOf(parent, i), sum.add(parent[i], 1);
    sum.flush();
#else
    const int i = threadNumber();
    if (i >= dynamic || !touched[i]) return;
    const int r = rootOf(parent, i);
    parent[i] = r;
    __atomic_fetch_add(&bodiesIn[r], 1, __ATOMIC_RELAXED);
#endif
}

// Шаг 4: пары каждого корня и признак малого острова у корней (для нумерации островов подряд — cubeCompact). Спящий остров
// (asleep его корня, SleepKernels.cu; без сна — нулевой указатель) малым не считается: его не решает никто.
extern "C" __global__ void cubeIslandPairs(const SolverPair* colored, int count, const int* parent, int* pairsIn) {
#ifdef KP_HOST_KERNELS
    int first, last;
    if (!blockRange(count, first, last)) return;
    RunSum sum{pairsIn};
    for (int k = first; k < last; ++k) sum.add(parent[colored[k].a], 1);
    sum.flush();
#else
    const int k = threadNumber();
    if (k < count) __atomic_fetch_add(&pairsIn[parent[colored[k].a]], 1, __ATOMIC_RELAXED);
#endif
}

extern "C" __global__ void cubeIslandSmall(const int* bodiesIn, const int* pairsIn, int dynamic, int limit, const int* asleep, int* small) {
    const int i = threadNumber();
    if (i < dynamic) small[i] = bodiesIn[i] > 0 && pairsIn[i] <= limit && !(asleep && asleep[i]);
}

// Шаг 5: размеры островов по их номерам (для префиксных сумм начал).
extern "C" __global__ void cubeIslandSizes(const int* islandRoot, const int* total, const int* bodiesIn, const int* pairsIn, int dynamic, int* bodyCount, int* pairCount) {
    const int j = threadNumber();
    if (j >= dynamic) return;
    const bool in = j < *total;
    bodyCount[j] = in ? bodiesIn[islandRoot[j]] : 0, pairCount[j] = in ? pairsIn[islandRoot[j]] : 0;
}

// Шаг 6: тела малых островов — подряд по островам, номер острова тела.
extern "C" __global__ void cubeIslandScatterBodies(const int* parent, const int* touched, const int* small, const int* smallStart, const int* bodyStart, int* bodyFill,
                                                   int dynamic, int* islandOf, int* bodies) {
    const int i = threadNumber();
    if (i >= dynamic || !touched[i] || !small[parent[i]]) return;
    const int j = smallStart[parent[i]];
    islandOf[i] = j, bodies[bodyStart[j] + __atomic_fetch_add(&bodyFill[j], 1, __ATOMIC_RELAXED)] = i;
}

// Шаг 7: места пар малых островов — подряд по островам (порядок внутри — в loadIsland), признак «решается островом», цвет места;
// пар больших островов — счёт по цветам: по нему запускается проход по всей карте. Пара двух спящих тел или спящего с
// неподвижным (islandOf = kAsleep) не идёт ни туда, ни туда; у пары спящего тела с бодрствующим остров — бодрствующего.
extern "C" __global__ void cubeIslandScatterPairs(const int* list, int count, const int* pairColor, const int* slotOf, const SolverPair* colored, const int* islandOf,
                                                  int dynamic, const int* pairStart, int* pairFill, int* pairs, int* inIsland, int* slotColor, int* bigCount) {
    const auto scatter = [&](int t, int* big) {
        const int k = slotOf[list[t]], c = pairColor[list[t]], second = colored[k].b;
        const int first = islandOf[colored[k].a], j = first == kAsleep && second < dynamic ? islandOf[second] : first;
        slotColor[k] = c, inIsland[k] = j >= 0;
        if (j == kAsleep) return;
        if (j >= 0) pairs[pairStart[j] + __atomic_fetch_add(&pairFill[j], 1, __ATOMIC_RELAXED)] = k;
        else if (big) ++big[c];
        else __atomic_fetch_add(&bigCount[c], 1, __ATOMIC_RELAXED);
    };
#ifdef KP_HOST_KERNELS
    int from, last;
    if (!blockRange(count, from, last)) return;
    int big[kColorSlots] = {};
    for (int t = from; t < last; ++t) scatter(t, big);
    for (int c = 0; c < kColorSlots; ++c)
        if (big[c] > 0) __atomic_fetch_add(&bigCount[c], big[c], __ATOMIC_RELAXED);
#else
    const int t = threadNumber();
    if (t < count) scatter(t, nullptr);
#endif
}
