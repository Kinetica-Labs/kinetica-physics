// Шаг 3 кадра — раскраска пар (Box3D constraint_graph.c). У пар одного цвета нет общих подвижных тел: нить на пару решает их
// одновременно, и от порядка внутри цвета ответ не зависит. Пара держит прошлый цвет, пока касание длится, новые красятся
// раундами; затем пары встают на места подряд по цветам.

namespace {

// Цвет переполнения: у тела заняты все 64 цвета (составные тела — десятки пар кусков с одним соседом). Его пары решает одна
// нить по очереди, в порядке номеров (Box3D: overflow constraints, solver.c).
constexpr int kOverflow = 64;
constexpr int kMaxRounds = 255; // как в CubeSystem.cpp: раунд с этим номером отправляет неокрашенные пары в переполнение
constexpr int kColorSlots = kOverflow + 1; // счётчики по цветам: 64 цвета и переполнение

} // namespace

// Отмеченные номера — подряд в list (по префиксной сумме признаков flag), их число — в total.
extern "C" __global__ void cubeCompact(const int* flag, const int* start, int capacity, int* list, int* total) {
    const int k = threadNumber();
    if (k >= capacity) return;
    if (flag[k]) list[start[k]] = k;
    if (k == capacity - 1) *total = start[k] + flag[k];
}

// Пар в группе g: группы — куски списка пар с точками подряд, head — их начала.
__device__ int groupSize(const int* head, int g, int groups, int active) {
    return (g + 1 < groups ? head[g + 1] : active) - head[g];
}

// Постоянная раскраска (Box3D constraint_graph.c: пара остаётся в своём цвете, пока касание длится): пара, касавшаяся и
// в прошлом кадре, берёт прошлый цвет и занимает его у своих тел. Прошлая раскраска была верной, поэтому у двух таких пар
// одного тела цвета разные; новые пары (−1) красятся раундами вокруг занятых цветов. keep = 0 — все группы красятся заново:
// у составных тел цепочки групп растут и тают с каждым кадром, и держать прежний цвет значит держать длинные врозь (H138).
// Цвет занимают только тела с массой (их massive): ведомому телу решатель скорость не пишет, и его пары цветом не спорят.
extern "C" __global__ void cubeInheritColors(const int* list, int count, const int* inherited, const void* solverPairs, int massive, int keep, int* color,
                                             unsigned long long* used) {
    const int p = threadNumber();
    if (p >= count) return;
    const int c = keep && inherited[list[p]] < kOverflow ? inherited[list[p]] : -1; // переполнение красится заново
    color[p] = c;
    if (c < 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    __atomic_fetch_or(&used[pair.a], 1ull << c, __ATOMIC_RELAXED);
    if (pair.b < massive) __atomic_fetch_or(&used[pair.b], 1ull << c, __ATOMIC_RELAXED);
}

// Заявки и занятые цвета тел — с начала кадра: ключи прошлого кадра с большими раундами иначе перебивали бы новые.
extern "C" __global__ void cubeClearClaims(unsigned long long* claim, unsigned long long* used, int dynamic) {
    const int i = threadNumber();
    if (i < dynamic) claim[i] = 0, used[i] = 0;
}

// Ключ заявки группы p в раунде round: раунд, длина её цепочки (size пар, классом — двоичным логарифмом), приоритет — хэш
// тел (Luby, 1986: случайный порядок даёт мало раундов), номер. Ключ сравнивается наибольшим: заявки прошлых раундов меньше
// и затираются без сброса. Длинные цепочки ходят первыми и собираются в первых цветах: запуск цвета длится как его самая
// длинная цепочка, так что проход решателя — сумма самых длинных цепочек по цветам, и она не меньше числа пар у самого
// занятого тела (все его пары — в разных цветах; сверху у мультиграфа ⌊3Δ/2⌋ — Shannon, 1949). Жадная раскраска по убыванию
// веса — приближение этой задачи (max-edge-coloring: Lucarelli, Milis, Paschos, 2009; H138).
// У простых тел длина у всех 1 — порядок прежний.
__device__ unsigned long long claimKey(int round, int size, int a, int b, int p) {
    unsigned h = unsigned(a) * 0x9E3779B1u ^ unsigned(b) * 0x85EBCA77u;
    h ^= h >> 15, h *= 0x2C1B3C6Du, h ^= h >> 12;
    const int log = 31 - __builtin_clz(unsigned(size)), length = log < 7 ? log : 7; // класс длины цепочки: 1, 2–3, 4–7, …, от 128
    return static_cast<unsigned long long>(round + 1) << 56 | static_cast<unsigned long long>(length) << 53 | static_cast<unsigned long long>(h >> 3) << 24 |
           static_cast<unsigned long long>(p);
}

// Раунд раскраски, ход 1: неокрашенная пара выбирает наименьший цвет, свободный у обоих её тел с массой (used — маски
// занятых цветов), и заявляет тела. Раунды решают только, кто из соседей ходит; цвет — жадный, поэтому цветов не больше
// наибольшего числа пар у тела плюс один, а не столько, сколько раундов (Gebremedhin, Manne, 2000).
extern "C" __global__ void cubeClaim(const int* list, int count, const int* color, const void* solverPairs, int massive, int round, const int* head, int active,
                                     unsigned long long* claim, const unsigned long long* used, int* chosen) {
    const int p = threadNumber();
    if (p >= count || color[p] >= 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    const unsigned long long taken = used[pair.a] | (pair.b < massive ? used[pair.b] : 0ull);
    chosen[p] = ~taken == 0 ? 64 : __builtin_ctzll(~taken);
    const unsigned long long key = claimKey(round, groupSize(head, p, count, active), pair.a, pair.b, p);
    __atomic_fetch_max(&claim[pair.a], key, __ATOMIC_RELAXED);
    if (pair.b < massive) __atomic_fetch_max(&claim[pair.b], key, __ATOMIC_RELAXED);
}

// Ход 2: пара, чей ключ остался у обоих тел, получает выбранный цвет и занимает его у тел; остальные — в uncolored. Два
// победителя раунда общих тел не имеют, поэтому их цвета не спорят. Шестьдесят четыре занятых цвета — переполнение (kOverflow):
// маски только растут, так что пара уйдёт туда в любом раунде. Туда же — все, кто не окрашен к раунду kMaxRounds.
extern "C" __global__ void cubeTakeColor(const int* list, int count, int* color, const void* solverPairs, int massive, int round, const int* head, int active,
                                         const unsigned long long* claim, unsigned long long* used, const int* chosen, int* uncolored) {
    const int p = threadNumber();
    if (p >= count || color[p] >= 0) return;
    const SolverPair& pair = static_cast<const SolverPair*>(solverPairs)[list[p]];
    const unsigned long long key = claimKey(round, groupSize(head, p, count, active), pair.a, pair.b, p);
    if (chosen[p] == kOverflow || round == kMaxRounds) color[p] = kOverflow;
    else if (claim[pair.a] == key && (pair.b >= massive || claim[pair.b] == key)) {
        color[p] = chosen[p];
        __atomic_fetch_or(&used[pair.a], 1ull << chosen[p], __ATOMIC_RELAXED);
        if (pair.b < massive) __atomic_fetch_or(&used[pair.b], 1ull << chosen[p], __ATOMIC_RELAXED);
    } else __atomic_fetch_add(uncolored, 1, __ATOMIC_RELAXED);
}

// Группа пар — пары одной пары тел, подряд в списке пар с точками (cubePairWrite): начало — где пара тел (a, b) сменилась.
// Красится и решается группа целиком: её пары решает одна нить по очереди. У простых тел группа — одна пара.
extern "C" __global__ void cubeGroupStarts(const int* list, int count, const void* solverPairs, int* flag) {
    const int p = threadNumber();
    if (p >= count) return;
    const SolverPair* pairs = static_cast<const SolverPair*>(solverPairs);
    const SolverPair& here = pairs[list[p]];
    flag[p] = p == 0 || here.a != pairs[list[p - 1]].a || here.b != pairs[list[p - 1]].b;
}

// Номер первой пары каждой группы (head — места начал групп в списке, cubeCompact): по нему группа красится.
extern "C" __global__ void cubeGroupLeaders(const int* list, const int* head, int groups, int* leader) {
    const int g = threadNumber();
    if (g < groups) leader[g] = list[head[g]];
}

#ifdef KP_HOST_KERNELS
// Пар и групп каждого цвета среди групп [from, last) — в pairs и count (обнулены вызывающим); переполнение — только если withOverflow.
__device__ void tallyColors(int from, int last, int groups, int active, const int* head, const int* color, bool withOverflow, int* pairs, int* count) {
    for (int g = from; g < last; ++g)
        if (withOverflow || color[g] != kOverflow) pairs[color[g]] += groupSize(head, g, groups, active), ++count[color[g]];
}
#endif

// Пар и групп каждого цвета: colorCount[c] — пар, colorCount[kColorSlots + c] — групп.
extern "C" __global__ void cubeColorCount(int groups, int active, const int* head, const int* color, int* colorCount) {
#ifdef KP_HOST_KERNELS
    int first, last;
    if (!blockRange(groups, first, last)) return;
    int pairs[kColorSlots] = {}, count[kColorSlots] = {};
    tallyColors(first, last, groups, active, head, color, true, pairs, count);
    for (int c = 0; c < kColorSlots; ++c)
        if (count[c] > 0) __atomic_fetch_add(&colorCount[c], pairs[c], __ATOMIC_RELAXED), __atomic_fetch_add(&colorCount[kColorSlots + c], count[c], __ATOMIC_RELAXED);
#else
    const int g = threadNumber();
    if (g >= groups) return;
    __atomic_fetch_add(&colorCount[color[g]], groupSize(head, g, groups, active), __ATOMIC_RELAXED);
    __atomic_fetch_add(&colorCount[kColorSlots + color[g]], 1, __ATOMIC_RELAXED);
#endif
}

// Группа g — на места first … first + size − 1 цвета c, её запись в groupSlots — на место at (у переполнения записи нет: at < 0).
__device__ void placeGroup(const int* list, const int* head, int g, int c, int size, int first, int at, int* slotOf, int* pairColor, int* groupSlots,
                           int* pairOfSlot, int* chain) {
    if (at >= 0) groupSlots[2 * at] = first, groupSlots[2 * at + 1] = size;
    for (int k = 0; k < size; ++k) {
        const int pair = list[head[g] + k];
        slotOf[pair] = first + k, pairColor[pair] = c, pairOfSlot[first + k] = pair, chain[first + k] = size;
    }
}

// Места пар подряд по цветам: соседние нити решателя прочтут соседние пары одним куском памяти, а не разбросанные по всему
// списку. Место внутри цвета раздаётся атомарно: у пар одного цвета нет общих подвижных тел, и от порядка их решения ответ
// не зависит. slotOf[номер] и pairColor[номер] — место и цвет пары: по ним её найдут тёплый старт и раскраска следующего кадра.
// Группа — кусок мест подряд длиной в её пары; groupSlots — начало и число пар групп, по цветам (colorStart[kColorSlots + c] —
// первая группа цвета c), — по ним cubeSolveGroups берёт группу; chain — число пар группы у каждого её места (cubeSolvePairs). Группы переполнения решаются по очереди — их места по порядку
// номеров: overflowRank — префиксная сумма их пар.
// У процессора блок сперва считает пары и группы своих цветов, берёт места каждого цвета одной прибавкой и раздаёт их по порядку.
extern "C" __global__ void cubeColorScatter(const int* list, int groups, int active, const int* head, const int* color, const int* colorStart, int* colorFill,
                                            const int* overflowRank, int* slotOf, int* pairColor, int* groupSlots, int* pairOfSlot, int* chain) {
#ifdef KP_HOST_KERNELS
    int from, last;
    if (!blockRange(groups, from, last)) return;
    int pairs[kColorSlots] = {}, count[kColorSlots] = {};
    tallyColors(from, last, groups, active, head, color, false, pairs, count);
    for (int c = 0; c < kColorSlots; ++c)
        if (count[c] > 0)
            pairs[c] = colorStart[c] + __atomic_fetch_add(&colorFill[c], pairs[c], __ATOMIC_RELAXED),
            count[c] = colorStart[kColorSlots + c] + __atomic_fetch_add(&colorFill[kColorSlots + c], count[c], __ATOMIC_RELAXED);
    for (int g = from; g < last; ++g) {
        const int c = color[g], size = groupSize(head, g, groups, active);
        if (c == kOverflow) placeGroup(list, head, g, c, size, colorStart[c] + overflowRank[g], -1, slotOf, pairColor, groupSlots, pairOfSlot, chain);
        else placeGroup(list, head, g, c, size, pairs[c], count[c]++, slotOf, pairColor, groupSlots, pairOfSlot, chain), pairs[c] += size;
    }
#else
    const int g = threadNumber();
    if (g >= groups) return;
    const int c = color[g], size = groupSize(head, g, groups, active);
    const int first = colorStart[c] + (c == kOverflow ? overflowRank[g] : __atomic_fetch_add(&colorFill[c], size, __ATOMIC_RELAXED));
    const int at = c == kOverflow ? -1 : colorStart[kColorSlots + c] + __atomic_fetch_add(&colorFill[kColorSlots + c], 1, __ATOMIC_RELAXED);
    placeGroup(list, head, g, c, size, first, at, slotOf, pairColor, groupSlots, pairOfSlot, chain);
#endif
}

// Пар группы в переполнении (иначе 0) — для мест по порядку (cubeColorScatter).
extern "C" __global__ void cubeOverflowFlags(int groups, int active, const int* head, const int* color, int* flag) {
    const int g = threadNumber();
    if (g < groups) flag[g] = color[g] == kOverflow ? groupSize(head, g, groups, active) : 0;
}

// Пары — на свои места, нить на четырёхбайтовое слово: соседние нити варпа пишут соседние слова одной пары, а не 32
// разбросанные пары мелкими порциями.
extern "C" __global__ void cubeCopyPairs(const int* list, int count, const int* slotOf, const unsigned* found, unsigned* colored, int words) {
#ifdef KP_HOST_KERNELS
    // У процессора блок считает одна нить (blockwise в HostKernels.cpp): записи целиком, чьё первое слово попало в блок, — без
    // деления и двух чтений номеров на каждое слово.
    if (threadIdx.x != 0) return;
    const long long start = static_cast<long long>(blockIdx.x) * blockDim.x, end = start + blockDim.x;
    for (long long p = (start + words - 1) / words; p < count && p * words < end; ++p) {
        const int k = list[p];
        __builtin_memcpy(colored + static_cast<long long>(slotOf[k]) * words, found + static_cast<long long>(k) * words, sizeof(unsigned) * size_t(words));
    }
#else
    const long long t = static_cast<long long>(blockIdx.x) * blockDim.x + threadIdx.x;
    if (t >= static_cast<long long>(count) * words) return;
    const int p = int(t / words), word = int(t % words), k = list[p];
    colored[static_cast<long long>(slotOf[k]) * words + word] = found[static_cast<long long>(k) * words + word];
#endif
}
