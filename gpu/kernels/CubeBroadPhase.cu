// Шаг 1 кадра — пары кусков (Box3D broad_phase.c). Подвижные куски лежат в двух сетках — обычные и раздутые путём за кадр;
// пара — куски разных тел, чьи мировые бруски перекрылись. Пару находит кусок с меньшим номером, её место в списке — по номеру
// соседа: порядок пар от сетки не зависит.

namespace {

// Охватывающий радиус куска p от центра масс его тела: плечо точек куска при вращении тела.
__device__ kp::Real reachOf(const kp::gpu::RigidArrays& b, int p) {
    return b.placement[p].length() + b.halfExtent[p].length();
}

// Стоит ли тело весь кадр наверняка: неподвижное или спящее и не тронутое снаружи (SleepKernels.cu).
__device__ bool restsOf(const kp::gpu::RigidArrays& b, int body) {
    return body >= b.dynamic || (b.asleep && b.asleep[body] != 0 && b.rest[body] >= 0);
}

// Соединены ли тела сочленением (RigidArrays::joined): двоичный поиск ключа пары; без сочленений — ни одного шага.
__device__ bool areJoined(const kp::gpu::RigidArrays& b, int bodyA, int bodyB) {
    const long long key = (static_cast<long long>(bodyA < bodyB ? bodyA : bodyB) << 32) | (bodyA < bodyB ? bodyB : bodyA);
    int low = 0, high = b.joinedCount;
    while (low < high) {
        const int middle = (low + high) / 2;
        if (b.joined[middle] < key) low = middle + 1;
        else high = middle;
    }
    return low < b.joinedCount && b.joined[low] == key;
}

// Могут ли тела дать пару: не соединены сочленением и не разведены фильтром (RigidArrays::filter); без фильтров в сцене
// — ни одного чтения.
__device__ bool mayPair(const kp::gpu::RigidArrays& b, int bodyA, int bodyB) {
    return !areJoined(b, bodyA, bodyB) && (!b.filter || kp::touches(b.filter[bodyA], b.filter[bodyB]));
}

// Подвижный кусок в порядке ячеек (cubeCellRecords): всё, что нужно проверке соседства, одной записью подряд — перебор соседей
// читает память ячейки подряд, а не три массива вразброс по номеру куска.
struct CellRecord {
    kp::Vector3 position, extent; // центр куска и полуразмеры его мирового бруска
    int piece, body;
};
static_assert(sizeof(kp::Real) != 4 || sizeof(CellRecord) == 32, "запись ячейки — 8 слов (CubeSystem отводит под неё столько)");

// Крупный ли кусок: брусок раздут путём за кадр больше порога (CubeSystem::fitGrid) — он в крупной сетке.
__device__ __attribute__((always_inline)) bool isLarge(kp::Vector3 e, const kp::gpu::CubeConstants& k) {
    return e.x > k.split || e.y > k.split || e.z > k.split;
}

// Ячейка куска с центром p в сводной нумерации: мелкая сетка — с нуля, крупная — после неё.
__device__ int cellOfPiece(kp::Vector3 p, kp::Vector3 e, const kp::gpu::CubeConstants& k) {
    if (!isLarge(e, k)) {
        const GridCell g = cellAt(p, k.lower, k.cell, k.nx, k.ny, k.nz);
        return (g.z * k.ny + g.y) * k.nx + g.x;
    }
    const GridCell g = cellAt(p, k.lower, k.cellLarge, k.nxLarge, k.nyLarge, k.nzLarge);
    return k.nx * k.ny * k.nz + (g.z * k.nyLarge + g.y) * k.nxLarge + g.x;
}

// Перекрылись ли бруски с центрами p, q и полуразмерами e, f: без ветвлений — у процессора сравнения идут подряд (stripOf).
__device__ __attribute__((always_inline)) bool boxesOverlap(kp::Vector3 p, kp::Vector3 e, kp::Vector3 q, kp::Vector3 f) {
    const kp::Vector3 d = p - q;
    return ((d.x < 0 ? -d.x : d.x) < e.x + f.x) & ((d.y < 0 ? -d.y : d.y) < e.y + f.y) & ((d.z < 0 ? -d.z : d.z) < e.z + f.z);
}

#if defined(KP_HOST_KERNELS) && defined(__AVX2__)
// Восемь записей ячейки разом: бит q — запись r[q] даёт пару куску i тела body с бруском (p, e), до проверки mayPair. Те же
// сравнения, что в stripOf ниже: сосед с номером больше, чужое тело, бруски перекрылись.
__attribute__((always_inline)) inline unsigned overlapsOf8(const CellRecord* r, int i, int body, kp::Vector3 p, kp::Vector3 e) {
    static_assert(offsetof(CellRecord, extent) == 12 && offsetof(CellRecord, piece) == 24, "запись ячейки: центр, брусок, кусок, тело");
    __m256 c[8];
    for (int q = 0; q < 8; ++q) c[q] = _mm256_loadu_ps(reinterpret_cast<const float*>(r + q));
    transpose(c);
    const __m256 sign = _mm256_set1_ps(-0.0f);
    const auto near = [&](int axis, float at, float half) {
        const __m256 d = _mm256_sub_ps(_mm256_set1_ps(at), c[axis]);
        return _mm256_cmp_ps(_mm256_andnot_ps(sign, d), _mm256_add_ps(_mm256_set1_ps(half), c[3 + axis]), _CMP_LT_OQ);
    };
    const __m256 boxes = _mm256_and_ps(_mm256_and_ps(near(0, p.x, e.x), near(1, p.y, e.y)), near(2, p.z, e.z));
    const __m256i later = _mm256_cmpgt_epi32(_mm256_castps_si256(c[6]), _mm256_set1_epi32(i));
    const __m256i same = _mm256_cmpeq_epi32(_mm256_castps_si256(c[7]), _mm256_set1_epi32(body));
    return unsigned(_mm256_movemask_ps(_mm256_and_ps(boxes, _mm256_castsi256_ps(_mm256_andnot_si256(same, later)))));
}
#endif

// Записи [from, to) — ячейки сетки подряд по x: visit(кусок) у тех, что дают пару куску i тела body с бруском (p, e), по порядку
// записей. У процессора — сперва биты попаданий по 32 записи без ветвлений, затем обход битов: ветка на каждое сравнение
// ошибалась в предсказании.
template <class Visit>
__device__ void stripOf(const kp::gpu::RigidArrays& b, const CellRecord* cells, int from, int to, int i, int body, kp::Vector3 p, kp::Vector3 e, Visit& visit) {
#ifdef KP_HOST_KERNELS
    for (int m = from; m < to; m += 32) {
        const int n = to - m < 32 ? to - m : 32;
        unsigned hits = 0;
        int q = 0;
#if defined(__AVX2__)
        for (; q + 8 <= n; q += 8) hits |= overlapsOf8(cells + m + q, i, body, p, e) << q;
#endif
        for (; q < n; ++q) {
            const CellRecord& r = cells[m + q];
            hits |= unsigned((r.piece > i) & (r.body != body) & boxesOverlap(p, e, r.position, r.extent)) << q;
        }
        for (; hits != 0; hits &= hits - 1)
            if (const CellRecord& r = cells[m + __builtin_ctz(hits)]; mayPair(b, body, r.body)) visit(r.piece);
    }
#else
    for (int m = from; m < to; ++m)
        if (const CellRecord& r = cells[m]; r.piece > i && r.body != body && boxesOverlap(p, e, r.position, r.extent) && mayPair(b, body, r.body)) visit(r.piece);
#endif
}

// Пары куска i: куски чужих тел с номером больше i, чьи мировые бруски (extent) перекрылись, затем неподвижные куски с тем же
// условием; куски тел, соединённых сочленением или разведённых фильтром (mayPair), — не пары; visit(j). Пару находит кусок с
// меньшим номером; её место в списке пар — по номеру соседа (cubeSortPairs). Бруски вместо охватывающих шаров — как у Box3D: у
// кубов в куче шары давали 13 пар на куб при 3–6 касающихся соседях.
// Брусок куска в сетке с ребром ячейки c — не больше c / 2 по каждой оси (CubeConstants::cell), поэтому центр соседа ближе
// e + c / 2: перебираются только ячейки этого бруска, с запасом c / 64 на округление.
template <class Visit>
__device__ void neighboursOf(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const int* start, const int* count, const CellRecord* cells, int i,
                             Visit&& visit) {
    const kp::Vector3 p = b.piecePosition[i], e = b.extent[i];
    const int body = b.bodyOf[i];
    const auto around = [&](kp::Real cell, int nx, int ny, int nz, int first) {
        const kp::Real pad = cell / 2 + cell / 64;
        const kp::Vector3 reach{e.x + pad, e.y + pad, e.z + pad};
        const GridCell low = cellAt(p - reach, k.lower, cell, nx, ny, nz), high = cellAt(p + reach, k.lower, cell, nx, ny, nz);
        for (int z = low.z; z <= high.z; ++z)
            for (int y = low.y; y <= high.y; ++y) {
                const int row = first + (z * ny + y) * nx;
                stripOf(b, cells, start[row + low.x], start[row + high.x] + count[row + high.x], i, body, p, e, visit);
            }
    };
    around(k.cell, k.nx, k.ny, k.nz, 0);
    if (k.nxLarge > 0) around(k.cellLarge, k.nxLarge, k.nyLarge, k.nzLarge, k.nx * k.ny * k.nz);
    for (int s = b.dynamicPieces; s < b.pieces; ++s)
        if (boxesOverlap(p, e, b.piecePosition[s], b.extent[s]) && mayPair(b, body, b.bodyOf[s])) visit(s);
}

} // namespace

// Поза куска в мире (Body::pose у CPU): поза тела, затем placement. Кусок простого тела стоит в осях тела — его поза
// копируется без арифметики: ответ сцен из одних брусков — бит в бит прежний. Ставится в конце кадра — для рисования и для
// сетки следующего кадра.
extern "C" __global__ void cubePlacePieces(kp::gpu::RigidArrays b) {
    const int p = threadNumber();
    if (p >= b.pieces) return;
    const int i = b.bodyOf[p];
    const kp::Vector3 offset = b.placement[p];
    const kp::Quaternion turn = b.placementTurn[p];
    const bool own = offset.x == 0 && offset.y == 0 && offset.z == 0 && turn.w == 1 && turn.x == 0 && turn.y == 0 && turn.z == 0;
    b.piecePosition[p] = own ? b.position[i] : b.position[i] + b.orientation[i].rotate(offset);
    b.pieceOrientation[p] = own ? b.orientation[i] : b.orientation[i] * turn;
}

// Мировой брусок куска: полуразмер вдоль оси мира a — сумма |R_ak| h_k, половина speculative и путь точек куска за кадр dt
// вдоль этой оси, |v_a| dt + |ω| dt · охват, не больше (maxMargin − speculative) / 2. Путь — свой и целиком: стоящий сосед
// чужой половины не покроет, и быстрый куб входил в стопку на 30 мм раньше контакта (Т23). Вдоль оси, а не во все стороны:
// соседи сбоку от падающего куба — не пары. Наибольший полуразмер подвижных кусков — в reach[0], он же без пути — в reach[1]
// (биты float): по ним кадр выбирает ячейки сеток (CubeSystem::fitGrid).
extern "C" __global__ void cubePieceExtent(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, kp::Real dt, unsigned* reach) {
    const int p = threadNumber();
    if (p >= b.pieces) return;
    const kp::Quaternion q = b.pieceOrientation[p];
    const kp::gpu::SolverState& s = b.state[b.bodyOf[p]];
    const kp::Vector3 h = b.halfExtent[p], x = q.rotate({h.x, 0, 0}), y = q.rotate({0, h.y, 0}), z = q.rotate({0, 0, h.z});
    const kp::Real turned = dt * s.spin.length() * reachOf(b, p), longest = (k.maxMargin - k.speculative) / 2;
    const auto along = [&](kp::Real a, kp::Real c, kp::Real d, kp::Real v) {
        const kp::Real path = dt * (v < 0 ? -v : v) + turned;
        return (a < 0 ? -a : a) + (c < 0 ? -c : c) + (d < 0 ? -d : d) + k.speculative / 2 + (path < longest ? path : longest);
    };
    const kp::Vector3 e = b.extent[p] = {along(x.x, y.x, z.x, s.velocity.x), along(x.y, y.y, z.y, s.velocity.y), along(x.z, y.z, z.z, s.velocity.z)};
    if (p >= b.dynamicPieces) return;
    const auto plainAlong = [&](kp::Real a, kp::Real c, kp::Real d) { return (a < 0 ? -a : a) + (c < 0 ? -c : c) + (d < 0 ? -d : d) + k.speculative / 2; };
    const kp::Real px = plainAlong(x.x, y.x, z.x), py = plainAlong(x.y, y.y, z.y), pz = plainAlong(x.z, y.z, z.z);
    const kp::Real widest = e.x > e.y ? (e.x > e.z ? e.x : e.z) : (e.y > e.z ? e.y : e.z), plain = px > py ? (px > pz ? px : pz) : (py > pz ? py : pz);
    unsigned bits[2];
    __builtin_memcpy(&bits[0], &widest, sizeof(unsigned)), __builtin_memcpy(&bits[1], &plain, sizeof(unsigned));
    for (int w = 0; w < 2; ++w) // запись — только у рекорда: общее слово
        if (bits[w] > __atomic_load_n(reach + w, __ATOMIC_RELAXED)) __atomic_fetch_max(reach + w, bits[w], __ATOMIC_RELAXED);
}

// Куски тела body по порядку: с firstPiece, пока кусок того же тела.
template <class Visit>
__device__ void piecesOf(const kp::gpu::RigidArrays& b, int body, Visit&& visit) {
    for (int q = b.firstPiece[body]; q < b.dynamicPieces && b.bodyOf[q] == body; ++q) visit(q);
}

// Соседей куска, которых счёт пар (cubePairCount) запоминает для записи пар (cubePairWrite): с ними соседей перебирают один
// раз, а не два; у куска с большим числом соседей и у составных тел запись перебирает их заново — в том же порядке.
constexpr int kFoundPairs = 16;

// Счёт подвижных кусков по ячейкам двух сеток (cellOfPiece): ячейка куска — в cellOf.
extern "C" __global__ void cubeGridCount(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, int* count, int* cellOf) {
    const int p = threadNumber();
    if (p >= b.dynamicPieces) return;
    cellOf[p] = cellOfPiece(b.piecePosition[p], b.extent[p], k);
    __atomic_fetch_add(&count[cellOf[p]], 1, __ATOMIC_RELAXED);
}

// Пары тела — по телу соседа, затем по своему куску и куску соседа: порядок пар не зависит от сетки, а пары одной пары тел
// (группа) стоят подряд. Нить на подвижный кусок; пары у первого куска тела (firstPair, pairCount — cubePairWrite).
extern "C" __global__ void cubeSortPairs(kp::gpu::RigidArrays b, int* pairs, const int* firstPair, const int* pairCount) {
    const int i = threadNumber();
    if (i >= b.dynamicPieces || b.firstPiece[b.bodyOf[i]] != i) return;
    int* list = pairs + 2 * firstPair[i];
    const auto before = [&](int q1, int j1, int q2, int j2) {
        const int body1 = b.bodyOf[j1], body2 = b.bodyOf[j2];
        return body1 != body2 ? body1 < body2 : q1 != q2 ? q1 < q2 : j1 < j2;
    };
    for (int a = 1; a < pairCount[i]; ++a)
        for (int c = a; c > 0 && before(list[2 * c], list[2 * c + 1], list[2 * c - 2], list[2 * c - 1]); --c) {
            const int q = list[2 * c], j = list[2 * c + 1];
            list[2 * c] = list[2 * c - 2], list[2 * c + 1] = list[2 * c - 1], list[2 * c - 2] = q, list[2 * c - 1] = j;
        }
}

// Подвижные куски в порядке ячеек (order — номера кусков по ячейкам) — записями подряд для перебора соседей (neighboursOf).
extern "C" __global__ void cubeCellRecords(kp::gpu::RigidArrays b, const int* order, CellRecord* cells) {
    const int m = threadNumber();
    if (m >= b.dynamicPieces) return;
    const int j = order[m];
    cells[m] = {b.piecePosition[j], b.extent[j], j, b.bodyOf[j]};
}

// Число пар каждого подвижного тела — у слота его первого куска (у остальных кусков 0); слоты — порядок по ячейкам: префиксная
// сумма даёт место пар тела. Ведомое тело (без массы) пар не заводит: его номер больше номеров тел с массой, и пару с ним
// заводит то тело; два тела без массы друг друга не толкают. Кадр живой (live[0] = frame — его номер), если нашлась пара, где
// хоть одно тело не стоит (restsOf), или тронуто снаружи спящее тело: кадр без этого повторяет прошлый (CubeSystem::step).
extern "C" __global__ void cubePairCount(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, const int* start, const int* count, const CellRecord* cells, int* pairsOf,
                                         int* found, int frame, int* live) {
    const int slot = threadNumber();
    if (slot >= b.dynamicPieces) return;
    const int i = cells[slot].piece, body = cells[slot].body;
    const bool stands = restsOf(b, body);
    int n = 0;
    bool alive = b.asleep && b.asleep[body] != 0 && !stands;
    if (b.firstPiece[body] == i && b.inverseMass[body] != 0)
        piecesOf(b, body, [&](int q) {
            neighboursOf(b, k, start, count, cells, q, [&](int j) {
                if (n < kFoundPairs) found[kFoundPairs * slot + n] = j;
                ++n, alive = alive || !stands || !restsOf(b, b.bodyOf[j]);
            });
        });
    pairsOf[slot] = n;
    if (alive) __atomic_store_n(live, frame, __ATOMIC_RELAXED);
}

// Пар тела, собираемых для группировки; сверх — пишутся как найдены (группа пары тел тогда делится — ответ верен, цветов больше).
constexpr int kGroupedPairs = 128;

// Пары тела body, сгруппированные по телу соседа: пары кусков одной пары тел — подряд, их решает одна нить (cubeSolvePairs);
// группы — в порядке первой встречи.
template <class Write>
__device__ void writeGrouped(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const int* start, const int* count, const CellRecord* cells, int body,
                             Write&& write) {
    int mine[kGroupedPairs], other[kGroupedPairs], n = 0;
    unsigned done[kGroupedPairs / 32] = {};
    piecesOf(b, body, [&](int q) {
        neighboursOf(b, k, start, count, cells, q, [&](int j) {
            if (n < kGroupedPairs) mine[n] = q, other[n] = j, ++n;
            else write(q, j);
        });
    });
    for (int s = 0; s < n; ++s) {
        if (done[s / 32] >> (s % 32) & 1u) continue;
        const int partner = b.bodyOf[other[s]];
        for (int t = s; t < n; ++t)
            if (!(done[t / 32] >> (t % 32) & 1u) && b.bodyOf[other[t]] == partner) write(mine[t], other[t]), done[t / 32] |= 1u << (t % 32);
    }
}

// Пары тела — с firstPair[f], pairCount[f] штук, f — его первый кусок: по ним следующий кадр находит прежние импульсы. Без
// составных тел (кусков столько же, сколько тел) пары пишутся как найдены — группы и так из одной пары.
extern "C" __global__ void cubePairWrite(kp::gpu::RigidArrays b, kp::gpu::CubeConstants k, const int* start, const int* count, const CellRecord* cells,
                                         const int* pairsOf, const int* found, const int* pairStart, int capacity, int* pairs, int* firstPair, int* pairCount) {
    const int slot = threadNumber();
    if (slot >= b.dynamicPieces) return;
    const int i = cells[slot].piece, body = cells[slot].body;
    int at = pairStart[slot];
    firstPair[i] = at;
    const auto write = [&](int q, int j) {
        if (at < capacity) pairs[2 * at] = q, pairs[2 * at + 1] = j;
        ++at;
    };
    if (b.firstPiece[body] != i || b.inverseMass[body] == 0) {
    } else if (b.pieces == b.count && pairsOf[slot] <= kFoundPairs) // соседи, найденные при счёте: перебор второй раз не нужен
        for (int n = 0; n < pairsOf[slot]; ++n) write(i, found[kFoundPairs * slot + n]);
    else if (b.pieces == b.count) neighboursOf(b, k, start, count, cells, i, [&](int j) { write(i, j); });
    else writeGrouped(b, k, start, count, cells, body, write);
    pairCount[i] = (at < capacity ? at : capacity) - firstPair[i];
}
