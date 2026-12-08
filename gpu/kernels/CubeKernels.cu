// --- Массовый режим M2 (research/gpu.md): бруски во float, весь кадр на карте. Включается в конец Kernels.cu ---
// Кадр: тела по ячейкам сетки (ядра grid*, общие с шарами) → пары соседних ячеек и пары с неподвижными телами → площадка
// пары (постоянная из прошлого кадра или поиск hullContactOf — тот же код, что у CPU) → раскраска пар → подшаги мягкого
// шага Box3D (Catto, «Solver2D», 2024; box3d/src/contact_solver.c, solver.c): скорости, тёплый старт, толкание, позиции,
// расслабление; после подшагов — отскок. Пары одного цвета общих подвижных тел не имеют: нить на пару решает их
// одновременно, а от порядка внутри цвета ответ не зависит; цвета идут друг за другом — Гаусс — Зейдель.

namespace {

constexpr int kSolverPoints = 4;
// Цвет переполнения: у тела заняты все 64 цвета (составные тела — десятки пар кусков с одним соседом). Его пары решает одна
// нить по очереди, в порядке номеров (Box3D: overflow constraints, solver.c).
constexpr int kOverflow = 64;
constexpr int kMaxRounds = 255; // как в CubeSystem.cpp: раунд с этим номером отправляет неокрашенные пары в переполнение
constexpr int kColorSlots = kOverflow + 1; // счётчики по цветам: 64 цвета и переполнение
constexpr int kAsleep = 0x7fffffff;       // номер острова спящего тела (islandOf): ни малый остров, ни проходы по карте

// Пара решателя (Box3D b3ManifoldConstraint) — две записи, как кадр видео: горячая — то, что нужно каждому проходу и нельзя
// вывести; холодная — то, что нужно лишь началу кадра и отскоку. Выводимое (касательная, массы нормалей, касательных и
// кручения, плечо кручения) не хранится, а пересчитывается теми же формулами из тех же чисел — ответ бит в бит; счёт у карты
// свободен, память — нет (Шеннон: передавать больше энтропии незачем; docs/reports/gpu-memory-information-2026-11-26.md).

// Точка решателя (Box3D b3ManifoldConstraintPoint), горячая часть.
struct SolverPoint {
    kp::Vector3 anchorA, anchorB;  // от центров тел к точке в начале кадра, мир
    kp::Real baseSeparation;       // зазор − n · (anchorB − anchorA): зазор на подшаге — n · d + это число
    kp::Real normalImpulse;        // импульс подшага; переходит в следующий кадр по номеру точки (тёплый старт)
};

// Нормальные импульсы — по точкам, трение — в центре площадки (две касательные блоком 2×2) и кручением вокруг нормали.
struct SolverPair {
    int a, b, count;               // a — подвижное тело; b — подвижное с большим номером или неподвижное
    kp::Vector3 normal;
    kp::Vector3 centerA, centerB;  // центр трения: плечи точек, взвешенные по зазору
    kp::Real frictionImpulse[2], twistImpulse;
    kp::Real friction, restitution;
    SolverPoint points[kSolverPoints];
};
// Во float — 49 слов: нечётный шаг записей в общей памяти острова — нити варпа в разных банках (H128).
static_assert(sizeof(kp::Real) != 4 || sizeof(SolverPair) / 4 % 2 == 1, "шаг пары в общей памяти должен быть нечётным");

// Холодная часть точки: начало кадра (номер — для тёплого старта) и отскок.
struct PointExtra {
    kp::Real relativeVelocity;     // скорость сближения в начале кадра — от неё отскок
    kp::Real restitutionImpulse;   // импульс отскока за кадр
    kp::Real totalNormalImpulse;   // сумма импульсов расслабления за кадр — сжатие; копится только у пар с отскоком
    std::uint32_t id;              // номер точки (HullContact::id): тот же у того же касания на соседних кадрах
};
struct PairExtra {
    PointExtra points[kSolverPoints];
};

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

// Мягкость контакта (Box3D b3Softness): доля сдвига, масштаб массы и импульса.
struct Softness {
    kp::Real biasRate, massScale, impulseScale;
};

// Постоянные подшага: 1/h, наибольшая скорость выталкивания, порог скорости отскока, мягкость контакта двух подвижных тел
// и подвижного с неподвижным (у Box3D вдвое жёстче: тело не продавливается сквозь пол).
struct SolverStep {
    kp::Real inverseH, contactSpeed, restitutionThreshold;
    Softness contact, fixed;
};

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
// Восемь записей по восемь чисел — столбцами: r[i][k] → r[k][i] (у решателя пачек — сбор записей тел, gatherRows в WidePairs.h).
__attribute__((always_inline)) inline void transpose(__m256 r[8]) {
    __m256 t[8], u[8];
    for (int i = 0; i < 8; i += 2) t[i] = _mm256_unpacklo_ps(r[i], r[i + 1]), t[i + 1] = _mm256_unpackhi_ps(r[i], r[i + 1]);
    for (int i = 0; i < 8; i += 4)
        u[i] = _mm256_shuffle_ps(t[i], t[i + 2], 0x44), u[i + 1] = _mm256_shuffle_ps(t[i], t[i + 2], 0xEE), u[i + 2] = _mm256_shuffle_ps(t[i + 1], t[i + 3], 0x44),
        u[i + 3] = _mm256_shuffle_ps(t[i + 1], t[i + 3], 0xEE);
    for (int i = 0; i < 4; ++i) r[i] = _mm256_permute2f128_ps(u[i], u[i + 4], 0x20), r[i + 4] = _mm256_permute2f128_ps(u[i], u[i + 4], 0x31);
}

// Восемь записей ячеек с r: бит q — запись r[q] даёт пару куску i тела body с бруском (p, e) без проверки mayPair. Те же
// сравнения, что у boxesOverlap, во float над восемью записями разом: |p − q| < e + f по осям, сосед с номером больше, чужое тело.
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

// Записи [from, to) — ячейки сетки подряд по x (их записи лежат подряд): visit(кусок) у тех, что дают пару куску i тела body с
// бруском (p, e), по порядку записей. У процессора — по 32 записи: сперва бит на запись без ветвлений, затем обход битов; ветка на
// каждое сравнение ошибалась в предсказании (поиск пар летящей кучи — 28 мс на кадр одним потоком против 5 у Box3D).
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
// условием; куски тел, соединённых сочленением или разведённых фильтром (mayPair), — не пары; visit(j). Обычные куски ищутся в
// мелкой сетке: у обычного куска — в соседних ячейках, у крупного — на его брусок и порог дальше; крупные — в соседних ячейках
// крупной сетки. Пару находит кусок с меньшим номером; её место в списке пар — по номеру соседа (cubeSortPairs). Бруски вместо
// охватывающих шаров — как у Box3D: у кубов в куче шары давали 13 пар на куб при 3–6 касающихся соседях.
template <class Visit>
__device__ void neighboursOf(const kp::gpu::RigidArrays& b, const kp::gpu::CubeConstants& k, const int* start, const int* count, const CellRecord* cells, int i,
                             Visit&& visit) {
    const kp::Vector3 p = b.piecePosition[i], e = b.extent[i];
    const int body = b.bodyOf[i];
    const auto around = [&](GridCell g, int rx, int ry, int rz, int nx, int ny, int nz, int first) {
        const int x0 = g.x - rx < 0 ? 0 : g.x - rx, x1 = g.x + rx < nx ? g.x + rx : nx - 1;
        if (x0 > x1) return;
        for (int z = g.z - rz; z <= g.z + rz; ++z)
            for (int y = g.y - ry; y <= g.y + ry; ++y) {
                if (y < 0 || z < 0 || y >= ny || z >= nz) continue;
                const int row = first + (z * ny + y) * nx;
                stripOf(b, cells, start[row + x0], start[row + x1] + count[row + x1], i, body, p, e, visit);
            }
    };
    const bool large = isLarge(e, k);
    const auto reach = [&](kp::Real extent) { // ячеек мелкой сетки до соседа: вверх от (брусок + порог) / ячейка, у обычного куска — 1
        const kp::Real cells = (extent + k.split) / k.cell;
        const int whole = int(cells);
        return large ? whole + (kp::Real(whole) < cells) : 1;
    };
    around(cellAt(p, k.lower, k.cell, k.nx, k.ny, k.nz), reach(e.x), reach(e.y), reach(e.z), k.nx, k.ny, k.nz, 0);
    if (k.nxLarge > 0)
        around(cellAt(p, k.lower, k.cellLarge, k.nxLarge, k.nyLarge, k.nzLarge), 1, 1, 1, k.nxLarge, k.nyLarge, k.nzLarge, k.nx * k.ny * k.nz);
    for (int s = b.dynamicPieces; s < b.pieces; ++s)
        if (boxesOverlap(p, e, b.piecePosition[s], b.extent[s]) && mayPair(b, body, b.bodyOf[s])) visit(s);
}

// Четыре точки площадки из многих: самая глубокая, самая далёкая от неё, самые далёкие от их прямой по обе стороны —
// наибольшая площадь, как у манифольда Bullet (btPersistentManifold) и PhysX (contactReduction.cuh).
__device__ Patch patchOf(const kp::gpu::HullContact& c) {
    Patch patch;
    const int n = c.count < kp::gpu::HullContact::kPoints ? c.count : kp::gpu::HullContact::kPoints;
    int chosen[kSolverPoints];
    if (n <= kSolverPoints)
        for (int k = 0; k < n; ++k) chosen[patch.count++] = k;
    else {
        int deepest = 0, far = 0, left = -1, right = -1;
        for (int k = 1; k < n; ++k) deepest = c.separation[k] < c.separation[deepest] ? k : deepest;
        const kp::Vector3 origin = c.onA[deepest];
        for (int k = 1; k < n; ++k) far = (c.onA[k] - origin).lengthSquare() > (c.onA[far] - origin).lengthSquare() ? k : far;
        kp::Real most = 0, least = 0;
        for (int k = 0; k < n; ++k) {
            const kp::Real area = (c.onA[k] - origin).cross(c.onA[far] - origin).dot(c.normal);
            if (area > most) most = area, left = k;
            if (area < least) least = area, right = k;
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

// Путь переноса площадки (H133) — функции встраиваются, циклы по точкам — с постоянной границей kSolverPoints и проверкой
// внутри: так массивы площадки и пары получают постоянные номера и живут в регистрах. С переменной границей q < count
// площадка лежала в стеке нити — в памяти карты: 149 МБ записей в локальную память за кадр, 72 такта ожидания на команду.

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

// Два тела пары на время её решения — их записи решателя, прочитанные из памяти карты один раз. У неподвижного тела нули:
// бесконечная масса.
struct PairBodies {
    kp::gpu::SolverState a, b;
};

// Импульс P в точках с плечами rA, rB: телу B — он, телу A — противоположный.
__device__ __attribute__((always_inline)) void apply(PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 P) {
    s.a.velocity -= s.a.inverseMass * P, s.a.spin -= s.a.inverseInertia.times(rA.cross(P));
    s.b.velocity += s.b.inverseMass * P, s.b.spin += s.b.inverseInertia.times(rB.cross(P));
}

// Скорость точки B относительно точки A.
__device__ __attribute__((always_inline)) kp::Vector3 velocityAt(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB) {
    return s.b.velocity + s.b.spin.cross(rB) - s.a.velocity - s.a.spin.cross(rA);
}

// Масса вдоль d при плечах rA, rB: 1 / (mA + mB + (rA × d) · IA (rA × d) + (rB × d) · IB (rB × d)).
__device__ __attribute__((always_inline)) kp::Real massAlong(const PairBodies& s, kp::Vector3 rA, kp::Vector3 rB, kp::Vector3 d) {
    const kp::Vector3 ra = rA.cross(d), rb = rB.cross(d);
    const kp::Real k = s.a.inverseMass + s.b.inverseMass + ra.dot(s.a.inverseInertia.times(ra)) + rb.dot(s.b.inverseInertia.times(rb));
    return k > 0 ? 1 / k : 0;
}

// Функции решателя пары встраиваются принудительно: иначе записи двух тел (PairBodies, 160 Б во float) уходят в стек — в
// память карты — у cubeSolvePairs было 160 Б локальной памяти на нить и вдвое дольше проход, когда пересчёт масс сделал код больше.

// Касательная пары по нормали (Box3D b3Perp), единичная; вторая — tangent × normal.
__device__ __attribute__((always_inline)) kp::Vector3 tangentOf(kp::Vector3 n) {
    const kp::Vector3 t = (n.x > kp::Real(0.5) || n.x < kp::Real(-0.5)) ? kp::Vector3{n.y, -n.x, 0} : kp::Vector3{0, n.z, -n.y};
    return (1 / t.length()) * t;
}

// Трение площадки: обратная матрица 2×2 касательных в центре трения (xx, xy, yy) и масса кручения 1 / (n · (IA + IB) n).
struct FrictionMass {
    kp::Real tangent[3], twist;
};

__device__ __attribute__((always_inline)) FrictionMass frictionMassOf(const PairBodies& s, const SolverPair& p, kp::Vector3 tangent) {
    const kp::Vector3 t2 = tangent.cross(p.normal);
    const kp::Vector3 a1 = p.centerA.cross(tangent), a2 = p.centerA.cross(t2), b1 = p.centerB.cross(tangent), b2 = p.centerB.cross(t2);
    const kp::Real m = s.a.inverseMass + s.b.inverseMass;
    const kp::Real k11 = m + a1.dot(s.a.inverseInertia.times(a1)) + b1.dot(s.b.inverseInertia.times(b1));
    const kp::Real k22 = m + a2.dot(s.a.inverseInertia.times(a2)) + b2.dot(s.b.inverseInertia.times(b2));
    const kp::Real k12 = a1.dot(s.a.inverseInertia.times(a2)) + b1.dot(s.b.inverseInertia.times(b2));
    const kp::Real det = k11 * k22 - k12 * k12, inverse = det != 0 ? 1 / det : kp::Real(0);
    const kp::Real twist = p.normal.dot(s.a.inverseInertia.times(p.normal)) + p.normal.dot(s.b.inverseInertia.times(p.normal));
    return {{inverse * k22, -inverse * k12, inverse * k11}, twist > 0 ? 1 / twist : 0};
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

// Точки пары из площадки c: плечи, скорость сближения в начале кадра (холодная запись); перекрытия — в счёт отчёта
// (noteDepth). Центр трения — среднее плеч с
// весом clamp(2 − s / τ, 1e-10, 1): точки дальше двух запасов почти не сдвигают его (Box3D, «C0 friction center decay»).
__device__ __attribute__((always_inline)) void preparePoints(const PairBodies& s, const Patch& c, kp::Vector3 xA, kp::Vector3 xB, kp::Real tau, SolverPair& p,
                                                              PairExtra& extra, unsigned* deepest) {
    kp::Real total = 0;
    p.centerA = p.centerB = {};
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        PointExtra& cold = extra.points[q];
        point.anchorA = c.onA[q] - xA, point.anchorB = c.onB[q] - xB;
        point.baseSeparation = c.separation[q] - p.normal.dot(point.anchorB - point.anchorA);
        cold.relativeVelocity = velocityAt(s, point.anchorA, point.anchorB).dot(p.normal);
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
    preparePoints(s, c, b.position[bodyA], b.position[bodyB], k.speculative, p, extra, deepest);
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

// Плечи точки сейчас (H145): точки тел ушли с телами (поворот и сдвиг с начала кадра), их расхождение делится пополам — сила
// приложена к обоим телам в одной точке мира. С плечами, застывшими на кадр (так у Box3D), точки приложения расходятся на путь
// тел за кадр, и пара сил ±P даёт момент из ниоткуда: момент импульса замкнутой системы уходил на 1,4 %, теперь — на 0,15 %.
struct Arms {
    kp::Vector3 a, b;
};
__device__ __attribute__((always_inline)) Arms armsOf(const PairBodies& s, kp::Vector3 anchorA, kp::Vector3 anchorB) {
    const kp::Vector3 ra = s.a.turn.rotate(anchorA), rb = s.b.turn.rotate(anchorB);
    const kp::Vector3 apart = kp::Real(0.5) * ((s.b.shift - s.a.shift) + (rb - ra) - (anchorB - anchorA));
    return {ra + apart, rb - apart};
}

// Зазор точки на подшаге — по сдвигам тел с начала кадра.
__device__ __attribute__((always_inline)) kp::Real separationOf(const PairBodies& s, const SolverPair& p, const SolverPoint& q) {
    const kp::Vector3 d = (s.b.shift - s.a.shift) + (s.b.turn.rotate(q.anchorB) - s.a.turn.rotate(q.anchorA));
    return p.normal.dot(d) + q.baseSeparation;
}

// Тёплый старт (Box3D b3WarmStartContacts): накопленные импульсы пары — нормальные по точкам, трение в центре, кручение.
__device__ __attribute__((always_inline)) void warmStart(PairBodies& s, const SolverPair& p) {
    kp::Real total = 0;
    kp::Vector3 momentA, momentB;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        const SolverPoint& point = p.points[q];
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        total += point.normalImpulse, momentA += point.normalImpulse * r.a, momentB += point.normalImpulse * r.b;
    }
    const kp::Vector3 tangent = tangentOf(p.normal);
    const kp::Vector3 f = p.frictionImpulse[0] * tangent + p.frictionImpulse[1] * tangent.cross(p.normal), twist = p.twistImpulse * p.normal;
    const kp::Vector3 linear = f + total * p.normal;
    const Arms c = armsOf(s, p.centerA, p.centerB);
    s.a.velocity -= s.a.inverseMass * linear, s.a.spin -= s.a.inverseInertia.times(momentA.cross(p.normal) + c.a.cross(f) + twist);
    s.b.velocity += s.b.inverseMass * linear, s.b.spin += s.b.inverseInertia.times(momentB.cross(p.normal) + c.b.cross(f) + twist);
}

// Толкание (Box3D b3PushContacts): только нормали, со сдвигом. Зазор больше нуля — сдвиг s / h разрешает сближение ровно до
// касания; перекрытие — мягкий сдвиг max(μ_m β s, −contactSpeed) с масштабами массы и импульса.
__device__ __attribute__((always_inline)) void push(PairBodies& s, SolverPair& p, Softness soft, kp::Real inverseH, kp::Real contactSpeed) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point);
        kp::Real bias = separation * inverseH, massScale = 1, impulseScale = 0;
        if (separation <= 0) {
            const kp::Real softBias = soft.massScale * soft.biasRate * separation;
            bias = softBias > -contactSpeed ? softBias : -contactSpeed, massScale = soft.massScale, impulseScale = soft.impulseScale;
        }
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real impulse = -normalMass * (massScale * vn + bias) - impulseScale * point.normalImpulse;
        const kp::Real total = point.normalImpulse + impulse > 0 ? point.normalImpulse + impulse : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Трение в центре площадки: импульс по двум касательным блоком 2×2, длиной не больше friction · сумма нормальных.
__device__ __attribute__((always_inline)) void centralFriction(PairBodies& s, SolverPair& p, kp::Vector3 tangent, const FrictionMass& mass, kp::Real totalNormal) {
    const Arms c = armsOf(s, p.centerA, p.centerB);
    const kp::Vector3 t2 = tangent.cross(p.normal), vr = velocityAt(s, c.a, c.b);
    const kp::Real v1 = vr.dot(tangent), v2 = vr.dot(t2);
    kp::Real f1 = p.frictionImpulse[0] - (mass.tangent[0] * v1 + mass.tangent[1] * v2), f2 = p.frictionImpulse[1] - (mass.tangent[1] * v1 + mass.tangent[2] * v2);
    const kp::Real limit = p.friction * totalNormal, squared = f1 * f1 + f2 * f2;
    if (squared > limit * limit) {
        const kp::Real scale = limit / kp::sqrt(squared);
        f1 *= scale, f2 *= scale;
    }
    apply(s, c.a, c.b, (f1 - p.frictionImpulse[0]) * tangent + (f2 - p.frictionImpulse[1]) * t2);
    p.frictionImpulse[0] = f1, p.frictionImpulse[1] = f2;
}

// Выталкивание глубоких точек после жёсткого решения нормалей острова: точка глубже kRigidDepth получает скорость расхождения
// β · лишняя глубина, не больше contactSpeed. Расслабление подшага снимет её со скоростей, позиции уже сдвинутся.
constexpr kp::Real kRigidDepth = kp::Real(0.0001); // м
__device__ __attribute__((always_inline)) void pushOut(PairBodies& s, SolverPair& p, Softness soft, kp::Real contactSpeed) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real excess = separationOf(s, p, point) + kRigidDepth;
        if (excess >= 0) continue;
        const kp::Real bias = soft.biasRate * excess > -contactSpeed ? soft.biasRate * excess : -contactSpeed;
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real raw = point.normalImpulse - massAlong(s, r.a, r.b, p.normal) * (velocityAt(s, r.a, r.b).dot(p.normal) + bias), total = raw > 0 ? raw : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
}

// Кручение и трение пары по её нормальным импульсам: кручение — не больше friction · Σ плечо · импульс, трение — в центре
// площадки. extra — холодная запись: сумма импульсов копится только у пар с отскоком (больше её никто не читает).
__device__ __attribute__((always_inline)) void rub(PairBodies& s, SolverPair& p, PairExtra* extra) {
    const kp::Vector3 tangent = tangentOf(p.normal);
    const FrictionMass mass = frictionMassOf(s, p, tangent);
    kp::Real totalNormal = 0, twistLimit = 0;
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        const kp::Real total = p.points[q].normalImpulse;
        totalNormal += total, twistLimit += (p.points[q].anchorA - p.centerA).length() * total;
        if (p.restitution > 0) extra->points[q].totalNormalImpulse += total;
    }
    const kp::Real limit = p.friction * twistLimit, wanted = p.twistImpulse - mass.twist * p.normal.dot(s.b.spin - s.a.spin);
    const kp::Real twist = wanted > limit ? limit : wanted < -limit ? -limit : wanted;
    s.a.spin -= s.a.inverseInertia.times((twist - p.twistImpulse) * p.normal), s.b.spin += s.b.inverseInertia.times((twist - p.twistImpulse) * p.normal);
    p.twistImpulse = twist;
    centralFriction(s, p, tangent, mass, totalNormal);
}

// Расслабление (Box3D b3SolveContacts): нормали без мягкого сдвига (только сближение до касания), затем кручение и трение.
__device__ __attribute__((always_inline)) void relax(PairBodies& s, SolverPair& p, PairExtra* extra, kp::Real inverseH) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        const kp::Real separation = separationOf(s, p, point), bias = separation > 0 ? separation * inverseH : kp::Real(0);
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real raw = point.normalImpulse - normalMass * (vn + bias), total = raw > 0 ? raw : kp::Real(0);
        apply(s, r.a, r.b, (total - point.normalImpulse) * p.normal);
        point.normalImpulse = total;
    }
    rub(s, p, extra);
}

// Отскок (Box3D b3ApplyRestitution) после подшагов: точка, сближавшаяся в начале кадра быстрее порога и сжатая, получает
// скорость −e · v₀; ограничение Пуассона (импульс отскока не больше e · импульса сжатия) не даёт телу набрать энергию.
__device__ __attribute__((always_inline)) void restitute(PairBodies& s, SolverPair& p, PairExtra& extra, kp::Real inverseH, kp::Real threshold) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) {
        if (q >= p.count) continue;
        SolverPoint& point = p.points[q];
        PointExtra& cold = extra.points[q];
        const kp::Real compression = cold.totalNormalImpulse - cold.restitutionImpulse;
        const bool armed = cold.relativeVelocity < -threshold && compression > 0;
        const kp::Real separation = separationOf(s, p, point);
        const kp::Real bias = armed ? p.restitution * cold.relativeVelocity : separation > 0 ? separation * inverseH : kp::Real(0);
        const Arms r = armsOf(s, point.anchorA, point.anchorB);
        const kp::Real vn = velocityAt(s, r.a, r.b).dot(p.normal), normalMass = massAlong(s, r.a, r.b, p.normal);
        const kp::Real raw = point.normalImpulse - normalMass * (vn + bias);
        kp::Real impulse = (raw > 0 ? raw : kp::Real(0)) - point.normalImpulse;
        // Импульс сближения — часть импульса, гасящая скорость сближения; остальное — отскок.
        const kp::Real stop = -normalMass * vn > 0 ? -normalMass * vn : kp::Real(0), positive = impulse > 0 ? impulse : kp::Real(0);
        const kp::Real approach = stop < positive ? stop : positive;
        if (armed) {
            const kp::Real allowance = p.restitution * (compression + approach) - cold.restitutionImpulse;
            impulse = impulse < approach + (allowance > 0 ? allowance : 0) ? impulse : approach + (allowance > 0 ? allowance : 0);
        }
        point.normalImpulse += impulse, cold.restitutionImpulse += impulse - approach, cold.totalNormalImpulse += impulse;
        apply(s, r.a, r.b, impulse * p.normal);
    }
}

// Тела для solvePair: запись тела по номеру, число подвижных (номер не меньше — неподвижное тело: контакт с ним жёстче) и число
// тел с массой (номер не меньше — тело только читают: ведомому и неподвижному решатель скорость не пишет, поэтому пары разных
// тел с одним ведомым идут одним цветом).
struct MapBodies { // в памяти карты
    kp::gpu::SolverState* state;
    int dynamic, massive;
    __device__ kp::gpu::SolverState& operator[](int i) const { return state[i]; }
};

// Фаза пары на записях её тел s: 0 — тёплый старт, 1 — толкание, 2 — расслабление, 3 — отскок; после жёсткого решения нормалей
// острова: 4 — кручение и трение, 5 — выталкивание глубоких точек; fixed — второе тело неподвижно.
// extra — холодная запись пары в памяти карты: её читают только расслабление пар с отскоком и отскок.
__device__ __attribute__((always_inline)) void solvePhase(PairBodies& s, SolverPair& p, PairExtra* extra, int phase, const SolverStep& step, bool fixed) {
    if (s.a.inverseMass == 0 && s.b.inverseMass == 0) return; // оба тела без массы (спят или неподвижны): решать нечего
    if (phase == 0) warmStart(s, p);
    else if (phase == 1) push(s, p, fixed ? step.fixed : step.contact, step.inverseH, step.contactSpeed);
    else if (phase == 2) relax(s, p, extra, step.inverseH);
    else if (phase == 4) rub(s, p, extra);
    else if (phase == 5) pushOut(s, p, fixed ? step.fixed : step.contact, step.contactSpeed);
    else restitute(s, p, *extra, step.inverseH, step.restitutionThreshold);
}

// Импульсы пары p — в её запись stored: больше решатель в паре ничего не меняет.
__device__ __attribute__((always_inline)) void keepImpulses(SolverPair& stored, const SolverPair& p) {
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q)
        if (q < p.count) stored.points[q].normalImpulse = p.points[q].normalImpulse;
    stored.frictionImpulse[0] = p.frictionImpulse[0], stored.frictionImpulse[1] = p.frictionImpulse[1], stored.twistImpulse = p.twistImpulse;
}

// Фаза для одной пары (отскок — только у пар с отскоком): тела и пара читаются из памяти разом, до счёта, скорости тел и
// импульсы пары пишутся обратно. Нить, читающая поле за полем по ходу счёта, ждёт память на каждом поле — так шаг решателя
// стоил 2,8 мкс при любом числе нитей; циклы по точкам с постоянной границей держат копию пары в регистрах.
template <class Bodies>
__device__ void solvePair(const Bodies& bodies, SolverPair& stored, PairExtra* extra, int phase, const SolverStep& step) {
    if (stored.count == 0 || (phase == 3 && stored.restitution == 0)) return;
    SolverPair p = stored;
    PairBodies s{bodies[p.a], bodies[p.b]};
    solvePhase(s, p, extra, phase, step, p.b >= bodies.dynamic);
    if (phase != 0) keepImpulses(stored, p);
    bodies[p.a].velocity = s.a.velocity, bodies[p.a].spin = s.a.spin;
    if (p.b < bodies.massive) bodies[p.b].velocity = s.b.velocity, bodies[p.b].spin = s.b.spin;
}

// Что пара группы сделала бы одна: приращения скоростей двух тел и её импульсов (нормальных по точкам, трения, кручения).
// Пишет cubeSolvePairs, принимает по очереди cubeSumGroups.
struct PairChange {
    kp::Vector3 velocityA, spinA, velocityB, spinB;
    kp::Real normal[kSolverPoints], friction[2], twist;
};

// Пара из группы в несколько пар одной пары тел (H139). По очереди такие пары решала одна нить — цепочка по 2,8 мкс на пару, и
// запуск цвета длился как самая длинная цепочка. Здесь каждая пара группы решается в полную силу от скоростей тел, общих для
// всей группы, — все разом; её импульсы пишутся сразу, а приращения — в change: какую их долю принять, решит cubeSumGroups.
template <class Bodies>
__device__ void solveAlone(const Bodies& bodies, SolverPair& stored, PairExtra* extra, int phase, const SolverStep& step, PairChange& change) {
    SolverPair p = stored;
    const bool idle = p.count == 0 || (phase == 3 && p.restitution == 0);
    PairBodies s{bodies[p.a], bodies[p.b]};
    const kp::Vector3 velocityA = s.a.velocity, spinA = s.a.spin, velocityB = s.b.velocity, spinB = s.b.spin;
    if (!idle) solvePhase(s, p, extra, phase, step, p.b >= bodies.dynamic);
#pragma unroll
    for (int q = 0; q < kSolverPoints; ++q) change.normal[q] = q < p.count ? p.points[q].normalImpulse - stored.points[q].normalImpulse : kp::Real(0);
    change.friction[0] = p.frictionImpulse[0] - stored.frictionImpulse[0], change.friction[1] = p.frictionImpulse[1] - stored.frictionImpulse[1];
    change.twist = p.twistImpulse - stored.twistImpulse;
    change.velocityA = s.a.velocity - velocityA, change.spinA = s.a.spin - spinA, change.velocityB = s.b.velocity - velocityB, change.spinB = s.b.spin - spinB;
    if (!idle && phase != 0) keepImpulses(stored, p);
}

// Скорость тела на подшаге: сила тяжести и вязкое затухание v ← (v + h g) / (1 + h c), скорость не больше maxSpeed — как в Box3D.
// Ведомое тело (без массы, среди подвижных) идёт со скоростью, заданной снаружи: его здесь не трогают.
__device__ void integrateVelocity(kp::gpu::SolverState& s, kp::Vector3 gravity, kp::Real h, kp::Real damping, kp::Real maxSpeed) {
    if (s.inverseMass == 0) return;
    const kp::Real keep = 1 / (1 + h * damping);
    s.velocity = keep * (s.velocity + h * gravity), s.spin = keep * s.spin;
    if (const kp::Real squared = s.velocity.lengthSquare(); squared > maxSpeed * maxSpeed) s.velocity = (maxSpeed / kp::sqrt(squared)) * s.velocity;
}

// Позиции подшага — сдвиг и поворот с начала кадра: Δx ← Δx + h v, Δq ← норм(Δq + h/2 (0, ω) Δq) (Box3D b3IntegrateRotation).
__device__ void integratePosition(kp::gpu::SolverState& s, kp::Real h) {
    s.shift += h * s.velocity;
    const kp::Quaternion q = s.turn, turn = kp::Quaternion{0, s.spin.x, s.spin.y, s.spin.z} * q;
    const kp::Real half = h / 2;
    s.turn = kp::Quaternion{q.w + half * turn.w, q.x + half * turn.x, q.y + half * turn.y, q.z + half * turn.z}.unit();
}

// --- Острова (A2a, docs/reports/gpu-avbd-roadmap-2026-11-26.md): тела, связанные парами с точками (неподвижное тело острова не
// связывает). Малый остров — не больше kIslandPairs пар — решается целиком в общей памяти блоком из одного варпа: тела и пары
// читаются из памяти карты раз за кадр, а не на каждом из 24 проходов (граница Хонга — Кунга). Пары острова идут по цветам
// той же раскраски, что у прохода по всей карте, — у пар одного цвета нет общих тел, поэтому ответ тот же бит в бит. ---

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

// Пачки малых островов (H128): тела и места пар островов пачки в colored лежат подряд — пачка решается как один остров (пары
// одного цвета из разных островов независимы); начала и числа — по номерам пачек; цвет каждого места.
struct IslandLists {
    const int *bodies, *bodyStart, *bodyCount, *pairs, *pairStart, *pairCount, *slotColor;
    const int* pairOfSlot; // номер пары на месте: порядок пар острова — по нему, места внутри цвета раздаются наперегонки
};

// Записи в общей памяти с нечётным числом четырёхбайтовых слов (тело — 21, пара — 81 во float): нити варпа, читающие одно поле
// разных записей, попадают в разные банки. При чётном шаге (20 и 80 слов) пары ложились в 2 банка из 32, и ожидание общей
// памяти удвоилось, как только в цвете пачки стало больше активных нитей (H128).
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
};

// Числа точки в жёстком решении: градиент, направление шага, отклик на него.
constexpr int kGradient = 0, kDirection = kSolverPoints, kResponse = 2 * kSolverPoints, kRow = 3 * kSolverPoints;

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
    __device__ int pairs() const { return isle.pairs; }
    __device__ SolverPair& pair(int i) const { return isle.pair[isle.order[i]]; }
    __device__ PairExtra* cold(int i) const { return extra + isle.slot[isle.order[i]]; }
    __device__ int color(int i) const { return isle.color[isle.order[i]]; }
    __device__ IslandBodies bodies() const { return {isle.body, isle.bodies, isle.bodies}; }
    __device__ int moving() const { return isle.bodies; }
    __device__ int body(int k) const { return k; }
    __device__ kp::Real* row(int i) const { return memory.rows[i]; }
    __device__ kp::Vector3& dv(int body) const { return memory.dv[body]; }
    __device__ kp::Vector3& dw(int body) const { return memory.dw[body]; }
};

struct MapIsland { // большой остров: пары и тела — на своих местах в памяти карты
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
    __device__ kp::Real* row(int i) const { return rows + kRow * i; }
    __device__ kp::Vector3& dv(int body) const { return dvOf[body]; }
    __device__ kp::Vector3& dw(int body) const { return dwOf[body]; }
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

// Четыре суммы и наименьшее по всем нитям варпа — в colors.sum.
__device__ void combine(IslandColors& colors, kp::Real a, kp::Real b, kp::Real c, kp::Real e, kp::Real least) {
    const int lane = blockLane();
    kp::Real* mine = colors.part[lane];
    mine[0] = a, mine[1] = b, mine[2] = c, mine[3] = e, mine[4] = least;
    __nvvm_bar_sync(0);
    if (lane == 0) {
        kp::Real total[4] = {0, 0, 0, 0}, lowest = kp::Real(1e30);
        for (int t = 0; t < kLanes; ++t) {
            for (int j = 0; j < 4; ++j) total[j] += colors.part[t][j];
            lowest = colors.part[t][4] < lowest ? colors.part[t][4] : lowest;
        }
        for (int j = 0; j < 4; ++j) colors.sum[j] = total[j];
        colors.sum[4] = lowest;
    }
    __nvvm_bar_sync(0);
}

// --- Нормали острова одной жёсткой задачей (Т25): min ½ xᵀ A x + xᵀ b при x ≥ 0, x — импульсы точек, A = J M⁻¹ Jᵀ. Мягкий
// контакт — пружина: столбик выше предела складывается (раздел 3 отчёта gpu-contact-recycling), а обход пар передаёт опору по
// звену за проход. Здесь условия жёсткие и решаются разом: градиент A x + b — скорость точки вдоль нормали плюс сдвиг — берётся
// прямо из скоростей тел, произведение A d — импульсы d на тела и скорости в точках; матрица не строится. Метод — MPRGP
// (Dostál, Schöberl, 2005): шаги сопряжённых градиентов по давящим точкам, расширение набора проекцией, освобождение точек с
// тянущим импульсом. Условие жёсткой задачи — «точки не сближаются быстрее, чем до касания» — выполнимо всегда; выталкивание
// точек, уже вошедших в тело, — отдельным проходом после неё (pushOut): условия выталкивания у тел, вошедших друг в друга при
// ударе, бывают несовместны, и в жёсткой задаче импульсы росли бы без предела. ---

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
            const kp::Real separation = separationOf(s, p, p.points[q]);
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
            row[kGradient + q] = velocityAt(s, r.a, r.b).dot(p.normal) + (separation > 0 ? separation * step.inverseH : kp::Real(0));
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
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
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
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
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
    kp::Real trace = 0, points = 0;
    for (int i = blockLane(); i < island.pairs(); i += kLanes) {
        const SolverPair& p = island.pair(i);
        const PairBodies s{bodies[p.a], bodies[p.b]};
        for (int q = 0; q < p.count; ++q) {
            const Arms r = armsOf(s, p.points[q].anchorA, p.points[q].anchorB);
            const kp::Real mass = massAlong(s, r.a, r.b, p.normal);
            trace += mass > 0 ? 1 / mass : kp::Real(0), points += 1;
        }
    }
    combine(colors, trace, points, 0, 0, kp::Real(1e30));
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
    const int lane = blockLane();
    rigidScale(island, colors);
    const kp::Real trace = colors.sum[0], points = colors.sum[1], expand = trace > 0 ? 1 / trace : kp::Real(0);
    kp::Real curvature = 1;
    bool conjugate = false;
    for (int turn = 0; turn < turns; ++turn) {
        rigidGradient(island, step);
        kp::Real pulling = 0, proportion = 0, violated = 0, cross = 0;
        for (int i = lane; i < island.pairs(); i += kLanes) {
            const SolverPair& p = island.pair(i);
            const kp::Real* row = island.row(i);
            for (int q = 0; q < p.count; ++q) {
                const kp::Real x = p.points[q].normalImpulse, g = row[kGradient + q];
                const kp::Real phi = x > 0 ? g : kp::Real(0), beta = x > 0 ? kp::Real(0) : g < 0 ? g : kp::Real(0);
                const kp::Real reduced = x > 0 && x < expand * phi ? x / expand : phi;
                pulling += beta * beta, proportion += reduced * phi, violated += (phi + beta) * (phi + beta), cross += conjugate ? phi * row[kResponse + q] : kp::Real(0);
            }
        }
        combine(colors, pulling, proportion, violated, cross, kp::Real(1e30));
        if (turn >= kRigidLeast && !(colors.sum[2] > kRigidResidual * kRigidResidual * points)) return;
        const bool proportional = colors.sum[0] <= colors.sum[1];
        const kp::Real gamma = conjugate && proportional ? colors.sum[3] / curvature : kp::Real(0);
        eachPair(island, [&](int i) {
            const SolverPair& p = island.pair(i);
            kp::Real* row = island.row(i);
            for (int q = 0; q < kSolverPoints; ++q) {
                const kp::Real x = q < p.count ? p.points[q].normalImpulse : kp::Real(0), g = row[kGradient + q];
                const kp::Real carried = gamma != 0 ? gamma * row[kDirection + q] : kp::Real(0);
                row[kDirection + q] = q >= p.count ? kp::Real(0) : proportional ? (x > 0 ? g : kp::Real(0)) - carried : x > 0 ? kp::Real(0) : g < 0 ? g : kp::Real(0);
            }
        });
        rigidResponse(island, colors);
        kp::Real slope = 0, bend = 0, length = 0, reach = kp::Real(1e30);
        for (int i = lane; i < island.pairs(); i += kLanes) {
            const SolverPair& p = island.pair(i);
            const kp::Real* row = island.row(i);
            for (int q = 0; q < p.count; ++q) {
                const kp::Real d = row[kDirection + q], x = p.points[q].normalImpulse;
                slope += row[kGradient + q] * d, bend += d * row[kResponse + q], length += d * d;
                if (d > 0 && x / d < reach) reach = x / d;
            }
        }
        combine(colors, slope, bend, length, 0, reach);
        curvature = colors.sum[1];
        if (!(curvature * points > kp::Real(1e-6) * trace * colors.sum[2])) return;
        const kp::Real alpha = colors.sum[0] / curvature, limit = colors.sum[4];
        conjugate = proportional && alpha <= limit;
        rigidAdvance(island, !proportional || alpha <= limit ? alpha : limit);
        if (!proportional || conjugate) continue;
        rigidGradient(island, step); // шаг упёрся в x ≥ 0: расширение набора проекцией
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
}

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
__device__ void sweepSupports(const SharedIsland& island, kp::Real inverseH, kp::Real band) {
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
template <class Island, class Supports>
__device__ void stepIsland(const Island& island, IslandColors& colors, const IslandStep& k, Supports&& supports) {
    const auto bodies = island.bodies();
    const int turns = k.rigidTurns;
    for (int s = 0; s < k.substeps; ++s) {
        eachBody(island, [&](int body) { integrateVelocity(bodies[body], k.gravity, k.h, k.damping, k.maxSpeed); });
        if (k.warmStart) islandPhase(island, colors, 0, k.step);
        if (turns > 0) rigidNormals(island, colors, k.step, turns), islandPhase(island, colors, 5, k.step);
        else islandPhase(island, colors, 1, k.step), supports();
        eachBody(island, [&](int body) { integratePosition(bodies[body], k.h); });
        if (k.relax && turns > 0) islandPhase(island, colors, 4, k.step);
        else if (k.relax) islandPhase(island, colors, 2, k.step);
    }
    for (int r = 0; r < k.restitutionIterations; ++r) islandPhase(island, colors, 3, k.step);
}

#ifdef KP_HOST_KERNELS
#include "../host/WidePairs.h" // stepWide: тот же шаг острова на пружинах, пары цвета — пачками на широких числах
#endif

} // namespace

// Начало кадра: сдвиг и поворот тела с начала кадра — нули, инерция — в мировых осях. Спящее тело решателю — тело без массы
// (SleepKernels.cu): массу ему вернёт решение кадра, если оно проснётся.
extern "C" __global__ void cubeFrameStart(kp::gpu::RigidArrays b) {
    const int i = threadNumber();
    if (i >= b.count) return;
    kp::gpu::SolverState& s = b.state[i];
    s.shift = {}, s.turn = {};
    if (i < b.dynamic && b.asleep && b.asleep[i]) s.inverseMass = 0, s.inverseInertia = {};
    else s.inverseMass = b.inverseMass[i], s.inverseInertia = kp::gpu::worldInertiaOf(b.orientation[i], b.inverseInertia[i]);
}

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
    hullContactOf(hullOf(hulls, b.shapeOf[i]), A, hullOf(hulls, b.shapeOf[j]), B, margin, k.touching, k.boundary, k.recycle, contact, axis);
    const Patch patch = patchOf(contact);
    local = localOf(patch, A, B), local.a = i, local.b = j, local.axis = axis;
    return patch;
}

// Площадка пары и пара решателя: площадка пары, касавшейся в прошлом кадре, пока годится (stillValid), переносится в новые
// позы без поиска, иначе — поиск с осью прошлого кадра (есть и у пар без точек). Перенос и поиск — в одном ядре: отдельные проходы (перенос по всем парам, поиск по собранным подряд)
// вышли в 1,5–3 раза дольше — каждый заново читает разбросанные данные прошлого кадра (замер шага 2 M2).
extern "C" __global__ void cubeManifolds(kp::gpu::RigidArrays b, kp::gpu::HullArrays hulls, kp::gpu::CubeConstants k, const int* pairs, const int* pairStart,
                                         const int* pairsOf, int capacity, kp::Real dt, PreviousFrame previous, PairOutput out, int* counters) {
    const int at = threadNumber();
    if (at >= capacity) return;
    if (at == 0) { // переполнение мест под пары: counters[1] — кадров, counters[2] — наибольшее число пар, просивших места
        const int wanted = pairStart[b.dynamicPieces - 1] + pairsOf[b.dynamicPieces - 1];
        if (wanted > capacity) __atomic_fetch_add(counters + 1, 1, __ATOMIC_RELAXED);
        __atomic_fetch_max(counters + 2, wanted, __ATOMIC_RELAXED);
    }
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
    if (touched >= 0 && stillValid(previous.patches[m], A, B, k.recycle, reachI < reachJ ? reachI : reachJ)) { // у каждой ветки своя площадка: перенос — в регистрах
        __atomic_fetch_add(stripeOf(counters, at), 1, __ATOMIC_RELAXED); // площадок без поиска
        local = previous.patches[m];
        finishPair(b, k, previous, out, at, i, j, touched, worldOf(local, A, B));
    } else
        finishPair(b, k, previous, out, at, i, j, touched, searchPatch(b, hulls, k, i, j, dt, A, B, m >= 0 ? previous.patches[m].axis : AxisCache{}, local));
}

// Скорости подшага (integrateVelocity) — тела вне малых островов: те считает cubeSolveIslands (islandOf ≥ 0).
extern "C" __global__ void cubeIntegrateVelocities(kp::gpu::RigidArrays b, const int* islandOf, kp::Vector3 gravity, kp::Real h, kp::Real damping, kp::Real maxSpeed) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) integrateVelocity(b.state[i], gravity, h, damping, maxSpeed);
}

// Позиции подшага (integratePosition) — тела вне малых островов.
extern "C" __global__ void cubeIntegratePositions(kp::gpu::RigidArrays b, const int* islandOf, kp::Real h) {
    const int i = threadNumber();
    if (i < b.dynamic && islandOf[i] < 0) integratePosition(b.state[i], h);
}

// Конец кадра: поза тела — поза начала кадра со сдвигом и поворотом за кадр. Поза спящего тела не меняется ни на бит.
extern "C" __global__ void cubeFrameEnd(kp::gpu::RigidArrays b) {
    const int i = threadNumber();
    if (i >= b.dynamic || (b.asleep && b.asleep[i])) return;
    const kp::gpu::SolverState& s = b.state[i];
    b.position[i] += s.shift, b.orientation[i] = (s.turn * b.orientation[i]).unit();
}

// Отмеченные номера — подряд в list (по префиксной сумме признаков flag), их число — в total.
extern "C" __global__ void cubeCompact(const int* flag, const int* start, int capacity, int* list, int* total) {
    const int k = threadNumber();
    if (k >= capacity) return;
    if (flag[k]) list[start[k]] = k;
    if (k == capacity - 1) *total = start[k] + flag[k];
}

#ifdef KP_HOST_KERNELS
// У процессора блок считает одна нить по очереди, поэтому счёт по общим счётчикам первая нить блока копит у себя и прибавляет
// разом: у летящей кучи остров один, и атомарное сложение каждой пары в один счётчик с 12 потоков шло дольше, чем с одного (строка
// кэша переходит между ядрами). Отрезок блока — [first, last) из count; ядра так считает одна нить блока (blockwise в HostKernels.cpp).
__device__ bool blockRange(int count, int& first, int& last) {
    first = int(blockIdx.x * blockDim.x), last = first + int(blockDim.x) < count ? first + int(blockDim.x) : count;
    return threadIdx.x == 0 && first < last;
}

// Подряд идущие прибавки к одному счётчику — одной: add(key, 1) копит, flush() отдаёт остаток.
struct RunSum {
    int* counters;
    int key = -1, run = 0;
    void add(int at, int amount) {
        if (at != key) flush(), key = at;
        run += amount;
    }
    void flush() {
        if (run != 0) __atomic_fetch_add(&counters[key], run, __ATOMIC_RELAXED);
        run = 0;
    }
};
#endif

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
// занятого тела (все его пары — в разных цветах; сверху у мультиграфа ⌊3Δ/2⌋ — Shannon, 1949). Жадная раскраска по убыванию веса — приближение
// этой задачи (max-edge-coloring: Lucarelli, Milis, Paschos, 2009); по хэшу проход был 2,4–4,5 границы, стал 1,3–1,9 (H138).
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
// первая группа цвета c), — по ним cubeSumGroups берёт группу; chain — число пар группы у каждого её места (cubeSolvePairs). Группы переполнения решаются по очереди — их места по порядку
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

// Пары — на свои места, нить на четырёхбайтовое слово: соседние нити пишут соседние слова одной пары. Нить на пару писала
// бы 32 разбросанных куска на варп мелкими порциями — так копирование стоило 27 мс на 100 000 пар.
extern "C" __global__ void cubeCopyPairs(const int* list, int count, const int* slotOf, const unsigned* found, unsigned* colored, int words) {
#ifdef KP_HOST_KERNELS
    // У процессора блок считает одна нить (blockwise в HostKernels.cpp): записи целиком, чьё первое слово попало в блок. Нить на
    // слово тратила на каждое слово деление и два чтения номеров — 6,2 мс на кадр дождя из 20 000 кубов, а пустые вызовы прочих
    // нитей блока — 19 мс на кадр летящей кучи одним потоком (5 млн вызовов).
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
// пачек (выравнивает packsOf), packBase — первая пачка цвета.
extern "C" __global__ void cubeWidePrepare(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, int first, int count,
                                           void* packs, int packBase, SolverStep step) {
    const int t = threadNumber();
    if (t * kWide >= count) return;
    preparePack(packsOf(packs)[packBase + t], MapBodies{b.state, b.dynamic, b.massive}, MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)},
                inIsland, chain, first + t * kWide, packLength(count - t * kWide), step);
}

extern "C" __global__ void cubeWidePlace(void* packs, int total) {
    const int t = threadNumber();
    if (t < total && packsOf(packs)[t].points > 0) place(packsOf(packs)[t]);
}

extern "C" __global__ void cubeWideSolve(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, PairChange* change, int first,
                                         int count, void* packs, int packBase, int phase, SolverStep step) {
    const int t = threadNumber();
    if (t * kWide >= count) return;
    solveBigPack(packsOf(packs)[packBase + t], MapBodies{b.state, b.dynamic, b.massive}, MapSlots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)},
                 inIsland, chain, change, first + t * kWide, packLength(count - t * kWide), phase, step);
}

// Цвета подряд одним запуском (CubeWide::solveColors): пачки идут кусками по kWideChunk, кусок берётся счётчиком 0; куски
// цвета r начинаются, когда решены все куски цвета r − 1 (счётчик r — решённых кусков цвета r − 1; kCounterStride). Порядок цветов тот же, что у
// запусков по цвету, пачки одного цвета не делят тел — ответ тот же бит в бит. Потоки ждут друг друга на счётчике, не засыпая, как
// стадии решателя Box3D (b3ExecuteMainStage): запуск на цвет будил пул и стоил около 50 мкс на 12 потоках — 812 запусков за кадр
// летящей кучи. Взятый кусок ждёт только уже взятые куски прошлых цветов, поэтому ожидание кончается при любом числе потоков;
// долгое ожидание уступает ядро (relax, math/SpinWait.h). runs — цвета запуска и строка-ограничитель (WideRun). fresh ≠ 0 —
// позы тел сдвинулись: пачка сперва размещается (place) — тот же счёт, что у cubeWidePlace, но без отдельного прохода по всем
// пачкам (у летящей кучи это десятки мегабайт — больше кэша).
extern "C" __global__ void cubeWideSolveColors(kp::gpu::RigidArrays b, void* colored, void* coloredExtra, const int* inIsland, const int* chain, PairChange* change,
                                               void* packs, const kp::gpu::WideRun* runs, int runCount, int* claims, int phase, SolverStep step, int fresh) {
    using kp::gpu::kCounterStride;
    const MapBodies bodies{b.state, b.dynamic, b.massive};
    const MapSlots slots{static_cast<SolverPair*>(colored), static_cast<PairExtra*>(coloredExtra)};
    int* const taken = claims + kCounterStride;
    const auto done = [&](int r) { return claims + kCounterStride * (r + 2); }; // готовых кусков цвета r
    for (int r = 0, k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED);; k = __atomic_fetch_add(taken, 1, __ATOMIC_RELAXED)) {
        while (r < runCount && k >= runs[r + 1].chunk) ++r;
        if (r >= runCount) return;
        for (long spins = 0; r > 0 && __atomic_load_n(done(r - 1), __ATOMIC_ACQUIRE) < runs[r].chunk - runs[r - 1].chunk; ++spins) kp::relax(spins);
        const kp::gpu::WideRun& run = runs[r];
        for (int t = (k - run.chunk) * kp::gpu::kWideChunk, end = t + kp::gpu::kWideChunk; t < end && t * kWide < run.count; ++t) {
            PairsW& pack = packsOf(packs)[run.packBase + t];
            if (fresh && pack.points > 0) place(pack);
            solveBigPack(pack, bodies, slots, inIsland, chain, change, run.first + t * kWide, packLength(run.count - t * kWide), phase, step);
        }
        __atomic_fetch_add(done(r), 1, __ATOMIC_RELEASE);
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
extern "C" __global__ void cubeSumGroups(kp::gpu::RigidArrays b, void* colored, const int* inIsland, const int* groupSlots, const PairChange* change, int first,
                                         int count, int phase) {
    const int t = threadNumber();
    if (t >= count) return;
    const int start = groupSlots[2 * (first + t)], size = groupSlots[2 * (first + t) + 1];
    if (size == 1 || inIsland[start]) return;
    SolverPair* pairs = static_cast<SolverPair*>(colored);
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

// Все подшаги и отскок малого острова — блок из одного варпа на остров, данные — в общей памяти.
extern "C" __global__ void cubeSolveIslands(kp::gpu::RigidArrays b, SolverPair* colored, PairExtra* coloredExtra, IslandLists lists, IslandStep k,
                                             IslandMemory memory) {
    __attribute__((shared)) alignas(16) unsigned char raw[sizeof(IslandShared)];
    __attribute__((shared)) alignas(16) unsigned char rawRows[sizeof(SharedRows)];
    __attribute__((shared)) IslandColors colors;
    const int batch = int(blockIdx.x), start = memory.rowStart[batch];
    if (start < 0) {
        IslandShared& isle = *reinterpret_cast<IslandShared*>(raw);
        loadIsland(b, colored, lists, batch, k.recolor != 0, isle);
        const SharedIsland island{isle, *reinterpret_cast<SharedRows*>(rawRows), coloredExtra};
        markColors(island, colors);
        if (k.supportBand > 0 && blockLane() == 0) rankSupports(b, isle, k.gravity);
#ifdef KP_HOST_KERNELS
        if (k.rigidTurns == 0 && k.supportBand <= 0) stepWide(island, colors, k);
        else
#endif
            stepIsland(island, colors, k, [&] { if (k.supportBand > 0) sweepSupports(island, k.step.inverseH, k.supportBand); });
        storeIsland(b, colored, isle);
        return;
    }
    const MapIsland island{b.state, b.dynamic, colored, coloredExtra, lists.bodies + lists.bodyStart[batch], lists.bodyCount[batch], lists.pairCount[batch],
                           memory.rows + kRow * start, memory.marks + 3 * start, memory.dv, memory.dw};
    orderIsland(island, lists.pairs + lists.pairStart[batch], lists.pairOfSlot, memory.used, colors);
    stepIsland(island, colors, k, [] {});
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
