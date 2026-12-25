#pragma once
// Массовый режим M2 (research/gpu.md): тела и постоянные кадра на карте. Общий для ядер (CubeKernels.cu) и CPU
// (CubeSystem.cpp). RigidArrays — только указатели и целые: раскладка одна у модулей double и float. CubeConstants
// содержит Real: у CPU его зеркало во float — CubeSystem.cpp, раскладку сверяет ядро cubeLayout.

#include <body/CollisionFilter.h>
#include <math/Quaternion.h>

namespace kp::gpu {

// Обратный тензор инерции в мировых осях кадра: R diag(d) Rᵀ = Σ d_k c_k c_kᵀ (c_k — столбцы R); шесть чисел
// симметричной матрицы.
struct WorldInertia {
    Real xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
    Vector3 times(Vector3 v) const { return {xx * v.x + xy * v.y + xz * v.z, xy * v.x + yy * v.y + yz * v.z, xz * v.x + yz * v.y + zz * v.z}; }
};

// R diag(d) Rᵀ при повороте q: d — диагональ в осях тела (инерция или обратная инерция).
inline WorldInertia worldInertiaOf(Quaternion q, Vector3 d) {
    const Vector3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const Real weights[3] = {d.x, d.y, d.z};
    WorldInertia m;
    for (int k = 0; k < 3; ++k) {
        const Vector3 c = q.rotate(axes[k]);
        const Real weight = weights[k];
        m.xx += weight * c.x * c.x, m.yy += weight * c.y * c.y, m.zz += weight * c.z * c.z;
        m.xy += weight * c.x * c.y, m.xz += weight * c.x * c.z, m.yz += weight * c.y * c.z;
    }
    return m;
}

// Тело для решателя одной записью (Box3D b3BodyState): скорости, сдвиг и поворот с начала кадра, обратные масса и инерция в
// мировых осях кадра. Решатель читает её целиком; поза тела меняется один раз — в конце кадра (cubeFrameEnd).
struct SolverState {
    Vector3 velocity, spin;
    Vector3 shift;
    Quaternion turn;
    Real inverseMass = 0;
    WorldInertia inverseInertia;
};

// Тела массивами: [0, dynamic) — подвижные (из них [0, massive) — с массой, за ними ведомые), [dynamic, count) — неподвижные
// (пол, стенки). Форма тела — куски: выпуклые оболочки в осях тела, как Body::parts у CPU (составное тело,
// CompoundBodyBuilder); у простого тела один кусок в его осях. Сетка, пары и точки контакта — по кускам, решатель — по телам:
// пара кусков даёт пару решателя их тел.
struct RigidArrays {
    Vector3* position;              // центр масс тела в начале кадра; меняется в его конце
    Quaternion* orientation;        // главные оси тела
    SolverState* state;
    const Real* inverseMass;        // у неподвижных — 0
    const Vector3* inverseInertia;  // диагональ в осях тела; у неподвижных — 0
    // Куски: [0, dynamicPieces) — куски подвижных тел по возрастанию номера тела, дальше — неподвижных.
    const int* bodyOf;              // тело куска
    const int* firstPiece;          // первый кусок тела; куски тела — подряд с него
    const Vector3* placement;       // поза куска в осях тела (Body::Part::placement): сдвиг и поворот
    const Quaternion* placementTurn;
    Vector3* piecePosition;         // поза куска в мире: тело, затем placement; ставит cubePlacePieces
    Quaternion* pieceOrientation;
    const Vector3* halfExtent;      // охват куска: брусок в его осях, вмещающий оболочку
    const Real *friction, *restitution; // материал куска: у пары — как у Box3D, √(μA μB) и max(eA, eB)
    Vector3* extent;                // полуразмеры мирового бруска куска (AABB) с половиной запаса, кадр
    const int* shapeOf;             // номер формы куска в HullArrays
    int dynamic, count, dynamicPieces, pieces, massive;
    // Пары тел, соединённых сочленением (CubeJoints): ключи «меньший номер тела · 2³² + больший» по возрастанию. Такие тела не
    // сталкиваются: сочленение держит их вплотную, а то и внахлёст.
    const long long* joined;
    int joinedCount;
    const CollisionFilter* filter;  // фильтр столкновений тела (touches); нулевой указатель — в сцене фильтров нет
    // Сон островов (SleepKernels.cu), по подвижным телам; нулевые указатели — сна нет.
    Real* rest;                     // сколько тело покоится, с; меньше нуля — тронуто снаружи после прошлого кадра
    int* asleep;                    // 0 — тело не спит; иначе корень его спящего острова + 1
    // Шар или капсула одним куском, по подвижным телам: поворот подшага идёт сразу в позу (orientation), поворот кадра решателю
    // (SolverState::turn) — метка −1, тот же нулевой поворот: плечи точек внутри кадра не поворачиваются, как у Box3D, и касание —
    // точка самого шара (armsOf). С поворотом плеч и серединой точек двух тел сила опоры катящегося шара проходила мимо центра и
    // раскручивала его: шар с 0,714 м/с разгонялся на 0,12 м/с². Нулевой указатель — таких тел нет.
    const int* rounded;
};

// Вид сочленения массового режима — сколько свобод оно запирает (joints/Joint.h): шаровое — три перемещения; шарнир — ещё два
// поворота поперёк главной оси; ползун — три поворота и два перемещения поперёк неё; жёсткое — всё.
enum class JointKind : int { Ball, Hinge, Slider, Weld };

// Постоянные кадра: сетка по центрам тел и запасы контакта.
struct CubeConstants {
    Vector3 lower;      // нижний угол сетки, м
    Real cell;          // ребро ячейки мелкой сетки: не меньше двух наибольших брусков обычных кусков (neighboursOf)
    int nx, ny, nz;     // ячеек мелкой сетки вдоль осей
    Real split;         // брусок куска больше этого по какой-нибудь оси — кусок крупный (раздут путём за кадр): он в крупной сетке
    Real cellLarge;     // ребро ячейки крупной сетки: не меньше двух наибольших брусков всех кусков
    int nxLarge, nyLarge, nzLarge; // ячеек крупной сетки (0 — крупных кусков нет); её ячейки нумеруются после ячеек мелкой
    Real maxMargin;     // наибольший запас поиска точек, м
    Real speculative;   // запас поиска точек у неподвижной пары, м; к нему — путь возможного сближения за кадр. Он же τ центра трения
    Real touching;      // полоса касания (kContactDistance)
    Real boundary;      // допуск границы грани (kOnBoundary)
    Real recycle;       // площадка пары переносится без поиска, пока точки сдвинулись меньше этого (settings.recycleDistance на CPU)
    int carry;          // 1 — импульсы прошлого кадра в тёплый старт; 0 — без них (режим для сравнения)
    Vector3 gravity;    // ускорение тяжести, м/с²: сближение пары в миг касания (approachAt)
};

// Цвет запуска решателя пачками (CubeWide::solveColors, ядро cubeWideSolveColors — только у процессора): первая пара, пар, первая
// пачка и первый кусок цвета; последняя строка — ограничитель, chunk у неё — число кусков запуска.
struct WideRun {
    int first, count, packBase, chunk;
    int groupFirst, groupCount; // группы пар цвета (составные тела): кусок j цвета решает группы j, j + кусков, …
};
constexpr int kWideChunk = 4; // пачек в куске, который берёт поток
// Счётчики кусков запуска — по одному на строку кэша (16 · 4 байта): счётчик, который берут все потоки, и счётчики готовых
// кусков в одной строке гоняли бы её между ядрами при каждом куске. Счётчик номер n — claims[kCounterStride · (n + 1)].
constexpr int kCounterStride = 16;

} // namespace kp::gpu
