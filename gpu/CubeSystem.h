#pragma once
// Массовый режим M2 (research/gpu.md): твёрдые тела на карте во float (модуль KernelsFloat), весь кадр там же — сетка, пары,
// площадки, раскраска пар, мягкий шаг Box3D на подшагах и отскок. Шаги кадра — по файлу на шаг: ядра — kernels/CubeKernels.cu
// (оглавление), запуски — CubeSystem.cpp (оглавление) и CubeSystem*.cpp. Форма тела — выпуклые куски
// (составное тело, как Body::parts у CPU); сетка, пары и точки контакта — по кускам, решатель — по телам. Процессор ставит
// ядра в очередь и читает с карты только числа: пар с точками, неокрашенных и пар каждого цвета.

#include "Device.h"

#include <body/Body.h>
#include <joints/JointSet.h>

#include <functional>
#include <memory>
#include <vector>

namespace kp::gpu {

class CubeBodies;
class CubeJoints;
class CubeSleep;
class CubeWide;

class CubeSystem {
public:
    // Брусок сцены: полуразмеры, поза, скорости (м/с, рад/с, мир), плотность (0 — неподвижный), материал.
    struct Box {
        float half[3] = {0.5f, 0.5f, 0.5f}, position[3] = {}, orientation[4] = {1, 0, 0, 0}, velocity[3] = {}, spin[3] = {};
        float density = 1000; // кг/м³
        float friction = 0.6f, restitution = 0;
    };
    // Настройки шага; по умолчанию — как у Box3D (box3d/src/types.c, b3DefaultWorldDef), кроме числа подшагов.
    struct Settings {
        float gravity[3] = {0, -9.81f, 0};
        int substeps = 4;
        float contactHertz = 30, staticHertz = 60;  // частота контакта, Гц: пары подвижных тел и пары с неподвижным телом
        float dampingRatio = 10;                    // затухание контакта ζ; с неподвижным телом — ζ / 2
        float jointHertz = 60, jointDampingRatio = 2; // мягкость сочленений (Box3D b3DefaultJointDef); частота — не выше четверти частоты подшагов
        float contactSpeed = 3;                     // наибольшая скорость выталкивания, м/с
        float restitutionThreshold = 1;             // отскок — только при сближении быстрее, м/с
        int restitutionIterations = 2;
        int impactSweeps = 8;                       // обходов ударов упругих пар по очереди до подшагов (cubeImpacts, как
                                                    // StepSettings::impactSweeps); 0 — как у Box3D: покоящиеся шары цепочки слипаются
        float maxSpeed = 400;                       // м/с
        float damping = 0;                          // 1/с
        float sleepSpeed = 0;                       // сон островов (CubeSleep), м/с: тело покоится, пока не ушло от опорной позы дальше
                                                    // sleepSpeed · sleepTime (Jolt), — при ровном ходе это скорость ниже sleepSpeed (Box3D —
                                                    // 0,05); 0 — сна нет, каждый кадр считается всё (режим для сравнения)
        float sleepTime = 0.5f;                     // тело засыпает, когда вокруг него столько никто не двигался, с (Box3D B3_TIME_TO_SLEEP)
        int wakeDepth = 0;                          // сон по телам (режим для сравнения): рядом с движущимся телом не спят столько
                                                    // слоёв касания, остальные стоят как тела без массы; приближение — толчок дальше
                                                    // этих слоёв отскакивает; 0 — не спит весь остров кадра с движущимся телом (точно)
        float speculative = 0.01f;                  // запас точек у неподвижной пары, м
        float recycleDistance = 0.001f;             // площадка переносится без поиска до этого сдвига, м (H118)
        int pairsPerBody = 4;                       // начальные места пар на тело; пар кадра больше — места растут (countPairs)
        int islandPairs = 32;                       // остров не больше стольких пар решается целиком в общей памяти (A2a,
                                                    // не больше 32); 0 — весь решатель проходами по карте (режим для сравнения)
        int rigidPairs = 64;                        // остров не больше стольких пар решает нормали одной жёсткой задачей, а не парами
                                                    // на пружинах: столбик стоит без осадки и предела высоты; 0 — выключено, иначе от 32;
                                                    // опора жёсткого решения — только неподвижное тело: с ведомыми телами выключено
        bool shockPropagation = false;              // проход по опорам в малых островах (как World::shockPropagation у процессора): после
                                                    // нормалей пары острова идут от пола вверх и обратно, отстающая точка получает жёсткий
                                                    // импульс; режим для сравнения, у островов с жёстким решением (rigidPairs) прохода нет
        bool islandColors = true;                   // пачка островов красится заново (H129); false — цвета общей раскраски:
                                                    // ответ бит в бит с проходами по карте (режим для сравнения)
        // Режимы для сравнения (абляции): без тёплого старта между кадрами, без него на подшагах, без расслабления.
        bool carryImpulses = true, warmStart = true, relax = true;
        bool onProcessor = false; // ядра исполняет процессор (CudaDriver::host) и при карте в машине: ответ бит в бит как у карты
    };
    struct Report {
        float deepest;   // наибольшее перекрытие в начале кадров с прошлого отчёта, м
        int deepPoints;  // точек глубже 5 мм за те же кадры
        int pairs;       // пар в последнем кадре
        int touching;    // из них пар с точками
        int colors;      // цветов раскраски (без переполнения)
        int overflowPairs; // пар переполнения: у тела заняты все 64 цвета — их решает одна нить по очереди
        int reused;      // площадок, перенесённых без поиска, с прошлого отчёта
        int capacity;    // мест под пары (растут вместе с числом пар)
        int broken;      // нечисел в позициях
        float meanSpeed; // средняя скорость подвижных тел, м/с
        std::vector<int> colorSizes; // пар в каждом цвете последнего кадра: столько нитей у запуска решателя
        std::vector<int> islandPairs; // пар с точками в каждом острове последнего кадра (тела, связанные касанием)
        int busiest;                  // пар с точками у самого занятого подвижного тела: все они меняют его скорость и решаются
                                      // строго по очереди — столько шагов подряд в каждом проходе решателя, сколько бы ни было нитей
        int chain;                    // длина очереди прохода в парах: сумма по цветам самой длинной группы цвета (пары одной пары тел
                                      // нить группы принимает подряд); не меньше busiest — настолько раскраска дальше от границы
        int smallIslands;             // из них решено в общей памяти (Settings::islandPairs)
        int asleep;                   // тел спит (Settings::sleepSpeed)
    };
    // Состояние тела: центр масс, поворот главных осей (w, x, y, z), скорости, мир; спит ли оно (Settings::sleepSpeed).
    struct State {
        float position[3], orientation[4], velocity[3], spin[3];
        bool asleep = false;
    };
    CubeSystem(const std::vector<Box>& boxes, const Settings& settings); // бруски — Body::box; бруски одного размера делят форму
    // Тела движка как есть: форма — выпуклая оболочка (не больше kLargeHullVertices вершин и kLargeHullFaces граней,
    // kernels/Hulls.h), шар, капсула, цилиндр (на карте — призма из 16 сторон, как b3CreateCylinder у Box3D) или составное тело из
    // таких частей (Body::parts: CompoundBodyBuilder, в том числе невыпуклая сетка, разрезанная
    // ConvexDecomposition). Части, общие у тел (копии одного тела), делят форму на карте. Ведомое тело — тело без массы,
    // которому скорость задают снаружи: названное в led (номера тел сцены) или уже идущее (isDriven). Оно стоит в ряду
    // подвижных: идёт со своей скоростью, толкает тела с массой, сил и контактов не слушается; его ведёт CubeBodies.
    // Фильтр столкновений тела (Body::filter) действует как у процессора: пара тел, которым touches запрещает касаться,
    // не рождается. Сочленения — тоже движка как есть (в номерах тел сцены; одно из тел может быть неподвижным): шаровое,
    // шарнир, ползун и жёсткое, по рамкам в осях тел, с приводом скорости и пределами хода (SingleFreedomJoint). Чего режим
    // не считает — другой вид, пружина, трение, постоянная сила привода, — на то отказ со словами (std::runtime_error).
    // Соединённые тела друг с другом не сталкиваются.
    CubeSystem(const std::vector<Body>& bodies, const Settings& settings, const JointSet& joints = {}, const std::vector<int>& led = {});
    ~CubeSystem();
    // Стадии кадра — для наблюдателя снаружи шага (замер времени по стадиям: ему достаточно finish()).
    enum class Stage { Pairs, Manifolds, Coloring, Solve };
    void step(float dt, const std::function<void(Stage)>& after = nullptr);
    void finish() const { m_device.synchronize(); }
    std::string deviceName() const { return m_device.name(); } // кто исполняет ядра: имя видеокарты или «процессор»
    Report report();
    std::vector<State> states() const; // в порядке тел сцены
    // Для рисования — без данных решателя: позы всех кусков в порядке карты (сначала куски подвижных тел, их dynamicPieces()),
    // центр (3 числа) и поворот w, x, y, z (4 числа) на кусок; полуразмеры охвата кусков в том же порядке (у бруска — он сам).
    void poses(std::vector<float>& position, std::vector<float>& orientation) const;
    std::vector<float> halfExtents() const;
    int dynamicPieces() const { return m_dynamicPieces; }
    // Форма каждого куска в порядке карты (выпуклая оболочка в осях куска) — сетки для рисования.
    const std::vector<std::shared_ptr<const ConvexShape>>& pieceShapes() const { return m_pieceShapes; }
    const std::vector<int>& pieceBodies() const { return m_bodyOf; } // тело каждого куска на карте
    // Правки тел между шагами: скорость, поза, импульс, внешние силы, ведомые тела, взрыв (CubeBodies.h).
    CubeBodies& bodies() { return *m_bodies; }
    // Привод шарнира или ползуна joint (номер в наборе сочленений) на ходу: держать ли скорость driveSpeed, рад/с или м/с, тела b
    // относительно тела a, и с какой наибольшей силой driveStrength, Н·м или Н, — как поля SingleFreedomJoint.
    void setDrive(int joint, bool holdSpeed, float driveSpeed, float driveStrength);

private:
    struct Buffers; // массивы на карте по шагам кадра (CubeSystemMemory.h)
    struct Kernels; // ядра по именам (там же)
    struct Motion { // скорость и вращение тела сцены во float — у брусков как заданы, без пересчёта через импульс
        float velocity[3], spin[3];
    };
    CubeSystem(const std::vector<Body>& bodies, const std::vector<Motion>& motion, const Settings& settings, const JointSet& joints, const std::vector<int>& led);
    void attach(const std::vector<Body>& bodies, const std::vector<int>& order, const std::vector<CollisionFilter>& filter, const JointSet& joints);
    void scan(void* counts, void* starts, int n);
    // Шаги кадра (step), по файлу на шаг.
    void fitGrid(); // 1. пары кусков — CubeSystemBroadPhase.cpp
    void sortByCell();
    bool countPairs();
    void writePairs();
    void findPatches(float dt, int previous); // 2. площадки — CubeSystemManifolds.cpp
    int compact();                            // 3. раскраска — CubeSystemColors.cpp
    int group(int active);
    void color(int active);
    void colorRounds(int groups, int active);
    void groupByColor(int active, int groups);
    void uniteIslands(int active); // 4. острова — CubeSystemIslands.cpp
    void listIslands(int active);
    void packIslands();
    void solveIslands(const void* step, float h);
    void markFlight();
    void substeps(float dt); // 5. подшаги — CubeSystemSolver.cpp
    void solve(int phase, const void* step);
    void countRepeats(); // отчёт — CubeSystemReport.cpp

    Device m_device;
    Settings m_settings;
    int m_dynamic, m_massive, m_count, m_dynamicPieces, m_pieces, m_capacity, m_cells, m_touching = 0, m_pairWords = 0, m_extraWords = 0; // слов по четыре
                                                                                             // байта в горячей и холодной записях пары решателя
    bool m_restitution = false;                 // есть ли в сцене отскок: без него его стадия не запускается
    bool m_uneven = false;                      // есть ли тяжёлое на лёгком (kUnevenMasses): острова решает cubeSolveUnevenIslands
    std::vector<int> m_bodyOf;                  // тело каждого куска на карте
    std::vector<std::shared_ptr<const ConvexShape>> m_pieceShapes;
    std::vector<int> m_colorCount, m_colorStart; // пары каждого цвета последнего кадра и их начало в списке по цветам
    std::vector<int> m_groupCount, m_groupStart; // группы пар (пары одной пары тел) каждого цвета и их начало в groupSlots
    std::vector<int> m_bigCount;                // из них пар больших островов — их решают проходы по карте
    int m_islands = 0, m_batches = 0;            // малых островов последнего кадра и их пачек на варп
    int m_frame = 0, m_repeated = 0;             // номер кадра; кадров с прошлого отчёта, повторивших прошлый без пересчёта пар
    bool m_still = false;                       // в прошлом кадре не было живых пар (cubePairCount)
    int m_rigidMemory = 1;                      // пар, под которые отведена память больших жёстких островов (растёт)
    float m_smallestCell = 0;                   // наименьшая ячейка сетки, м, и ячеек вдоль осей при ней — память сетки отведена под них
    int m_gridCells[3] = {};
    std::unique_ptr<Buffers> m_buffers;
    std::unique_ptr<Kernels> m_kernels;
    std::unique_ptr<CubeJoints> m_joints; // сочленения сцены; без них — пусто
    std::unique_ptr<CubeSleep> m_sleep;   // сон островов; без него (sleepSpeed = 0) — пусто
    std::unique_ptr<CubeBodies> m_bodies; // правки тел между шагами
    std::unique_ptr<CubeWide> m_wide;     // большие острова пачками на широких числах — только у процессора, у карты пусто
    std::unique_ptr<DeviceArray<CollisionFilter>> m_filters; // фильтры столкновений тел на карте; без фильтров в сцене — пусто
    std::unique_ptr<DeviceArray<int>> m_rounded;             // RigidArrays::rounded; без шаров и капсул в сцене — пусто
};

} // namespace kp::gpu
