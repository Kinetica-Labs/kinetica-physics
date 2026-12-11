// Box3D на общих сценах (common.h). В сборку движка не входит: исходники — research/refs/box3d.
// Собирает и прогоняет `validation/run.py box3d`; вручную:
//   cmake -S research/refs/box3d -B build/box3d -DCMAKE_BUILD_TYPE=Release -DBOX3D_SAMPLES=OFF \
//         -DBOX3D_UNIT_TESTS=OFF -DBOX3D_BENCHMARKS=OFF && cmake --build build/box3d --target box3d
//   g++ -O3 -DNDEBUG -std=c++17 -Iresearch/refs/box3d/include validation/engines/box3d.cpp \
//       build/box3d/src/libbox3d.a -lpthread -o build/box3d/compare-box3d
//
//   compare-box3d [ПОДШАГОВ [ГЦ_КОНТАКТА ГЦ_СОЧЛЕНЕНИЙ]]     по умолчанию 4 подшага, 30 и 60 Гц, как в Box3D
//   KP_THREADS=N (N > 1) — встроенный планировщик Box3D на N потоках; без ключа — один поток
//   B3_RECYCLE=метров — сдвиг пары, до которого Box3D не ищет площадку заново (b3World_SetContactRecycleDistance; у него 5 см,
//   0 — искать каждый кадр); B3_SLEEP=1 — сон островов Box3D (0,05 м/с дольше 0,5 с), без ключа выключен;
//   B3_PROFILE=1 — стадии кадра Box3D (b3World_GetProfile) в среднем за кадр: поиск пар, точки контакта, решатель и его части
//   B3_TOUCH=1 — сколько контактов с точками и сколько точек в решателе Box3D за кадр (вторая половина прогона)
//   B3_SPLIT=N — кадр N шагами Box3D по dt/N и ПОДШАГОВ/N подшагов: те же подшаги, но N поисков контакта за кадр, как у
//   быстрого шага Kinetica (SoftStep::contactUpdates = 4) — сколько стоил бы Box3D наш порядок кадра
#include "stress/Stress1000.h"
#include <box3d/box3d.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

#ifdef KP_BOX_CONTACT_PROBE
#include "BoxContactProbe.h"
#endif

// Счётчики Box3D в среднем за кадр (B3_PROFILE): контактов (пар брусков), из них в проходе точек, переиспользованных без поиска
// площадки (b3_contactRecycleFlag) и вызовов разделяющей оси с попаданиями в её кэш.
static void printCounters(const std::vector<b3Counters>& frames) {
    double contacts = 0, awake = 0, recycled = 0, sat = 0, hits = 0;
    for (const b3Counters& c : frames)
        contacts += c.contactCount, awake += c.awakeContactCount, recycled += c.recycledContactCount, sat += c.satCallCount, hits += c.satCacheHitCount;
    const double n = frames.empty() ? 1 : double(frames.size());
    std::printf("счётчики Box3D за кадр: контактов %.0f, в проходе точек %.0f, без поиска %.0f, поисков оси %.0f, из них по кэшу %.0f\n", contacts / n, awake / n,
                recycled / n, sat / n, hits / n);
}

// Стадии кадра Box3D, мс на кадр в среднем по кадрам frames (B3_PROFILE). Части решателя Box3D меряет своим главным потоком.
static void printStages(const std::vector<b3Profile>& frames) {
    const std::pair<const char*, float b3Profile::*> stages[] = {
        {"кадр", &b3Profile::step}, {"поиск пар", &b3Profile::pairs}, {"точки контакта", &b3Profile::collide}, {"решатель", &b3Profile::solve},
        {"  подготовка решателя", &b3Profile::solverSetup}, {"  подготовка пар", &b3Profile::prepareConstraints},
        {"  скорости", &b3Profile::integrateVelocities}, {"  тёплый старт", &b3Profile::warmStart}, {"  толкание", &b3Profile::solveImpulses},
        {"  позиции", &b3Profile::integratePositions}, {"  расслабление", &b3Profile::relaxImpulses}, {"  отскок", &b3Profile::restitution},
        {"  запись импульсов", &b3Profile::storeImpulses}, {"  позы тел", &b3Profile::transforms}, {"  дерево", &b3Profile::refit},
        {"  острова", &b3Profile::splitIslands}};
    for (const auto& [name, field] : stages) {
        double sum = 0;
        for (const b3Profile& p : frames) sum += p.*field;
        std::printf("стадия Box3D %-22s %8.3f мс на кадр\n", name, frames.empty() ? 0.0 : sum / double(frames.size()));
    }
}

// Касающиеся контакты тел ids в этот момент (B3_TOUCH): число контактов с точками, число точек, наибольшее число точек у контакта.
// Контакт лежит у обоих тел — считается по номеру один раз.
static std::array<int, 3> touching(const std::vector<b3BodyId>& ids) {
    std::set<int> seen;
    std::array<int, 3> total{0, 0, 0};
    std::vector<b3ContactData> data;
    for (b3BodyId id : ids) {
        data.resize(size_t(b3Body_GetContactCapacity(id)));
        const int n = b3Body_GetContactData(id, data.data(), int(data.size()));
        for (int k = 0; k < n; ++k) {
            if (!seen.insert(data[size_t(k)].contactId.index1).second) continue;
            int points = 0;
            for (int m = 0; m < data[size_t(k)].manifoldCount; ++m) points += data[size_t(k)].manifolds[m].pointCount;
            if (points > 0) ++total[0], total[1] += points, total[2] = std::max(total[2], points);
        }
    }
    return total;
}

// Среднее по кадрам второй половины прогона (первая — падение): контактов с точками, точек, точек на контакт.
static void printTouch(const std::vector<std::array<int, 3>>& frames) {
    double contacts = 0, points = 0, widest = 0;
    const size_t from = frames.size() / 2;
    for (size_t f = from; f < frames.size(); ++f) contacts += frames[f][0], points += frames[f][1], widest = std::max(widest, double(frames[f][2]));
    const double n = double(frames.size() - from);
    std::printf("касающиеся контакты Box3D за кадр (вторая половина): с точками %.0f, точек %.0f (%.2f на контакт, наибольшее %.0f)\n", contacts / n, points / n, points / std::max(contacts, 1.0), widest);
}

// Одна строка на шаг, до усреднения профиля. Внешний таймер запускается отдельно.
static void writeFrameProfiles(const std::vector<b3Profile>& stages, const std::vector<b3Counters>& counters,
                               const std::vector<std::array<int, 3>>& touch) {
    const char* path = std::getenv("B3_FRAMES_OUT");
    if (!path) return;
    if (touch.size() != stages.size() || counters.size() != stages.size() || stages.empty()) throw std::runtime_error("B3_PROFILE and B3_TOUCH required");
    std::FILE* f = std::fopen(path, "w");
    if (!f) throw std::runtime_error(std::string("Cannot open ") + path);
    std::fputs("frame,step,pairs,collide,solve,setup,prepare,velocities,warm,push,motion,relax,bounce,store,transforms,tree,islands,contacts,awake,recycled,sat,sat_hits,manifolds,rows\n", f);
    for (size_t i = 0; i < stages.size(); ++i) {
        const auto& p = stages[i];
        const auto& c = counters[i];
        std::fprintf(f, "%zu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,%d,%d,%d\n",
                     i, p.step, p.pairs, p.collide, p.solve, p.solverSetup, p.prepareConstraints, p.integrateVelocities, p.warmStart, p.solveImpulses,
                     p.integratePositions, p.relaxImpulses, p.restitution, p.storeImpulses, p.transforms, p.refit, p.splitIslands, c.contactCount, c.awakeContactCount,
                     c.recycledContactCount, c.satCallCount, c.satCacheHitCount, touch[i][0], touch[i][1]);
    }
    if (std::fclose(f) != 0) throw std::runtime_error(std::string("Cannot write ") + path);
}

static b3Vec3 toBox3d(V3 v) { return {float(v.x), float(v.y), float(v.z)}; }

// Рамка сочленения в осях тела: начало — точка сочленения, главная ось Box3D (z у шарнира, x у ползуна) — вдоль оси сцены.
// Рамки двух тел в начале сцены совпадают в мире: от этого положения Box3D считает угол шарнира и ход ползуна.
static b3Transform frameOf(const BoxSpec& body, const JointSpec& j) {
    const b3Quat turn{{float(body.turn.x), float(body.turn.y), float(body.turn.z)}, float(body.turn.w)};
    const b3Vec3 main = j.link == Link::Slider ? b3Vec3{1, 0, 0} : b3Vec3{0, 0, 1};
    const b3Quat frame = j.link == Link::Weld ? b3Quat_identity : b3ComputeQuatBetweenUnitVectors(main, toBox3d(j.axis));
    return {toBox3d(unrotate(body.turn, j.anchor - body.at)), b3InvMulQuat(turn, frame)};
}

static b3JointDef baseOf(b3JointDef base, const std::vector<b3BodyId>& ids, const SceneSpec& s, const JointSpec& j, float hertz) {
    base.bodyIdA = ids[size_t(j.a)], base.bodyIdB = ids[size_t(j.b)], base.constraintHertz = hertz;
    base.localFrameA = frameOf(s.boxes[size_t(j.a)], j), base.localFrameB = frameOf(s.boxes[size_t(j.b)], j);
    return base;
}

static void addJoint(b3WorldId world, const std::vector<b3BodyId>& ids, const SceneSpec& s, const JointSpec& j, float hertz) {
    const bool driven = j.strength > 0, limited = j.lower < j.upper;
    if (j.link == Link::Weld) {
        b3WeldJointDef d = b3DefaultWeldJointDef();
        d.base = baseOf(d.base, ids, s, j, hertz);
        b3CreateWeldJoint(world, &d);
    } else if (j.link == Link::Slider) {
        b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
        d.base = baseOf(d.base, ids, s, j, hertz);
        d.enableMotor = driven, d.motorSpeed = float(j.speed), d.maxMotorForce = float(j.strength);
        d.enableLimit = limited, d.lowerTranslation = float(j.lower), d.upperTranslation = float(j.upper);
        b3CreatePrismaticJoint(world, &d);
    } else {
        b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
        d.base = baseOf(d.base, ids, s, j, hertz);
        d.enableMotor = driven, d.motorSpeed = float(j.speed), d.maxMotorTorque = float(j.strength);
        d.enableLimit = limited, d.lowerAngle = float(j.lower), d.upperAngle = float(j.upper);
        b3CreateRevoluteJoint(world, &d);
    }
}

// Оболочка сложного тела (BoxSpec::hulls) — одна на набор точек; живёт до конца сцены (уничтожает её вызывающий).
// Оболочка Box3D — не больше B3_MAX_HULL_VERTICES вершин, граней и рёбер: точки как есть, если оболочка из них строится, иначе их
// крайние точки вдоль всё меньшего числа направлений (extremePoints) — как у окна редактора (kinetica-dev,
// plugins/physics/box3d/Box3dWorld.cpp, boundedHull): Box3D окна считает эти, более грубые оболочки.
static const b3HullData* hullOf(const std::vector<V3>& points, std::map<std::vector<double>, b3HullData*>& hulls) {
    std::vector<double> key;
    for (const V3& p : points) key.insert(key.end(), {p.x, p.y, p.z});
    b3HullData*& hull = hulls[key];
    const auto make = [](const std::vector<V3>& some) {
        std::vector<b3Vec3> vertices;
        for (const V3& p : some) vertices.push_back(toBox3d(p));
        return b3CreateHull(vertices.data(), int(vertices.size()), B3_MAX_HULL_VERTICES);
    };
    if (!hull && points.size() <= 256) hull = make(points);
    for (int directions : {120, 80, 48, 26})
        if (!hull && int(points.size()) > directions) hull = make(extremePoints(points, directions));
    if (!hull) throw std::runtime_error("b3CreateHull: оболочка больше пределов Box3D");
    return hull;
}

int main(int argc, char** argv) {
    const int substeps = argc > 1 ? std::atoi(argv[1]) : 4;
    const float contactHertz = argc > 3 ? float(std::atof(argv[2])) : b3DefaultWorldDef().contactHertz;
    const float jointHertz = argc > 3 ? float(std::atof(argv[3])) : b3DefaultWeldJointDef().base.constraintHertz;
    const std::string stiffness = argc > 3 ? " " + std::string(argv[2]) + "/" + argv[3] + " Гц" : "";
    const bool stressRun = stress::requested();
    const int split = std::getenv("B3_SPLIT") ? std::max(1, std::atoi(std::getenv("B3_SPLIT"))) : 1;
    if (stressRun) stress::require(substeps == 1, "stress requires one substep per external call");
    stress::compareOrStress("box3d " + std::to_string(substeps) + stiffness, [&](const SceneSpec& s, const Play& play) {
        b3WorldDef wd = b3DefaultWorldDef();
        if (const char* threads = std::getenv("KP_THREADS")) wd.workerCount = std::atoi(threads); // > 1 — встроенный планировщик Box3D
        wd.contactHertz = contactHertz;
        wd.gravity = {0, -float(gravity()), 0};
        wd.enableSleep = std::getenv("B3_SLEEP") != nullptr;
        const b3WorldId world = b3CreateWorld(&wd);
        if (const char* recycle = std::getenv("B3_RECYCLE")) b3World_SetContactRecycleDistance(world, float(std::atof(recycle)));
        if (stressRun) b3World_EnableWarmStarting(world, true);
        std::vector<b3BodyId> ids;
        std::vector<b3Profile> stages;
        std::vector<b3Counters> counters;
        std::vector<std::array<int, 3>> touch; // за кадр: контактов с точками, точек, наибольшее число точек у контакта (B3_TOUCH)
        std::map<std::vector<double>, b3HullData*> hulls;
        for (const BoxSpec& b : s.boxes) {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b.density != 0 ? b3_dynamicBody : led(b) ? b3_kinematicBody : b3_staticBody;
            bd.position = toBox3d(b.at), bd.linearVelocity = toBox3d(b.velocity);
            bd.rotation = {{float(b.turn.x), float(b.turn.y), float(b.turn.z)}, float(b.turn.w)};
            const b3BodyId id = b3CreateBody(world, &bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = float(b.density == 0 ? 1000 : b.density);
            sd.baseMaterial.friction = float(b.friction);
            if (stressRun) sd.baseMaterial.restitution = 0;
            if (b.restitution != 0) sd.baseMaterial.restitution = float(b.restitution);
            b3BoxHull box = b3MakeBoxHull(float(b.half.x), float(b.half.y), float(b.half.z));
            if (!compound(b)) b3CreateHullShape(id, &sd, &box.base);
            for (const std::vector<V3>& hull : b.hulls) b3CreateHullShape(id, &sd, hullOf(hull, hulls)); // сложное тело — оболочки в осях тела
            for (const auto& [centre, radius] : b.balls) {
                const b3Sphere ball{toBox3d(centre), float(radius)};
                b3CreateSphereShape(id, &sd, &ball);
            }
            ids.push_back(id);
        }
        for (const JointSpec& j : s.joints) addJoint(world, ids, s, j, jointHertz);
#ifdef KP_BOX_CONTACT_PROBE
        BoxContactProbe probe(world, ids);
#endif
        play([&](double dt) {
            for (const PushSpec& p : s.pushes) b3Body_ApplyForceToCenter(ids[size_t(p.body)], toBox3d(p.force), true), b3Body_ApplyTorque(ids[size_t(p.body)], toBox3d(p.torque), true);
            b3Profile frame{};
#ifdef KP_BOX_CONTACT_PROBE
            probe.begin();
#endif
            for (int k = 0; k < split; ++k) {
                b3World_Step(world, float(dt / split), substeps / split);
                const b3Profile step = b3World_GetProfile(world); // поля — только float: сумма по шагам кадра поле за полем
                for (size_t f = 0; f < sizeof(b3Profile) / sizeof(float); ++f) reinterpret_cast<float*>(&frame)[f] += reinterpret_cast<const float*>(&step)[f];
            }
#ifdef KP_BOX_CONTACT_PROBE
            probe.record();
#endif
            if (std::getenv("B3_PROFILE")) stages.push_back(frame), counters.push_back(b3World_GetCounters(world));
            if (std::getenv("B3_TOUCH")) touch.push_back(touching(ids));
        }, [&] {
            std::vector<State> st;
            for (b3BodyId id : ids) {
                const b3Pos p = b3Body_GetPosition(id);
                const b3Quat q = b3Body_GetRotation(id);
                const b3Vec3 v = b3Body_GetLinearVelocity(id), w = b3Body_GetAngularVelocity(id);
                st.push_back({{p.x, p.y, p.z}, {q.s, q.v.x, q.v.y, q.v.z}, {v.x, v.y, v.z}, {w.x, w.y, w.z}, !b3Body_IsAwake(id)});
            }
            return st; });
        writeFrameProfiles(stages, counters, touch);
        if (!stages.empty()) printStages(stages), printCounters(counters);
        if (!touch.empty()) printTouch(touch);
        b3DestroyWorld(world);
        for (auto& [points, hull] : hulls) b3DestroyHull(hull);
    });
}
