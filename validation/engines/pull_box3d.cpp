// Box3D — третий судья для gpu-pull: стопка из десяти кубов (examples/scenes, stack: кубы 0,4 м, 1000 кг/м³, пол 20 × 20 м, трение
// 0,5) тем же рывком: цель — центр тела в начале плюс смещение, пройденное равномерно за секунды тяги, ещё 0,5 с цель стоит;
// импульс в центр раз за кадр J = −s m (v + β (x − цель)), 5 Гц, ζ = 0,7, не больше 50 весов тела за кадр. Отпускает и ждёт
// покоя: 0,5 с подряд ни одно тело не быстрее 1 см/с и 0,1 рад/с, не дольше 20 с. Сна нет.
// Сборка (на стенде, рядом с compare-box3d):
//   g++ -O2 -std=c++17 -Iresearch/refs/box3d/include validation/engines/pull_box3d.cpp build-box3d/src/libbox3d.a -lpthread
//       -o build-box3d/pull-box3d
// Запуск: pull-box3d [тело [dx dy dz [секунд_тяги [подшагов [Гц_контакта]]]]] — по умолчанию тело 6, (1, 0, 0) м за 1 с, 4 подшага
// и 30 Гц, как у Box3D. Тело 0 — пол, как у gpu-pull. KP_POSES=1 — места тел в покое; KP_TRACE_BODY=номер — как у gpu-pull:
// место тела, наклон его и верхнего куба, скольжение нижней точки по телу под ним; KP_FORCE_BODY=1 — до 0,6 с
// окнами по 0,05 с силы опоры и трения снизу на тянутое тело и на столбик над ним, балансом импульса, как у gpu-pull, и центр
// давления точек контакта Box3D против заднего ребра тела. Последняя строка — JSON с теми же именами,
// что у gpu-pull («_world_» здесь — Box3D).
#include <box3d/box3d.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>
#include <vector>

namespace {

constexpr float kFrame = 1.0f / 60, kGravity = 9.81f;

b3Vec3 add(b3Vec3 a, b3Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
b3Vec3 scale(float s, b3Vec3 a) { return {s * a.x, s * a.y, s * a.z}; }
float length(b3Vec3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
b3Vec3 position(b3BodyId id) {
    const b3Pos p = b3Body_GetPosition(id);
    return {float(p.x), float(p.y), float(p.z)};
}

// Импульс мягкой связи центра тела массы mass к цели за кадр — тот же, что у gpu-pull.
b3Vec3 pullImpulse(float mass, b3Vec3 x, b3Vec3 v, b3Vec3 target) {
    const float omega = 2 * 3.14159265f * 5, zeta = 0.7f, a1 = 2 * zeta + kFrame * omega, a2 = kFrame * omega * a1;
    const b3Vec3 j = scale(-(a2 / (1 + a2)) * mass, add(v, scale(omega / a1, add(x, scale(-1, target)))));
    const float most = 50 * kGravity * kFrame * mass, size = length(j);
    return size > most ? scale(most / size, j) : j;
}

std::vector<b3BodyId> stackOf(b3WorldId world) {
    std::vector<b3BodyId> ids;
    const auto add = [&](b3Vec3 half, b3Vec3 at, bool moving) {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = moving ? b3_dynamicBody : b3_staticBody, bd.position = {at.x, at.y, at.z};
        const b3BodyId id = b3CreateBody(world, &bd);
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.density = 1000, sd.baseMaterial.friction = 0.5f, sd.baseMaterial.restitution = 0;
        b3BoxHull box = b3MakeBoxHull(half.x, half.y, half.z);
        b3CreateHullShape(id, &sd, &box.base);
        ids.push_back(id);
    };
    add({10, 0.5f, 10}, {0, -0.5f, 0}, false);
    for (int k = 0; k < 10; ++k) add({0.2f, 0.2f, 0.2f}, {0, 0.2f + 0.4f * float(k), 0}, true);
    return ids;
}

// Наклон тела вокруг z, градусы: плюс — верх назад, к −x (как у gpu-pull).
double leanOf(b3BodyId id) {
    const b3Vec3 up = b3Body_GetWorldVector(id, {0, 1, 0});
    return std::atan2(-double(up.x), double(up.y)) * 57.29577951308232;
}

void traceColumn(const std::vector<b3BodyId>& ids, int body, double t) {
    const b3BodyId id = ids[size_t(body)];
    const b3Pos point = b3Body_GetWorldPoint(id, {0, -0.2f, 0});
    const double slip = double(b3Body_GetWorldPointVelocity(id, point).x - b3Body_GetWorldPointVelocity(ids[size_t(body - 1)], point).x);
    std::printf("  след %4.1f с  Box3D x %6.3f наклон %6.1f° верх %6.1f° скольжение %+6.3f\n", t, double(position(id).x), leanOf(id), leanOf(ids.back()), slip);
}

// Силы снизу на тело body и на столбик над ним — как ForceTrace у gpu-pull: F = (ΔP − J) / Δt − M g, P = Σ m v группы тел
// body..10 или body + 1..10, J — тяга за окно.
b3Vec3 minus(b3Vec3 a, b3Vec3 b) { return add(a, scale(-1, b)); }

b3Vec3 momentumOf(const std::vector<b3BodyId>& ids, int first) {
    b3Vec3 p{};
    for (size_t k = size_t(first); k < ids.size(); ++k) p = add(p, scale(b3Body_GetMass(ids[k]), b3Body_GetLinearVelocity(ids[k])));
    return p;
}

float massOf(const std::vector<b3BodyId>& ids, int first) {
    float m = 0;
    for (size_t k = size_t(first); k < ids.size(); ++k) m += b3Body_GetMass(ids[k]);
    return m;
}

// Плечо изнутри Box3D: центр давления точек контакта тела upper с телом lower по импульсам последнего подшага, по x от центра
// нижней грани upper, мм; и сколько точек давят. Якоря точек отсчитаны от центра тела в начале шага — centre и face оттуда же.
std::pair<double, int> pressureOf(b3BodyId upper, b3BodyId lower, b3Vec3 centre, float face) {
    b3ContactData data[16];
    const int count = b3Body_GetContactData(upper, data, 16);
    double sum = 0, moment = 0;
    int pressing = 0;
    for (int c = 0; c < count; ++c) {
        const bool upperIsA = b3Shape_GetBody(data[c].shapeIdA).index1 == upper.index1;
        if (b3Shape_GetBody(upperIsA ? data[c].shapeIdB : data[c].shapeIdA).index1 != lower.index1) continue;
        for (int m = 0; m < data[c].manifoldCount; ++m)
            for (int k = 0; k < data[c].manifolds[m].pointCount; ++k) {
                const b3ManifoldPoint& point = data[c].manifolds[m].points[k];
                const double x = double(centre.x) + double(upperIsA ? point.anchorA.x : point.anchorB.x);
                sum += double(point.normalImpulse), moment += x * double(point.normalImpulse), pressing += point.normalImpulse > 0;
            }
    }
    return {sum > 0 ? 1000 * (moment / sum - double(face)) : 0.0, pressing};
}

// Поза в начале шага: центры тел body и body + 1, x центров их нижних граней и заднего (−x) верхнего ребра тела body.
struct StepStart {
    b3Vec3 lower, upper;
    float lowerFace, upperFace, edge;
};

StepStart stepStartOf(const std::vector<b3BodyId>& ids, int body) {
    const b3BodyId lower = ids[size_t(body)], upper = ids[size_t(body + 1)];
    return {position(lower), position(upper), float(b3Body_GetWorldPoint(lower, {0, -0.2f, 0}).x), float(b3Body_GetWorldPoint(upper, {0, -0.2f, 0}).x),
            float(b3Body_GetWorldPoint(lower, {-0.2f, 0.2f, 0}).x)};
}

void printForces(const std::vector<b3BodyId>& ids, const b3Vec3 opening[2], b3Vec3 pulled, int body, float window, double t, const StepStart& at) {
    const b3Vec3 below = add(scale(1 / window, minus(minus(momentumOf(ids, body), opening[0]), pulled)), {0, massOf(ids, body) * kGravity, 0});
    const b3Vec3 column = add(scale(1 / window, minus(momentumOf(ids, body + 1), opening[1])), {0, massOf(ids, body + 1) * kGravity, 0});
    const auto ratio = [](b3Vec3 f) { return f.y > 0 ? double(std::sqrt(f.x * f.x + f.z * f.z) / f.y) : 0.0; };
    const auto [belowPoints, belowCount] = pressureOf(ids[size_t(body)], ids[size_t(body - 1)], at.lower, at.lowerFace);
    const auto [columnPoints, columnCount] = pressureOf(ids[size_t(body + 1)], ids[size_t(body)], at.upper, at.upperFace);
    std::printf("  силы %4.2f с  %-9s на %d: опора %5.0f трение %+5.0f (%.2f)   на %d: опора %5.0f трение %+5.0f (%.2f)"
                "   точки Box3D: на %d %+4.0f мм (%d), на %d %+4.0f мм (%d), заднее ребро %d %+4.0f мм\n",
                t, "Box3D", body, double(below.y), double(below.x), ratio(below), body + 1, double(column.y), double(column.x), ratio(column), body, belowPoints,
                belowCount, body + 1, columnPoints, columnCount, body, 1000 * double(at.edge - at.upperFace));
}

bool resting(b3BodyId id) { return length(b3Body_GetLinearVelocity(id)) < 0.01f && length(b3Body_GetAngularVelocity(id)) < 0.1f; }

} // namespace

int main(int argc, char** argv) {
    const int body = argc > 1 ? std::atoi(argv[1]) : 6;
    const b3Vec3 offset = argc > 4 ? b3Vec3{float(std::atof(argv[2])), float(std::atof(argv[3])), float(std::atof(argv[4]))} : b3Vec3{1, 0, 0};
    const float moving = argc > 5 ? float(std::atof(argv[5])) : 1, release = moving + 0.5f;
    const int substeps = argc > 6 ? std::atoi(argv[6]) : 4;
    b3WorldDef wd = b3DefaultWorldDef();
    if (argc > 7) wd.contactHertz = float(std::atof(argv[7]));
    wd.gravity = {0, -kGravity, 0}, wd.enableSleep = false;
    const b3WorldId world = b3CreateWorld(&wd);
    const std::vector<b3BodyId> ids = stackOf(world);
    std::vector<b3Vec3> start;
    for (b3BodyId id : ids) start.push_back(position(id));
    const b3BodyId held = ids[size_t(body)];
    const float mass = b3Body_GetMass(held);
    double restAt = -1;
    const bool forced = std::getenv("KP_FORCE_BODY") != nullptr;
    const int window = 3;
    b3Vec3 opening[2] = {momentumOf(ids, body), momentumOf(ids, body + 1)}, pulled{};
    for (int n = 0, quiet = 0; n < int((release + 20) / kFrame) && quiet < 30; ++n) {
        const float t = float(n) * kFrame;
        if (t < release) {
            const b3Vec3 target = add(start[size_t(body)], scale(t < moving ? t / moving : 1, offset));
            const b3Vec3 j = pullImpulse(mass, position(held), b3Body_GetLinearVelocity(held), target);
            b3Body_ApplyLinearImpulseToCenter(held, j, true);
            pulled = add(pulled, j);
        }
        const StepStart stepStart = stepStartOf(ids, body);
        b3World_Step(world, kFrame, substeps);
        if (forced && (n + 1) % window == 0) {
            if (t < 0.6f) printForces(ids, opening, pulled, body, window * kFrame, double(t + kFrame), stepStart);
            opening[0] = momentumOf(ids, body), opening[1] = momentumOf(ids, body + 1), pulled = b3Vec3{};
        }
        if (const char* traced = std::getenv("KP_TRACE_BODY"); traced && (n + 1) % 6 == 0 && t < release + 0.5f) traceColumn(ids, std::atoi(traced), double(t + kFrame));
        if (t < release) continue;
        bool still = true;
        for (size_t i = 1; i < ids.size(); ++i) still = still && resting(ids[i]);
        quiet = still ? quiet + 1 : 0;
        if (quiet == 30) restAt = double(t - release) - 0.5;
    }
    double potential = 0, kinetic = 0, total = 0;
    b3Vec3 centre{};
    for (size_t i = 1; i < ids.size(); ++i) {
        const float m = b3Body_GetMass(ids[i]);
        const b3Vec3 x = position(ids[i]), v = b3Body_GetLinearVelocity(ids[i]);
        potential += double(m) * kGravity * double(x.y - start[i].y), kinetic += 0.5 * double(m) * double(v.x * v.x + v.y * v.y + v.z * v.z);
        total += m, centre = add(centre, scale(m, x));
        if (std::getenv("KP_POSES")) std::printf("  тело %3zu  Box3D (%7.3f %7.3f %7.3f)\n", i, double(x.x), double(x.y), double(x.z));
    }
    centre = scale(float(1 / total), centre);
    std::printf("Box3D, стопка, тело %d, смещение (%g, %g, %g) м за %g с, %d подшагов, %g Гц: покой через %.2f с, потенциальная энергия %+.3f Дж, "
                "центр масс (%.3f %.3f %.3f)\n",
                body, double(offset.x), double(offset.y), double(offset.z), double(moving), substeps, double(wd.contactHertz), restAt, potential,
                double(centre.x), double(centre.y), double(centre.z));
    std::printf("{\"study\":\"pull\",\"scene\":\"stack\",\"device\":\"box3d\",\"body\":%d,\"offset\":[%g,%g,%g],\"substeps\":%d,\"hertz\":%g,\"rest_world_s\":%.2f,"
                "\"potential_world_j\":%.4f,\"kinetic_world_j\":%.6f,\"centre\":[%.4f,%.4f,%.4f]}\n",
                body, double(offset.x), double(offset.y), double(offset.z), substeps, double(wd.contactHertz), restAt, potential, kinetic, double(centre.x),
                double(centre.y), double(centre.z));
    b3DestroyWorld(world);
    return 0;
}
