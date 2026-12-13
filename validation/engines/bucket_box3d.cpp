// Box3D на опыте study-bucket-throw KP_SWEEP: три конических ведра друг в друге (дно и 16 клиньев стенки 1 см, как
// CompoundBodyBuilder::bucket), мышь тянет ведро через край соседнего и вниз, затем отпускает; застряли — касание соседних
// вёдер глубже 5 мм через 2 с после отпускания. В сборку движка не входит; собрать, как box3d.cpp:
//   g++ -O3 -DNDEBUG -std=c++17 -Iresearch/refs/box3d/include validation/engines/bucket_box3d.cpp \
//       build-box3d/src/libbox3d.a -lpthread -o bucket-box3d
//
//   bucket-box3d [ПОДШАГОВ ГЦ_КОНТАКТА]   по умолчанию 8 подшагов и 60 Гц, как M в study-bucket-throw
//   B3_MOUSE=sample — мышь примеров Box3D (samples/sample.cpp:1271–1289: 7,5 Гц, сила не больше 100 m g, трение вращения
//   0,5 · плечо · m g); без ключа — наша мышь study-bucket-throw (8 Гц, критическое затухание, без предела силы).
#include <box3d/box3d.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kSegments = 16;

b3Vec3 around(float radius, float height, int segment)
{
    const double angle = 2 * kPi * (segment % kSegments) / kSegments;
    return {float(radius * std::cos(angle)), height, float(radius * std::sin(angle))};
}

void addHull(b3BodyId body, const std::vector<b3Vec3>& points)
{
    b3HullData* hull = b3CreateHull(points.data(), int(points.size()), B3_MAX_HULL_VERTICES);
    if (!hull) std::printf("оболочка не построена\n"), std::exit(1);
    b3ShapeDef def = b3DefaultShapeDef();
    def.density = 800;
    b3CreateHullShape(body, &def, hull);
    b3DestroyHull(hull);
}

// CompoundBodyBuilder::bucket(0,15; 0,2; 0,3; 0,01): дно — одна оболочка, стенка — 16 клиньев.
b3BodyId addBucket(b3WorldId world, float y)
{
    const float bottom = 0.15f, top = 0.2f, height = 0.3f, wall = 0.01f;
    const float inner = bottom - wall + (top - bottom) * wall / height;
    b3BodyDef def = b3DefaultBodyDef();
    def.type = b3_dynamicBody;
    def.position = {0, y, 0};
    const b3BodyId body = b3CreateBody(world, &def);
    std::vector<b3Vec3> floor{{0, 0, 0}, {0, wall, 0}};
    for (int s = 0; s < kSegments; ++s) floor.push_back(around(bottom, 0, s)), floor.push_back(around(inner, wall, s));
    addHull(body, floor);
    const float profile[4][2] = {{bottom, 0}, {top, height}, {top - wall, height}, {inner, wall}};
    for (int s = 0; s < kSegments; ++s) {
        std::vector<b3Vec3> wedge;
        for (const auto& p : profile) wedge.push_back(around(p[0], p[1], s)), wedge.push_back(around(p[0], p[1], s + 1));
        addHull(body, wedge);
    }
    return body;
}

b3Vec3 centerOf(b3BodyId body)
{
    const b3WorldTransform pose = b3Body_GetTransform(body);
    const b3Vec3 local = b3Body_GetMassData(body).center, turned = b3RotateVector(pose.q, local);
    return {float(pose.p.x) + turned.x, float(pose.p.y) + turned.y, float(pose.p.z) + turned.z};
}

// Наибольшее вдавливание касаний между соседними вёдрами, м.
double bucketDepth(const std::vector<b3BodyId>& buckets)
{
    double deepest = 0;
    for (size_t k = 0; k + 1 < buckets.size(); ++k) {
        std::vector<b3ContactData> contacts(size_t(b3Body_GetContactCapacity(buckets[k])));
        const int count = b3Body_GetContactData(buckets[k], contacts.data(), int(contacts.size()));
        for (int c = 0; c < count; ++c) {
            const b3BodyId a = b3Shape_GetBody(contacts[size_t(c)].shapeIdA), b = b3Shape_GetBody(contacts[size_t(c)].shapeIdB);
            const b3BodyId other = B3_ID_EQUALS(a, buckets[k]) ? b : a;
            if (!B3_ID_EQUALS(other, buckets[k + 1])) continue;
            for (int m = 0; m < contacts[size_t(c)].manifoldCount; ++m) {
                const b3Manifold& manifold = contacts[size_t(c)].manifolds[m];
                for (int p = 0; p < manifold.pointCount; ++p) deepest = std::max(deepest, double(-manifold.points[p].separation));
            }
        }
    }
    return deepest;
}

struct Settings {
    int substeps = 8;
    float contactHertz = 60;
    bool sampleMouse = false;
};

// Как overRim в study-bucket-throw: вверх на 0,3 м, вбок на aside, затем вниз на down — по 0,5 с.
b3Vec3 overRim(int frame, double aside, double down)
{
    const double t = (frame + 1) / 30.0;
    const double up = 0.3 * std::min(1.0, t), side = aside * std::clamp(t - 1, 0.0, 1.0), drop = down * std::clamp(t - 2, 0.0, 1.0);
    return {float(side), float(up - drop), 0};
}

double drag(const Settings& settings, int held, double aside, double down)
{
    b3WorldDef def = b3DefaultWorldDef();
    def.gravity = {0, -9.81f, 0};
    def.contactHertz = settings.contactHertz;
    def.enableSleep = false;
    const b3WorldId world = b3CreateWorld(&def);
    b3BodyDef groundDef = b3DefaultBodyDef();
    groundDef.position = {0, -0.5f, 0};
    const b3BodyId ground = b3CreateBody(world, &groundDef);
    const b3BoxHull box = b3MakeBoxHull(10, 0.5f, 10);
    b3ShapeDef groundShape = b3DefaultShapeDef();
    b3CreateHullShape(ground, &groundShape, &box.base);
    std::vector<b3BodyId> buckets;
    for (int k = 0; k < 3; ++k) buckets.push_back(addBucket(world, 0.5f * float(k)));
    const float dt = 1.0f / 60;
    for (int frame = 0; frame < 120; ++frame) b3World_Step(world, dt, settings.substeps);

    // held — номер тела в мире study-bucket-throw: 1 — нижнее ведро, 3 — верхнее.
    const b3BodyId body = buckets[size_t(held - 1)];
    const b3Vec3 grip = centerOf(body);
    b3BodyDef handDef = b3DefaultBodyDef();
    handDef.type = b3_kinematicBody;
    handDef.position = grip;
    handDef.enableSleep = false;
    const b3BodyId hand = b3CreateBody(world, &handDef);
    b3MotorJointDef joint = b3DefaultMotorJointDef();
    joint.base.bodyIdA = hand, joint.base.bodyIdB = body;
    joint.base.localFrameB.p = b3Body_GetMassData(body).center;
    const b3MassData mass = b3Body_GetMassData(body);
    const float mg = mass.mass * 9.81f;
    if (settings.sampleMouse) {
        joint.linearHertz = 7.5f, joint.linearDampingRatio = 1, joint.maxSpringForce = 100 * mg;
        const float trace = mass.inertia.cx.x + mass.inertia.cy.y + mass.inertia.cz.z;
        joint.maxVelocityTorque = 0.5f * std::sqrt(trace / (3 * mass.mass)) * mg;
    } else {
        joint.linearHertz = 8, joint.linearDampingRatio = 1, joint.maxSpringForce = FLT_MAX;
    }
    const b3JointId mouse = b3CreateMotorJoint(world, &joint);
    for (int frame = 0; frame < 150; ++frame) {
        const b3Vec3 path = overRim(frame, aside, down);
        b3Body_SetTargetTransform(hand, {{grip.x + path.x, grip.y + path.y, grip.z + path.z}, b3Quat_identity}, dt, true);
        b3World_Step(world, dt, settings.substeps);
    }
    b3DestroyJoint(mouse, true);
    for (int frame = 0; frame < 120; ++frame) b3World_Step(world, dt, settings.substeps);
    const double depth = bucketDepth(buckets);
    b3DestroyWorld(world);
    return depth;
}
} // namespace

int main(int argc, char** argv)
{
    Settings settings;
    if (argc > 2) settings.substeps = std::atoi(argv[1]), settings.contactHertz = float(std::atof(argv[2]));
    settings.sampleMouse = std::getenv("B3_MOUSE") && std::strcmp(std::getenv("B3_MOUSE"), "sample") == 0;
    int stuck = 0, total = 0;
    for (int held : {2, 3})
        for (double aside : {0.10, 0.15, 0.20})
            for (int step = 0; step < 9; ++step) {
                const double down = 0.4 + 0.2 * step, depth = drag(settings, held, aside, down);
                ++total, stuck += depth > 0.005;
                if (depth > 0.005) std::printf("  застряли: ведро %d, вбок %.2f м, вниз %.1f м, %.1f мм\n", held, aside, down, 1e3 * depth);
                std::fflush(stdout);
            }
    std::printf("Box3D %d подшагов %.0f Гц, мышь %s: застряли %d из %d\n", settings.substeps, double(settings.contactHertz),
                settings.sampleMouse ? "примеров Box3D" : "study-bucket-throw", stuck, total);
}
