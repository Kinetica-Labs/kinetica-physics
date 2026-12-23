// Экзамен трудных сцен в Box3D: мир сцены переводится телом в тело — те же оболочки, масса, моменты инерции, трение и ведомые тела.
// В сборку движка не входит; собрать, как box3d.cpp:
//   g++ -O3 -DNDEBUG -std=c++17 -Iinclude -Iresearch/refs/box3d/include validation/engines/hard_box3d.cpp examples/scenes/HardScenes.cpp \
//       build/src/libkinetica-physics.a build/box3d/src/libbox3d.a -lpthread -o build/box3d/hard-box3d
//
//   hard-box3d ИМЯ ПОДШАГОВ ГЦ_КОНТАКТА [limits|symmetry|own|genome] [ключ сцены]     у Box3D по умолчанию 4 подшага и 30 Гц
//   B3_UNITS=единиц — b3SetLengthUnitsPerMeter: допуск касания 5 мм · единиц (по умолчанию 1), настройка Box3D под мелкие тела

#include "GenomeRuns.h"

#include <box3d/box3d.h>
#include <box3d/constants.h>

#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <vector>

using kp::Body;
using kp::Vector3;

namespace {

b3Vec3 vector(Vector3 v) { return {float(v.x), float(v.y), float(v.z)}; }

void addShape(b3BodyId body, const Body& from) {
    const kp::ConvexHull* hull = from.shape->hull();
    if (!hull || from.parts) throw std::runtime_error("переведены только тела из одной оболочки");
    std::vector<b3Vec3> points;
    for (const Vector3& vertex : hull->vertices()) points.push_back(vector(vertex));
    b3HullData* data = b3CreateHull(points.data(), int(points.size()), B3_MAX_HULL_VERTICES);
    if (!data || data->vertexCount != int(points.size())) throw std::runtime_error("Box3D построил другую оболочку");
    b3ShapeDef def = b3DefaultShapeDef();
    def.density = 0, def.baseMaterial.friction = float(from.friction), def.baseMaterial.restitution = float(from.restitution);
    b3CreateHullShape(body, &def, data);
    b3DestroyHull(data);
}

b3BodyId addBody(b3WorldId world, const Body& from) {
    b3BodyDef def = b3DefaultBodyDef();
    const kp::Quaternion q = from.orientation;
    def.type = !from.isStatic() ? b3_dynamicBody : kp::isDriven(from) ? b3_kinematicBody : b3_staticBody;
    def.position = {float(from.position.x), float(from.position.y), float(from.position.z)};
    def.rotation = {{float(q.x), float(q.y), float(q.z)}, float(q.w)};
    def.linearVelocity = vector(from.linearVelocity()), def.angularVelocity = vector(from.angularVelocity());
    const b3BodyId body = b3CreateBody(world, &def);
    addShape(body, from);
    if (!from.isStatic()) {
        const Vector3 inverse = from.mass.inverseInertia;
        b3MassData mass{};
        mass.mass = float(1 / from.mass.inverseMass);
        mass.inertia.cx.x = float(1 / inverse.x), mass.inertia.cy.y = float(1 / inverse.y), mass.inertia.cz.z = float(1 / inverse.z);
        b3Body_SetMassData(body, mass);
    }
    return body;
}

struct Copy {
    b3WorldId world;
    std::vector<b3BodyId> bodies;

    Copy(const kp::World& from, float contactHertz) {
        b3WorldDef def = b3DefaultWorldDef();
        def.gravity = vector(from.gravity), def.contactHertz = contactHertz, def.enableSleep = false;
        world = b3CreateWorld(&def);
        for (const Body& body : from.bodies()) bodies.push_back(addBody(world, body));
    }
    ~Copy() { b3DestroyWorld(world); }

    void writeTo(kp::World& to) const {
        for (size_t i = 0; i < bodies.size(); ++i) {
            const b3WorldTransform pose = b3Body_GetTransform(bodies[i]);
            Body& body = to.body(kp::BodyId(int(i)));
            body.position = {kp::Real(pose.p.x), kp::Real(pose.p.y), kp::Real(pose.p.z)};
            body.orientation = {kp::Real(pose.q.s), kp::Real(pose.q.v.x), kp::Real(pose.q.v.y), kp::Real(pose.q.v.z)};
        }
    }
};

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) return std::fprintf(stderr, "hard-box3d ИМЯ ПОДШАГОВ ГЦ_КОНТАКТА [limits|symmetry|own|genome] [ключ сцены]\n"), 1;
    if (const char* units = std::getenv("B3_UNITS")) b3SetLengthUnitsPerMeter(float(std::atof(units)));
    const int substeps = std::atoi(argv[2]);
    const float contactHertz = float(std::atof(argv[3]));
    const hard::Engine engine = [&](const kp::World& start) -> hard::Stepper {
        const auto copy = std::make_shared<Copy>(start, contactHertz);
        return [copy, substeps](kp::World& world, double dt) { b3World_Step(copy->world, float(dt), substeps), copy->writeTo(world); };
    };
    return hard::runMode(argc > 4 ? argv[4] : "limits", argv[1], engine, argc > 5 ? argv[5] : nullptr);
}
