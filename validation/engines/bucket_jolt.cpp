// Jolt на опыте study-bucket-throw KP_SWEEP: три конических ведра друг в друге (дно и 16 клиньев стенки 1 см, как CompoundBodyBuilder::bucket), рука
// тянет ведро через край соседнего и вниз, затем отпускает; застряли — соседние вёдра глубже 5 мм друг в друге через 2 с после
// отпускания. Тот же опыт на Box3D — bucket_box3d.cpp в истории (db761a2): застревает 16–26 из 54. В сборку движка не входит:
//   cmake -S validation/engines/jolt -B build/jolt -DCMAKE_BUILD_TYPE=Distribution && cmake --build build/jolt -j --target bucket-jolt
//
//   bucket-jolt [ШАГОВ_СТОЛКНОВЕНИЙ [ПРОХОДОВ_СКОРОСТИ ПРОХОДОВ_ПОЛОЖЕНИЯ]]   по умолчанию 1, 10 и 2, как в Jolt
//   J_SET=2 — второй набор движений; J_RADIUS=м — скругление оболочек (без ключа — умолчание Jolt 5 см: толщину стенки оно урезает само);
//   J_SLOP=м — допуск проникновения (без ключа — 2 см Jolt, больше стенки ведра); J_CAST=1 — поиск удара на пути (LinearCast).
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

using namespace JPH;

namespace {

constexpr ObjectLayer kStill = 0, kMoving = 1;
constexpr int kSegments = 16;
constexpr float kStep = 1.0f / 60, kStuck = 0.005f; // с; м — глубже этого вёдра застряли

struct Settings {
    int collisionSteps = 1, velocitySteps = 10, positionSteps = 2;
};

RefConst<Shape> made(const ShapeSettings& settings) {
    const ShapeSettings::ShapeResult result = settings.Create();
    if (result.HasError()) throw std::runtime_error("bucket-jolt: " + std::string(result.GetError().c_str()));
    return result.Get();
}

Vec3 around(float radius, float height, int segment) {
    const double angle = 2 * 3.14159265358979323846 * (segment % kSegments) / kSegments;
    return Vec3(float(radius * std::cos(angle)), height, float(radius * std::sin(angle)));
}

// CompoundBodyBuilder::bucket(0,15; 0,2; 0,3; 0,01): дно — одна оболочка, стенка — 16 клиньев.
RefConst<Shape> bucket() {
    const float bottom = 0.15f, top = 0.2f, height = 0.3f, wall = 0.01f, inner = bottom - wall + (top - bottom) * wall / height;
    const char* radius = std::getenv("J_RADIUS");
    StaticCompoundShapeSettings parts;
    const auto add = [&](const Array<Vec3>& points) {
        auto* piece = new ConvexHullShapeSettings(points, radius ? float(std::atof(radius)) : cDefaultConvexRadius);
        piece->SetDensity(800);
        parts.AddShape(Vec3::sZero(), Quat::sIdentity(), piece);
    };
    Array<Vec3> base;
    for (int s = 0; s < kSegments; ++s) base.push_back(around(bottom, 0, s)), base.push_back(around(inner, wall, s));
    add(base);
    const float profile[4][2] = {{bottom, 0}, {top, height}, {top - wall, height}, {inner, wall}};
    for (int s = 0; s < kSegments; ++s) {
        Array<Vec3> wedge;
        for (const auto& p : profile) wedge.push_back(around(p[0], p[1], s)), wedge.push_back(around(p[0], p[1], s + 1));
        add(wedge);
    }
    return made(parts);
}

// Как overRim в study-bucket-throw: вверх на 0,3 м, вбок на aside, затем вниз на down — по 0,5 с.
Vec3 overRim(int frame, float aside, float down) {
    const float t = float(frame + 1) / 30;
    return Vec3(aside * std::clamp(t - 1, 0.0f, 1.0f), 0.3f * std::min(1.0f, t) - down * std::clamp(t - 2, 0.0f, 1.0f), 0);
}

class Buckets {
public:
    Buckets(const Settings& settings, const Shape* shape) : m_steps(settings.collisionSteps) {
        m_layers.MapObjectToBroadPhaseLayer(kStill, BroadPhaseLayer(0)), m_layers.MapObjectToBroadPhaseLayer(kMoving, BroadPhaseLayer(1));
        m_pairs.EnableCollision(kMoving, kStill), m_pairs.EnableCollision(kMoving, kMoving);
        m_layerFilter = std::make_unique<ObjectVsBroadPhaseLayerFilterTable>(m_layers, 2, m_pairs, 2);
        m_world.Init(16, 0, 4096, 4096, m_layers, *m_layerFilter, m_pairs);
        m_world.SetGravity(Vec3(0, -9.81f, 0));
        PhysicsSettings physics = m_world.GetPhysicsSettings();
        physics.mNumVelocitySteps = uint(settings.velocitySteps), physics.mNumPositionSteps = uint(settings.positionSteps);
        if (const char* slop = std::getenv("J_SLOP")) physics.mPenetrationSlop = float(std::atof(slop));
        m_world.SetPhysicsSettings(physics);
        m_ground = add(made(BoxShapeSettings(Vec3(10, 0.5f, 10))), Vec3(0, -0.5f, 0), false);
        for (int k = 0; k < 3; ++k) m_buckets.push_back(add(shape, Vec3(0, 0.5f * float(k), 0), true));
    }

    void run(int frames) {
        for (int frame = 0; frame < frames; ++frame) step();
    }

    // Рука — пружина 8 Гц с критическим затуханием между центром ведра и точкой пути, без предела силы.
    void drag(int held, float aside, float down) {
        Body& body = *m_buckets[size_t(held - 1)];
        const RVec3 grip = body.GetCenterOfMassPosition();
        SixDOFConstraintSettings settings;
        settings.mPosition1 = settings.mPosition2 = grip;
        for (int axis = 0; axis < 3; ++axis) settings.mMotorSettings[axis] = MotorSettings(8, 1);
        Ref<SixDOFConstraint> hand = static_cast<SixDOFConstraint*>(settings.Create(*m_ground, body));
        for (int axis = 0; axis < 3; ++axis) hand->SetMotorState(SixDOFConstraint::EAxis(axis), EMotorState::Position);
        m_world.AddConstraint(hand);
        for (int frame = 0; frame < 150; ++frame) hand->SetTargetPositionCS(overRim(frame, aside, down)), step();
        m_world.RemoveConstraint(hand);
    }

    // Наибольшее вдавливание соседних вёдер, м, — отдельным поиском по конечным позам, без допуска и без скругления решателя.
    float depth() const {
        float deepest = 0;
        for (size_t k = 0; k + 1 < m_buckets.size(); ++k) {
            const Body &a = *m_buckets[k], &b = *m_buckets[k + 1];
            AllHitCollisionCollector<CollideShapeCollector> hits;
            CollisionDispatch::sCollideShapeVsShape(a.GetShape(), b.GetShape(), Vec3::sReplicate(1), Vec3::sReplicate(1), a.GetCenterOfMassTransform().ToMat44(),
                                                    b.GetCenterOfMassTransform().ToMat44(), SubShapeIDCreator(), SubShapeIDCreator(), CollideShapeSettings(), hits);
            for (const CollideShapeResult& hit : hits.mHits) deepest = std::max(deepest, hit.mPenetrationDepth);
        }
        return deepest;
    }

    // Точек нижнего края вёдер 2 и 3, прошедших за кадр сквозь стенку нижнего соседа (ringSides в study-bucket-throw), с начала опыта.
    int crossings() const { return m_crossings; }

    // Центр ведра k — для следа: сдвинулась ли рука с места.
    Vec3 centre(int k) const { return Vec3(m_buckets[size_t(k - 1)]->GetCenterOfMassPosition()); }

private:
    Body* add(const Shape* shape, Vec3 at, bool moving) {
        BodyCreationSettings info(shape, RVec3(at), Quat::sIdentity(), moving ? EMotionType::Dynamic : EMotionType::Static, moving ? kMoving : kStill);
        info.mFriction = 0.5f, info.mRestitution = 0, info.mLinearDamping = info.mAngularDamping = 0, info.mAllowSleeping = false;
        if (std::getenv("J_CAST")) info.mMotionQuality = EMotionQuality::LinearCast;
        Body* body = m_world.GetBodyInterfaceNoLock().CreateBody(info);
        m_world.GetBodyInterfaceNoLock().AddBody(body->GetID(), moving ? EActivation::Activate : EActivation::DontActivate);
        return body;
    }
    void step() {
        if (m_world.Update(kStep, m_steps, &m_scratch, &m_jobs) != EPhysicsUpdateError::None) throw std::runtime_error("bucket-jolt: ошибка шага");
        for (size_t pair = 0; pair < 2; ++pair)
            for (int k = 0; k < kSegments; ++k) {
                const int now = side(*m_buckets[pair], *m_buckets[pair + 1], k);
                m_crossings += m_side[pair][k] == 1 && now == 2, m_side[pair][k] = now;
            }
    }
    // Точка k нижнего края ведра upper в осях lower: 1 — внутри его наружной поверхности ниже края, 2 — снаружи ниже края, 0 — выше края.
    static int side(const Body& lower, const Body& upper, int k) {
        const RVec3 world = upper.GetPosition() + upper.GetRotation() * around(0.15f, 0, k);
        const Vec3 local = lower.GetRotation().InverseRotate(Vec3(world - lower.GetPosition()));
        const float height = local.GetY(), radius = std::hypot(local.GetX(), local.GetZ());
        if (height > 0.3f || height < -0.05f) return 0;
        return radius > 0.15f + 0.05f * std::max(0.0f, height) / 0.3f ? 2 : 1;
    }

    int m_steps, m_crossings = 0, m_side[2][kSegments] = {};
    BroadPhaseLayerInterfaceTable m_layers{2, 2};
    ObjectLayerPairFilterTable m_pairs{2};
    std::unique_ptr<ObjectVsBroadPhaseLayerFilterTable> m_layerFilter;
    PhysicsSystem m_world;
    TempAllocatorImplWithMallocFallback m_scratch{16 * 1024 * 1024};
    JobSystemSingleThreaded m_jobs{cMaxPhysicsJobs};
    Body* m_ground = nullptr;
    std::vector<Body*> m_buckets;
};

} // namespace

int main(int argc, char** argv) {
    Settings settings;
    if (argc > 1) settings.collisionSteps = std::atoi(argv[1]);
    if (argc > 3) settings.velocitySteps = std::atoi(argv[2]), settings.positionSteps = std::atoi(argv[3]);
    RegisterDefaultAllocator();
    Factory::sInstance = new Factory;
    RegisterTypes();
    const RefConst<Shape> shape = bucket();
    const bool second = std::getenv("J_SET") && std::atoi(std::getenv("J_SET")) == 2;
    int stuck = 0, total = 0, through = 0;
    float resting = 0, lifted = FLT_MAX;
    for (int held : {2, 3})
        for (float aside : {0.10f, 0.15f, 0.20f})
            for (int step = 0; step < 9; ++step) {
                Buckets scene(settings, shape);
                scene.run(120);
                resting = std::max(resting, scene.depth());
                const Vec3 start = scene.centre(held);
                const float shift = second ? 0.02f : 0, down = (second ? 0.5f : 0.4f) + 0.2f * float(step);
                scene.drag(held, aside + shift, down);
                lifted = std::min(lifted, (scene.centre(held) - start).Length());
                scene.run(120);
                const float depth = scene.depth();
                ++total, stuck += depth > kStuck, through += scene.crossings() > 0;
                if (depth > kStuck) std::printf("  застряли: ведро %d, вбок %.2f м, вниз %.1f м, %.1f мм\n", held, double(aside + shift), double(down), 1e3 * double(depth));
            }
    std::printf("Jolt %d шагов, проходов %d/%d: застряли %d из %d, сквозь стенку хоть точкой — в %d (до рывка вошли на %.1f мм, рука увела ведро не меньше чем на %.2f м)\n", settings.collisionSteps,
                settings.velocitySteps, settings.positionSteps, stuck, total, through, 1e3 * double(resting), double(lifted));
}
