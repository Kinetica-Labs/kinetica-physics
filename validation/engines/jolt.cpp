// Jolt на общих сценах (common.h). В сборку движка не входит: исходники — research/refs/jolt, проект сборки — jolt/CMakeLists.txt
// (программа собирается потребителем цели Jolt: определения, набор команд и ABI общие с библиотекой):
//   cmake -S validation/engines/jolt -B build/jolt -DCMAKE_BUILD_TYPE=Distribution && cmake --build build/jolt -j
//
//   compare-jolt [ШАГОВ_СТОЛКНОВЕНИЙ [ПРОХОДОВ_СКОРОСТИ ПРОХОДОВ_ПОЛОЖЕНИЯ]]   по умолчанию 1, 10 и 2, как в Jolt
//   KP_THREADS=N (N > 1) — пул заданий Jolt на N потоках; без ключа — один поток. J_SLEEP=1 — сон тел Jolt, без ключа выключен.
//   J_RADIUS=м — скругление брусков и оболочек (0 — острые, как в сцене; без ключа — умолчание Jolt 5 см, у бруска не больше
//   половины тонкой стороны); J_SLOP=м — допуск проникновения (без ключа — 2 см Jolt; у Box3D 5 мм).
// Настройки Jolt — его умолчания (дискретный поиск столкновений, библиотека с -mfma и -ffp-contract=fast), кроме того, что сцена
// требует или Box3D делает сам: затухание 0, гироскопический момент у тел с неравными главными моментами (Box3D включает его сам,
// body.c), тела одного сочленения друг с другом не сталкиваются (у Jolt по умолчанию сталкиваются).
#include "stress/Stress1000.h"

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <utility>

using namespace JPH;

namespace {

constexpr ObjectLayer kStill = 0, kMoving = 1;

Vec3 toJolt(V3 v) { return Vec3(float(v.x), float(v.y), float(v.z)); }
Quat toJolt(Q q) { return Quat(float(q.x), float(q.y), float(q.z), float(q.w)); }

// Пары тел, которые друг с другом не сталкиваются: тела одного сочленения и одной положительной группы сцены. Номер группы
// столкновений Jolt — номер тела; соседи по сочленениям — короткий список у каждого тела (вызов на каждую пару-кандидата).
class SceneFilter final : public GroupFilter {
public:
    SceneFilter(const SceneSpec& s) : m_joined(s.boxes.size()) {
        for (const JointSpec& j : s.joints) m_joined[size_t(j.a)].push_back(j.b), m_joined[size_t(j.b)].push_back(j.a);
        for (const BoxSpec& b : s.boxes) m_group.push_back(b.group);
    }
    bool CanCollide(const CollisionGroup& first, const CollisionGroup& second) const override {
        const int a = int(first.GetGroupID()), b = int(second.GetGroupID());
        if (m_group[size_t(a)] != 0 && m_group[size_t(a)] == m_group[size_t(b)]) return false;
        const std::vector<int>& near = m_joined[size_t(a)];
        return std::find(near.begin(), near.end(), b) == near.end();
    }

private:
    std::vector<std::vector<int>> m_joined;
    std::vector<int> m_group;
};

// Скругление формы, м: J_RADIUS или умолчание Jolt, у бруска — не больше половины его тонкой стороны (иначе Jolt его не строит).
float radiusOf(float largest) {
    const char* key = std::getenv("J_RADIUS");
    return std::min(key ? float(std::atof(key)) : cDefaultConvexRadius, largest);
}

// Тела с неравными главными моментами (отклонение от среднего больше 20 %, как у Box3D, body.c) — с гироскопическим моментом.
bool anisotropic(const Shape& shape) {
    Mat44 axes;
    Vec3 moments;
    if (!shape.GetMassProperties().DecomposePrincipalMomentsOfInertia(axes, moments)) return true;
    const float mean = (moments.GetX() + moments.GetY() + moments.GetZ()) / 3;
    const Vec3 deviation = moments - Vec3::sReplicate(mean);
    return 2 * deviation.LengthSq() > 3 * 0.2f * 0.2f * mean * mean;
}

// Форма тела: брусок со скруглением рёбер Jolt (не больше половины тонкой стороны) или составное из оболочек и шаров.
RefConst<Shape> shapeOf(const BoxSpec& b) {
    const float density = float(b.density == 0 ? 1000 : b.density);
    const auto made = [](const ShapeSettings& settings) {
        const ShapeSettings::ShapeResult result = settings.Create();
        if (result.HasError()) throw std::runtime_error("compare-jolt: " + std::string(result.GetError().c_str()));
        return result.Get();
    };
    if (!compound(b)) {
        const Vec3 half = toJolt(b.half);
        BoxShapeSettings box(half, radiusOf(0.5f * half.ReduceMin()));
        box.SetDensity(density);
        return made(box);
    }
    StaticCompoundShapeSettings parts;
    for (const std::vector<V3>& hull : b.hulls) {
        Array<Vec3> points;
        for (const V3& p : hull) points.push_back(toJolt(p));
        ConvexHullShapeSettings* piece = new ConvexHullShapeSettings(points, radiusOf(cDefaultConvexRadius));
        piece->SetDensity(density);
        parts.AddShape(Vec3::sZero(), Quat::sIdentity(), piece);
    }
    for (const auto& [centre, radius] : b.balls) {
        SphereShapeSettings* piece = new SphereShapeSettings(float(radius));
        piece->SetDensity(density);
        parts.AddShape(toJolt(centre), Quat::sIdentity(), piece);
    }
    return made(parts);
}

// Привод и пределы сочленения сцены. Jolt считает угол и ход от положения при создании, а пределы — только вокруг него
// (нижний ≤ 0 ≤ верхний).
template <class Settings>
void limit(Settings& settings, const JointSpec& j) {
    if (j.lower >= j.upper) return;
    if (j.lower > 0 || j.upper < 0) throw std::runtime_error("compare-jolt: предел сочленения не накрывает начальное положение");
    settings.mLimitsMin = float(j.lower), settings.mLimitsMax = float(j.upper);
}

TwoBodyConstraint* jointOf(const JointSpec& j, Body& a, Body& b) {
    const RVec3 at(toJolt(j.anchor));
    const Vec3 axis = toJolt(j.axis).Normalized();
    if (j.link == Link::Weld) {
        FixedConstraintSettings s;
        s.mPoint1 = s.mPoint2 = at;
        return s.Create(a, b);
    }
    if (j.link == Link::Ball) {
        PointConstraintSettings s;
        s.mPoint1 = s.mPoint2 = at;
        return s.Create(a, b);
    }
    if (j.link == Link::Slider) {
        SliderConstraintSettings s;
        s.mPoint1 = s.mPoint2 = at;
        s.SetSliderAxis(axis);
        limit(s, j);
        s.mMotorSettings.SetForceLimit(float(j.strength));
        auto* slider = static_cast<SliderConstraint*>(s.Create(a, b));
        if (j.strength > 0) slider->SetMotorState(EMotorState::Velocity), slider->SetTargetVelocity(float(j.speed));
        return slider;
    }
    HingeConstraintSettings s;
    s.mPoint1 = s.mPoint2 = at;
    s.mHingeAxis1 = s.mHingeAxis2 = axis;
    s.mNormalAxis1 = s.mNormalAxis2 = axis.GetNormalizedPerpendicular();
    limit(s, j);
    s.mMotorSettings.SetTorqueLimit(float(j.strength));
    auto* hinge = static_cast<HingeConstraint*>(s.Create(a, b));
    if (j.strength > 0) hinge->SetMotorState(EMotorState::Velocity), hinge->SetTargetAngularVelocity(float(j.speed));
    return hinge;
}

class Runtime {
public:
    Runtime() {
        RegisterDefaultAllocator();
        Factory::sInstance = new Factory;
        RegisterTypes();
    }
    ~Runtime() {
        UnregisterTypes();
        delete Factory::sInstance;
        Factory::sInstance = nullptr;
    }
    Runtime(const Runtime&) = delete;
};

// Мир Jolt одной сцены: два слоя (неподвижные и подвижные), тела сцены по номерам, сочленения.
class Scene {
public:
    Scene(const SceneSpec& s, int velocitySteps, int positionSteps) : m_filter(new SceneFilter(s)) {
        m_layers.MapObjectToBroadPhaseLayer(kStill, BroadPhaseLayer(0)), m_layers.MapObjectToBroadPhaseLayer(kMoving, BroadPhaseLayer(1));
        m_pairs.EnableCollision(kMoving, kStill), m_pairs.EnableCollision(kMoving, kMoving);
        // Таблица слоёв против слоёв дерева считается при создании — после того, как заданы обе таблицы выше.
        m_layerFilter = std::make_unique<ObjectVsBroadPhaseLayerFilterTable>(m_layers, 2, m_pairs, 2);
        const uint n = uint(s.boxes.size());
        m_world.Init(n + 1, 0, std::max(65536u, 16 * n), std::max(10240u, 8 * n), m_layers, *m_layerFilter, m_pairs);
        m_world.SetGravity(Vec3(0, -float(gravity()), 0));
        PhysicsSettings settings = m_world.GetPhysicsSettings();
        settings.mNumVelocitySteps = uint(velocitySteps), settings.mNumPositionSteps = uint(positionSteps);
        if (const char* slop = std::getenv("J_SLOP")) settings.mPenetrationSlop = float(std::atof(slop));
        m_world.SetPhysicsSettings(settings);
        const bool filtered = !s.joints.empty() || std::any_of(s.boxes.begin(), s.boxes.end(), [](const BoxSpec& b) { return b.group != 0; });
        for (size_t i = 0; i < s.boxes.size(); ++i) add(s.boxes[i], i, filtered);
        m_world.OptimizeBroadPhase();
        for (const JointSpec& j : s.joints) m_world.AddConstraint(jointOf(j, *m_bodies[size_t(j.a)], *m_bodies[size_t(j.b)]));
    }

    void step(const SceneSpec& s, double dt, int collisionSteps, TempAllocator& scratch, JobSystem& jobs) {
        BodyInterface& bodies = m_world.GetBodyInterfaceNoLock();
        for (const PushSpec& p : s.pushes) bodies.AddForceAndTorque(m_bodies[size_t(p.body)]->GetID(), toJolt(p.force), toJolt(p.torque));
        if (m_world.Update(float(dt), collisionSteps, &scratch, &jobs) != EPhysicsUpdateError::None) throw std::runtime_error("compare-jolt: ошибка шага");
    }

    std::vector<State> read() const {
        std::vector<State> states;
        for (const Body* body : m_bodies) {
            const RVec3 p = body->GetPosition();
            const Quat q = body->GetRotation();
            const Vec3 v = body->GetLinearVelocity(), w = body->GetAngularVelocity();
            states.push_back({{p.GetX(), p.GetY(), p.GetZ()}, {q.GetW(), q.GetX(), q.GetY(), q.GetZ()}, {v.GetX(), v.GetY(), v.GetZ()},
                              {w.GetX(), w.GetY(), w.GetZ()}, !body->IsActive()});
        }
        return states;
    }

private:
    void add(const BoxSpec& b, size_t index, bool filtered) {
        const bool still = b.density == 0;
        const EMotionType motion = !still ? EMotionType::Dynamic : led(b) ? EMotionType::Kinematic : EMotionType::Static;
        const RefConst<Shape> shape = shapeOf(b);
        BodyCreationSettings info(shape, RVec3(toJolt(b.at)), toJolt(b.turn), motion, motion == EMotionType::Static ? kStill : kMoving);
        info.mFriction = float(b.friction), info.mRestitution = float(b.restitution);
        info.mLinearDamping = info.mAngularDamping = 0;
        info.mAllowSleeping = std::getenv("J_SLEEP") != nullptr;
        info.mApplyGyroscopicForce = !still && anisotropic(*shape);
        info.mLinearVelocity = toJolt(b.velocity);
        if (filtered) info.mCollisionGroup = CollisionGroup(m_filter, CollisionGroup::GroupID(index), 0);
        Body* body = m_world.GetBodyInterfaceNoLock().CreateBody(info);
        if (!body) throw std::runtime_error("compare-jolt: тел больше, чем места в мире");
        m_world.GetBodyInterfaceNoLock().AddBody(body->GetID(), still && !led(b) ? EActivation::DontActivate : EActivation::Activate);
        m_bodies.push_back(body);
    }

    BroadPhaseLayerInterfaceTable m_layers{2, 2};
    ObjectLayerPairFilterTable m_pairs{2};
    std::unique_ptr<ObjectVsBroadPhaseLayerFilterTable> m_layerFilter;
    Ref<SceneFilter> m_filter;
    PhysicsSystem m_world;
    std::vector<Body*> m_bodies;
};

} // namespace

int main(int argc, char** argv) {
    const int collisionSteps = argc > 1 ? std::atoi(argv[1]) : 1;
    const int velocitySteps = argc > 3 ? std::atoi(argv[2]) : 10, positionSteps = argc > 3 ? std::atoi(argv[3]) : 2;
    const int threads = std::getenv("KP_THREADS") ? std::max(1, std::atoi(std::getenv("KP_THREADS"))) : 1;
    if (stress::requested()) throw std::runtime_error("compare-jolt: нагрузочные сцены не описаны");
    Runtime runtime;
    TempAllocatorImplWithMallocFallback scratch(64 * 1024 * 1024);
    std::unique_ptr<JobSystem> jobs;
    if (threads > 1) jobs = std::make_unique<JobSystemThreadPool>(cMaxPhysicsJobs, cMaxPhysicsBarriers, threads - 1);
    else jobs = std::make_unique<JobSystemSingleThreaded>(cMaxPhysicsJobs);
    std::string name = "jolt " + std::to_string(collisionSteps) + (argc > 3 ? " " + std::string(argv[2]) + "/" + argv[3] : "");
    for (const char* key : {"J_RADIUS", "J_SLOP"})
        if (const char* value = std::getenv(key)) name += std::string(" ") + key + "=" + value;
    stress::compareOrStress(name, [&](const SceneSpec& s, const Play& play) {
        Scene scene(s, velocitySteps, positionSteps);
        play([&](double dt) { scene.step(s, dt, collisionSteps, scratch, *jobs); }, [&] { return scene.read(); });
    });
}
