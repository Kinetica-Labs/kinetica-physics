// Собирать как потребителя цели Jolt: определения точности, набор инструкций и ABI общие с библиотекой.
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include "../studies/GripLimit.h"
#include <string_view>

namespace {
using namespace JPH;

class JoltRuntime {
public:
    JoltRuntime() {
        RegisterDefaultAllocator();
        Factory::sInstance = new Factory;
        RegisterTypes();
    }
    ~JoltRuntime() {
        UnregisterTypes();
        delete Factory::sInstance;
        Factory::sInstance = nullptr;
    }
    JoltRuntime(const JoltRuntime&) = delete;
};

class Rig {
public:
    explicit Rig(grip::Load load) {
        // Все три тела динамические и используют один слой. Обе направляющие закреплены в мире.
        m_world.Init(16, 1, 64, 64, m_layer, m_broadFilter, m_pairFilter);
        m_world.SetGravity(Vec3::sZero());
        auto settings = m_world.GetPhysicsSettings();
        settings.mNumVelocitySteps = settings.mNumPositionSteps = 1;
        settings.mConstraintWarmStart = true;
        settings.mAllowSleeping = false;
        m_world.SetPhysicsSettings(settings);
        m_left = addBox(grip::jawPosition(grip::leftJaw, load.open), load.friction);
        m_right = addBox(grip::jawPosition(grip::rightJaw, load.open), load.friction);
        m_cube = addBox(grip::cube, load.friction);
        if (m_left && m_right && m_cube) {
            m_leftGuide = guide(*m_left);
            m_rightGuide = guide(*m_right);
        }
    }
    ~Rig() {
        for (auto* slider : {m_rightGuide, m_leftGuide})
            if (slider) m_world.RemoveConstraint(slider);
        for (auto* body : {m_cube, m_right, m_left}) {
            if (!body) continue;
            const BodyID id = body->GetID();
            m_world.GetBodyInterface().RemoveBody(id);
            m_world.GetBodyInterface().DestroyBody(id);
        }
    }
    Rig(const Rig&) = delete;

    bool step(double dt, double squeeze, double down) {
        if (!m_leftGuide || !m_rightGuide) return false;
        auto& bodies = m_world.GetBodyInterface();
        for (int i = 0; i < 8; ++i) {
            bodies.AddForce(m_left->GetID(), Vec3(float(squeeze), 0, 0));
            bodies.AddForce(m_right->GetID(), Vec3(float(-squeeze), 0, 0));
            bodies.AddForce(m_cube->GetID(), Vec3(0, float(-down), 0));
            if (m_world.Update(float(dt / 8), 1, &m_scratch, &m_jobs) != EPhysicsUpdateError::None) return false;
        }
        return true;
    }
    grip::Reading read() const {
        const double jawY = (double(m_left->GetPosition().GetY()) + m_right->GetPosition().GetY()) / 2;
        return {m_cube->GetPosition().GetY() - jawY, momentumX(*m_left), momentumX(*m_right)};
    }
private:
    Body* addBox(grip::Box b, double mu) {
        // Нулевой радиус скругления оставляет заданные плоские грани и острые рёбра.
        Ref<BoxShape> shape = new BoxShape(Vec3(float(b.halfX), float(b.halfY), float(b.halfZ)), 0);
        shape->SetDensity(float(b.density));
        BodyCreationSettings info(shape, RVec3(Real(b.x), 0, 0), Quat::sIdentity(), EMotionType::Dynamic, 0);
        info.mFriction = float(mu); // Jolt использует геометрическое среднее.
        info.mRestitution = info.mLinearDamping = info.mAngularDamping = 0;
        info.mAllowSleeping = false;
        info.mMotionQuality = EMotionQuality::Discrete;
        auto& bodies = m_world.GetBodyInterface();
        Body* body = bodies.CreateBody(info);
        if (body) bodies.AddBody(body->GetID(), EActivation::Activate);
        return body;
    }
    Constraint* guide(Body& jaw) {
        SliderConstraintSettings settings;
        settings.mPoint1 = settings.mPoint2 = jaw.GetPosition();
        settings.SetSliderAxis(Vec3::sAxisX());
        auto* slider = settings.Create(Body::sFixedToWorld, jaw);
        m_world.AddConstraint(slider);
        return slider;
    }
    static double momentumX(const Body& body) {
        return double(body.GetLinearVelocity().GetX()) / body.GetMotionProperties()->GetInverseMass();
    }
    BroadPhaseLayerInterfaceTable m_layer{1, 1};
    ObjectVsBroadPhaseLayerFilter m_broadFilter;
    ObjectLayerPairFilter m_pairFilter;
    TempAllocatorImpl m_scratch{8 * 1024 * 1024};
    JobSystemSingleThreaded m_jobs{cMaxPhysicsJobs};
    PhysicsSystem m_world;
    Body *m_left = nullptr, *m_right = nullptr, *m_cube = nullptr;
    Constraint *m_leftGuide = nullptr, *m_rightGuide = nullptr;
};
}

int main(int argc, char** argv) {
    if (argc != 2 || std::string_view(argv[1]) != "shared8") return 2;
    JoltRuntime runtime;
    grip::header();
    // Jolt сохраняет скорости и импульсы в float даже при двойной точности мировых координат.
    const char* name = sizeof(JPH::Real) == 8 ? "jolt-pos64-shared8" : "jolt-f32-shared8";
    return grip::sweep(name, [](grip::Load load) { return Rig(load); }) ? 0 : 1;
}
