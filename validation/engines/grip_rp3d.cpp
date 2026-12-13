// Адаптер общего опыта захвата. RP3D обновляет контакты и прикладывает силы каждый подшаг.
#include "../studies/GripLimit.h"
#include "../studies/GripSensitivity.h"
#include <vector> // у этой версии RP3D публичные заголовки используют std::vector
#include <string_view>
#include <reactphysics3d/reactphysics3d.h>
#include "RpWindowsAllocator.h"

namespace {
using namespace reactphysics3d;

class Rig {
public:
    Rig(grip::Load load, bool singlePass, decimal persistDistance = 0) {
        initialize(load, singlePass, persistDistance);
    }
#ifdef KP_RP3D_MEMORY_STUDY
    Rig(grip::Load load, bool singlePass, MemoryAllocator& base) : m_common(&base) {
        initialize(load, singlePass, 0);
    }
#endif
private:
    void initialize(grip::Load load, bool singlePass, decimal persistDistance) {
        PhysicsWorld::WorldSettings settings;
        if (persistDistance > 0) settings.persistentContactDistanceThreshold = persistDistance;
        settings.gravity = Vector3(0, 0, 0);
        settings.isSleepingEnabled = false;
        if (singlePass) {
            settings.defaultVelocitySolverNbIterations = 1;
            settings.defaultPositionSolverNbIterations = 1;
        }
        m_world = m_common.createPhysicsWorld(settings);
        auto* anchor = m_world->createRigidBody(Transform::identity());
        anchor->setType(BodyType::STATIC);
        m_left = addBox(grip::jawPosition(grip::leftJaw, load.open), load.friction);
        m_right = addBox(grip::jawPosition(grip::rightJaw, load.open), load.friction);
        m_cube = addBox(grip::cube, load.friction);
        for (auto* jaw : {m_left, m_right}) {
            SliderJointInfo slider(anchor, jaw, jaw->getTransform().getPosition(), Vector3(1, 0, 0));
            slider.isCollisionEnabled = false;
            m_world->createJoint(slider);
        }
    }
public:
    ~Rig() { m_common.destroyPhysicsWorld(m_world); }
    Rig(const Rig&) = delete;
    bool step(double dt, double squeeze, double down) {
        for (int i = 0; i < 8; ++i) {
            m_left->applyWorldForceAtCenterOfMass(Vector3(decimal(squeeze), 0, 0));
            m_right->applyWorldForceAtCenterOfMass(Vector3(-squeeze, 0, 0));
            m_cube->applyWorldForceAtCenterOfMass(Vector3(0, decimal(-down), 0));
            m_world->update(decimal(dt / 8));
        }
        return true;
    }
    grip::Reading read() const {
        const double jawY = (double(m_left->getTransform().getPosition().y) + m_right->getTransform().getPosition().y) / 2;
        return {m_cube->getTransform().getPosition().y - jawY,
                double(m_left->getMass()) * m_left->getLinearVelocity().x,
                double(m_right->getMass()) * m_right->getLinearVelocity().x};
    }
private:
    RigidBody* addBox(grip::Box b, double mu) {
        auto* body = m_world->createRigidBody(Transform(Vector3(decimal(b.x), 0, 0), Quaternion::identity()));
        auto* shape = m_common.createBoxShape(Vector3(decimal(b.halfX), decimal(b.halfY), decimal(b.halfZ)));
        auto& material = body->addCollider(shape, Transform::identity())->getMaterial();
        material.setFrictionCoefficient(decimal(mu));
        material.setBounciness(0);
        material.setMassDensity(decimal(b.density));
        body->updateMassPropertiesFromColliders();
        return body;
    }
#ifdef _WIN32
    RpWindowsAllocator m_allocator;
    PhysicsCommon m_common{&m_allocator};
#else
    PhysicsCommon m_common;
#endif
    PhysicsWorld* m_world;
    RigidBody *m_left, *m_right, *m_cube;
};
}

#ifndef KP_RP3D_MEMORY_STUDY
int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "sensitivity") {
        grip::sensitivityHeader();
        bool complete = true;
        for (double distance : {0.015, 0.030, 0.060})
            complete &= grip::sensitivity(sizeof(decimal) == 8 ? "rp3d-f64" : "rp3d-f32", "persistence_m", distance,
                                          [distance](grip::Load load) { return Rig(load, true, decimal(distance)); });
        return complete ? 0 : 1;
    }
    const bool shared = argc == 2 && std::string_view(argv[1]) == "shared8";
    if (argc != 1 && !shared) return 2;
    grip::header();
    const char* name = sizeof(decimal) == sizeof(double) ? "rp3d-f64" : "rp3d-f32";
    if (shared) name = sizeof(decimal) == sizeof(double) ? "rp3d-f64-shared8" : "rp3d-f32-shared8";
    return grip::sweep(name, [shared](grip::Load load) { return Rig(load, shared); }) ? 0 : 1;
}
#endif
