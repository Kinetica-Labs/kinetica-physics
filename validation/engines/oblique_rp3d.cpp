// Геометрия и оракул общие у всех движков. Один update, один проход скорости и один положения.
#include "../studies/ObliqueGrip.h"
#include <vector>
#include <reactphysics3d/reactphysics3d.h>
#ifdef _WIN32
#include <malloc.h>
#endif

namespace {
using namespace oblique;
using namespace reactphysics3d;

#ifdef _WIN32
class AlignedAllocator final : public MemoryAllocator {
    void* allocate(size_t bytes) override { return _aligned_malloc(bytes, GLOBAL_ALIGNMENT); }
    void release(void* memory, size_t) override { _aligned_free(memory); }
};
#endif

class Clamp {
public:
    explicit Clamp(std::array<double, 2> mu) {
        PhysicsWorld::WorldSettings settings;
        settings.gravity = Vector3(0, 0, 0);
        settings.isSleepingEnabled = false;
        settings.defaultVelocitySolverNbIterations = 1;
        settings.defaultPositionSolverNbIterations = 1;
        m_world = m_common.createPhysicsWorld(settings);
        auto* anchor = m_world->createRigidBody(Transform::identity());
        anchor->setType(BodyType::STATIC);
        auto* jawShape = m_common.createBoxShape(Vector3(decimal(jawHalfX), decimal(jawHalfYZ), decimal(jawHalfYZ)));
        for (int i : {0, 1}) {
            m_jaws[i] = bodyWithShape(jawPosition(i), jawShape, jawDensity, mu[i] * mu[i]);
            SliderJointInfo guide(anchor, m_jaws[i], m_jaws[i]->getTransform().getPosition(), Vector3(1, 0, 0));
            guide.isCollisionEnabled = false;
            m_world->createJoint(guide);
        }
        m_sphere = bodyWithShape(0, m_common.createSphereShape(decimal(radius)), sphereDensity, 1);
    }
    ~Clamp() { m_common.destroyPhysicsWorld(m_world); }
    Clamp(const Clamp&) = delete;
    bool step() {
        m_jaws[0]->applyWorldForceAtCenterOfMass(Vector3(decimal(force), 0, 0));
        m_jaws[1]->applyWorldForceAtCenterOfMass(Vector3(decimal(-force), 0, 0));
        m_world->update(decimal(h));
        return true;
    }
    void launch(oblique::Pair u) {
        const auto motion = initialMotion(u);
        m_sphere->setLinearVelocity(Vector3(0, decimal(motion.centre.real()), decimal(motion.centre.imag())));
        m_sphere->setAngularVelocity(Vector3(0, decimal(motion.angular.real()), decimal(motion.angular.imag())));
    }
    oblique::Pair poleVelocities() const {
        const auto v = m_sphere->getLinearVelocity(), w = m_sphere->getAngularVelocity();
        return poleSpeeds({v.y, v.z}, {w.y, w.z});
    }
    oblique::Pair jawVelocities() const {
        oblique::Pair result;
        for (int i : {0, 1}) {
            auto pole = m_sphere->getTransform().getPosition();
            pole.x += decimal(i == 0 ? -radius : radius);
            const auto& jaw = *m_jaws[i]; // центры масс симметричных губок совпадают с началом тела
            const auto arm = pole - jaw.getTransform().getPosition();
            const auto v = jaw.getLinearVelocity() + jaw.getAngularVelocity().cross(arm);
            result[i] = {v.y, v.z};
        }
        return result;
    }
    std::array<double, 2> jawMomentaX() const {
        return {double(m_jaws[0]->getMass()) * m_jaws[0]->getLinearVelocity().x,
                double(m_jaws[1]->getMass()) * m_jaws[1]->getLinearVelocity().x};
    }
private:
    RigidBody* bodyWithShape(double x, CollisionShape* shape, double density, double friction) {
        auto* body = m_world->createRigidBody(Transform(Vector3(decimal(x), 0, 0), Quaternion::identity()));
        auto& surface = body->addCollider(shape, Transform::identity())->getMaterial();
        surface.setMassDensity(decimal(density));
        surface.setFrictionCoefficient(decimal(friction));
        surface.setBounciness(0);
        body->updateMassPropertiesFromColliders();
        return body;
    }
#ifdef _WIN32
    AlignedAllocator m_allocator;
    PhysicsCommon m_common{&m_allocator};
#else
    PhysicsCommon m_common;
#endif
    PhysicsWorld* m_world;
    RigidBody* m_sphere;
    std::array<RigidBody*, 2> m_jaws;
};
}

int main(int argc, char** argv) { return oblique::run<Clamp>(argc, argv); }
