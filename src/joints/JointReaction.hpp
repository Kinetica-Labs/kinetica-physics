#pragma once
// Реакция сочленения за шаг мира — то, что показал бы датчик силы в нём.

#include "joints/Bond.hpp"

#include <vector>

namespace kp {

class Joint;
struct Body;

// Что сочленение сделало с телом a за шаг мира длиной duration, оси мира: impulse, Н·с; angularImpulse,
// Н·м·с — вокруг центра масс тела a (point); freedomImpulse — по свободе шарнира или ползуна (привод,
// трение, пружина, предел) на тело b вдоль главной оси, Н·м·с или Н·с. Сила — impulse / duration.
// Импульс — импульс связей последнего подшага, умноженный на число подшагов: как
// b3Joint_GetConstraintForce у Box3D (inv_h · импульс), но с плечом точки сочленения. known = false —
// шаг реакцию не считает (точный шаг) или сочленение спит; нулём неизвестная реакция не выдаётся.
struct JointReaction {
    bool known = false;
    Vector3 impulse, angularImpulse, point;
    Real freedomImpulse = 0, duration = 0;
};

// По связям rows и их импульсам λ за подшаг: impulse = −n Σ λ_k linear_k, angularImpulse = −n Σ λ_k
// angularA_k, freedomImpulse = n Σ side_k λ_k по связям свободы. Связь вне полосы предела (idle) не действует.
JointReaction rowReaction(const std::vector<Bond>& rows, const std::vector<Real>& impulses, int substeps);
// Постоянный привод driveForce шарнира или ползуна за время dt (SingleFreedomJoint::applyDrive) — в реакцию.
void addDrive(const Joint& joint, const std::vector<Body>& bodies, Real dt, JointReaction& reaction);

} // namespace kp
