#include <dynamics/box_step/EmptyMemory.h>
#include <algorithm>

namespace kp {
namespace {
Real dot(Quaternion a, Quaternion b) { return a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z; }
}

BoxRelativePose BoxRelativePose::of(const Body& a, const Body& b) {
    return {a.orientation.rotateInverse(b.position-a.position),a.orientation,b.orientation};
}

bool BoxRelativePose::fits(const Body& a, const Body& b, Vector3 extentA, Vector3 extentB, Real tolerance) const {
    constexpr Real cosHalfAngleSquared=Real(0.99240388);
    const Real ca=dot(a.orientation,turnA), cb=dot(b.orientation,turnB);
    if (std::min(ca*ca,cb*cb)<=cosHalfAngleSquared) return false;
    const Vector3 dc=b.position-a.position;
    const Real d2=(a.orientation.rotateInverse(dc)-position).lengthSquare();
    if (d2>=tolerance*tolerance) return false;
    const Quaternion ref=turnA.conjugate()*turnB, now=a.orientation.conjugate()*b.orientation;
    const Quaternion q=ref.conjugate()*now;
    const Vector3 u{abs(q.x),abs(q.y),abs(q.z)};
    const Vector3 radius{std::max(extentA.x,extentB.x),std::max(extentA.y,extentB.y),std::max(extentA.z,extentB.z)};
    const Vector3 arc{u.y*radius.z+u.z*radius.y,u.z*radius.x+u.x*radius.z,u.x*radius.y+u.y*radius.x};
    const Real slack=tolerance-sqrt(d2);
    return 4*arc.lengthSquare()<slack*slack;
}

void BoxEmptyMemory::begin() {
    old_.swap(current_);
    oldPoses_.swap(poses_);
    current_.clear();
    poses_.clear();
    bodyA_ = bodyB_ = freshPose_ = -1;
    cursor_ = 0;
    recovered_ = 0;
}

int BoxEmptyMemory::add(const BoxRelativePose& pose) {
    const int id = int(poses_.size());
    poses_.push_back({pose});
    return id;
}

bool BoxEmptyMemory::recover(const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) {
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    while (cursor_ < old_.size() && old_[cursor_].key < key) ++cursor_;
    if (cursor_ == old_.size() || old_[cursor_].key != key) return false;
    Sample& sample = oldPoses_[old_[cursor_].sample];
    if (sample.next == -2) {
        const int a = key[0], b = key[1];
        sample.next = sample.pose.fits(bodies[a],bodies[b],extents[a],extents[b],tolerance) ? add(sample.pose) : -1;
    }
    if (sample.next < 0) return false;
    current_.push_back({key,sample.next});
    ++recovered_;
    return true;
}

void BoxEmptyMemory::remember(const Key& key, const Body& a, const Body& b) {
    if (bodyA_ != key[0] || bodyB_ != key[1]) {
        bodyA_ = key[0];
        bodyB_ = key[1];
        freshPose_ = add(BoxRelativePose::of(a,b));
    }
    current_.push_back({key,freshPose_});
}
} // namespace kp
