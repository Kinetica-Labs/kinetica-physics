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
    cursor_ = {};
    recovered_ = 0;
}

int BoxEmptyMemory::add(const BoxRelativePose& pose) {
    const int id = int(poses_.size());
    poses_.push_back({pose});
    return id;
}

// Каждому участку принадлежит свой курсор. Поза пары тел может понадобиться
// разным участкам, поэтому во время поиска старая память только читается.
int BoxEmptyMemory::match(Cursor& cursor, const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) const {
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    const auto before=[](const Entry& entry,const Key& k) { return entry.key<k; };
    const size_t at=seekEntry(old_,key,&cursor.at,before);
    if (at==old_.size() || old_[at].key!=key) return -1;
    if (cursor.sample!=old_[at].sample) {
        const int a = key[0], b = key[1];
        cursor.sample=old_[at].sample;
        cursor.valid=oldPoses_[cursor.sample].pose.fits(bodies[a],bodies[b],extents[a],extents[b],tolerance);
    }
    return cursor.valid ? cursor.sample : -1;
}

void BoxEmptyMemory::keep(const Key& key, int id) {
    Sample& sample=oldPoses_[id];
    if (sample.next<0) sample.next=add(sample.pose);
    current_.push_back({key,sample.next});
    ++recovered_;
}

// Все найденные ключи различны и упорядочены. Если они целиком из старого
// списка той же длины, нумерация поз уже готова и копировать её не нужно.
bool BoxEmptyMemory::retainAll(size_t matches) {
    if (matches!=old_.size()) return false;
    current_.swap(old_);
    poses_.swap(oldPoses_);
    recovered_=int(matches);
    return true;
}

bool BoxEmptyMemory::recover(const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) {
    const int id=match(cursor_,key,bodies,extents);
    if (id<0) return false;
    keep(key,id);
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
