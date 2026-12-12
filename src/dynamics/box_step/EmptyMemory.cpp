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

// Каждому участку принадлежит свой курсор. Поза пары тел может понадобиться
// разным участкам, поэтому во время поиска старая память только читается.
int BoxEmptyMemory::match(Cursor& cursor, const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) const {
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    const auto before=[](const Entry& entry,const Key& k) { return entry.key<k; };
    if (cursor.at==kNoPlace) seekEntry(old_,key,&cursor.at,before);
    else while (cursor.at<old_.size() && old_[cursor.at].key<key) ++cursor.at;
    const size_t at=cursor.at;
    if (at==old_.size() || old_[at].key!=key) return -1;
    ++cursor.at;
    if (cursor.sample!=old_[at].sample) {
        const int a = key[0], b = key[1];
        cursor.sample=old_[at].sample;
        cursor.valid=oldPoses_[cursor.sample].pose.fits(bodies[a],bodies[b],extents[a],extents[b],tolerance);
    }
    return cursor.valid ? cursor.sample : -1;
}

void BoxEmptyMemory::place(size_t count, int recovered) {
    current_.resize(count);
    poses_.resize(count);
    recovered_ = recovered;
}

void BoxEmptyMemory::put(size_t at, const Key& key, size_t first, int old, const Body& a, const Body& b) {
    if (first == at) poses_[at] = {old >= 0 ? oldPoses_[size_t(old)].pose : BoxRelativePose::of(a,b)};
    current_[at] = {key, int(first)};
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
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    while (cursor_ < old_.size() && old_[cursor_].key < key) ++cursor_;
    if (cursor_ == old_.size() || old_[cursor_].key != key) return false;
    Sample& sample = oldPoses_[old_[cursor_++].sample];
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
