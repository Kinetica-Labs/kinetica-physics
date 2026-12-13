#include <dynamics/box_step/EmptyMemory.h>
#include <algorithm>

namespace kp {
namespace {
Real dot(Quaternion a, Quaternion b) { return a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z; }
}

RelativePose RelativePose::of(const Body& a, const Body& b) {
    return {a.orientation.rotateInverse(b.position-a.position),a.orientation,b.orientation};
}

bool RelativePose::fits(const Body& a, const Body& b, Vector3 extentA, Vector3 extentB, Real tolerance) const {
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

void EmptyPairMemory::begin() {
    m_old.swap(m_current);
    m_oldPoses.swap(m_poses);
    m_current.clear();
    m_poses.clear();
    m_bodyA = m_bodyB = m_freshPose = -1;
    m_cursor = 0;
    m_recovered = 0;
}

int EmptyPairMemory::add(const RelativePose& pose) {
    const int id = int(m_poses.size());
    m_poses.push_back({pose});
    return id;
}

// Каждому участку принадлежит свой курсор. Поза пары тел может понадобиться
// разным участкам, поэтому во время поиска старая память только читается.
int EmptyPairMemory::match(Cursor& cursor, const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) const {
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    const auto before=[](const Entry& entry,const Key& k) { return entry.key<k; };
    if (cursor.at==kNoPlace) seekEntry(m_old,key,&cursor.at,before);
    else while (cursor.at<m_old.size() && m_old[cursor.at].key<key) ++cursor.at;
    const size_t at=cursor.at;
    if (at==m_old.size() || m_old[at].key!=key) return -1;
    ++cursor.at;
    if (cursor.sample!=m_old[at].sample) {
        const int a = key[0], b = key[1];
        cursor.sample=m_old[at].sample;
        cursor.valid=m_oldPoses[cursor.sample].pose.fits(bodies[a],bodies[b],extents[a],extents[b],tolerance);
    }
    return cursor.valid ? cursor.sample : -1;
}

void EmptyPairMemory::place(size_t count, int recovered) {
    m_current.resize(count);
    m_poses.resize(count);
    m_recovered = recovered;
}

void EmptyPairMemory::put(size_t at, const Key& key, size_t first, int old, const Body& a, const Body& b) {
    if (first == at) m_poses[at] = {old >= 0 ? m_oldPoses[size_t(old)].pose : RelativePose::of(a,b)};
    m_current[at] = {key, int(first)};
}

// Все найденные ключи различны и упорядочены. Если они целиком из старого
// списка той же длины, нумерация поз уже готова и копировать её не нужно.
bool EmptyPairMemory::retainAll(size_t matches) {
    if (matches!=m_old.size()) return false;
    m_current.swap(m_old);
    m_poses.swap(m_oldPoses);
    m_recovered=int(matches);
    return true;
}

bool EmptyPairMemory::recover(const Key& key, const std::vector<Body>& bodies, const std::vector<Vector3>& extents) {
    constexpr Real tolerance = 0.02; // м, min(дистанция переноса, ширина полосы Box3D)
    while (m_cursor < m_old.size() && m_old[m_cursor].key < key) ++m_cursor;
    if (m_cursor == m_old.size() || m_old[m_cursor].key != key) return false;
    Sample& sample = m_oldPoses[m_old[m_cursor++].sample];
    if (sample.next == -2) {
        const int a = key[0], b = key[1];
        sample.next = sample.pose.fits(bodies[a],bodies[b],extents[a],extents[b],tolerance) ? add(sample.pose) : -1;
    }
    if (sample.next < 0) return false;
    m_current.push_back({key,sample.next});
    ++m_recovered;
    return true;
}

void EmptyPairMemory::remember(const Key& key, const Body& a, const Body& b) {
    if (m_bodyA != key[0] || m_bodyB != key[1]) {
        m_bodyA = key[0];
        m_bodyB = key[1];
        m_freshPose = add(RelativePose::of(a,b));
    }
    m_current.push_back({key,m_freshPose});
}
} // namespace kp
