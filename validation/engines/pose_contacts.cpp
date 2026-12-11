// Свежие площадки двух движков на одной записанной позе. Шаг динамики здесь не выполняется.
#include "ReferenceHulls.h"
#include "bodies.h"
#include <dynamics/box_step/BoxStep.h>
#include <fstream>
#include <set>
#include <sstream>

namespace {
using Contacts = std::set<kp::PairFinder::Key>;

struct KineticaGeometry {
    std::vector<kp::Body> local, world;
    kp::BoxShapePairs search;
    std::vector<kp::ContactPair> pairs;

    Contacts fresh(const std::vector<kp::Transform>& poses) {
        const kp::StepMemory scratch;
        for (size_t i = 0; i < local.size(); ++i) {
            world[i].position = poses[i].point(local[i].position);
            world[i].orientation = poses[i].orientation * local[i].orientation;
        }
        search.collect(world, {}, {}, kp::SoftStep{}.edgeSlop, pairs);
        Contacts contacts;
        for (const auto& p : pairs)
            if (p.manifold.count) contacts.insert({p.a,p.b,p.partA,p.partB});
        return contacts;
    }
};

struct ReferenceShape {
    int body, part;
    bool fixed;
    const b3HullData* hull;
    b3Sphere sphere;
};

b3WorldTransform referencePose(const kp::Transform& pose) {
    const auto& p = pose.position;
    const auto& q = pose.orientation;
    b3WorldTransform result{};
    result.p.x = p.x, result.p.y = p.y, result.p.z = p.z;
    result.q = {{float(q.x),float(q.y),float(q.z)},float(q.w)};
    return result;
}

kp::Bounds searchBounds(const ReferenceShape& s, b3WorldTransform pose) {
    const b3Transform turn = {{0,0,0},pose.q};
    const b3AABB local = s.hull ? b3ComputeHullAABB(s.hull,turn) : b3ComputeSphereAABB(&s.sphere,turn);
    const b3AABB world = b3OffsetAABB(local,pose.p);
    constexpr double band = 0.02; // м, полоса спекулятивного контакта Box3D.
    const auto a = world.lowerBound, b = world.upperBound;
    return {{a.x-band,a.y-band,a.z-band},{b.x+band,b.y+band,b.z+band}};
}

bool referenceContact(const ReferenceShape& a, const ReferenceShape& b, const std::vector<b3WorldTransform>& poses) {
    if (!a.hull && b.hull) return referenceContact(b,a,poses);
    const b3Transform relative = b3InvMulWorldTransforms(poses[a.body],poses[b.body]);
    b3LocalManifoldPoint points[B3_MAX_MANIFOLD_POINTS]{};
    b3LocalManifold manifold{};
    manifold.points = points;
    if (a.hull && b.hull) {
        b3SATCache cache{};
        b3CollideHulls(&manifold,B3_MAX_MANIFOLD_POINTS,a.hull,b.hull,relative,&cache);
    } else if (a.hull) {
        b3SimplexCache cache{};
        b3CollideHullAndSphere(&manifold,B3_MAX_MANIFOLD_POINTS,a.hull,&b.sphere,relative,&cache);
    } else b3CollideSpheres(&manifold,B3_MAX_MANIFOLD_POINTS,&a.sphere,&b.sphere,relative);
    return manifold.pointCount > 0;
}

struct ReferenceGeometry {
    ReferenceHulls hulls;
    std::vector<b3BoxHull> boxes;
    std::vector<ReferenceShape> shapes;

    void add(const BoxSpec& spec, int body) {
        int part = 0;
        const bool fixed = spec.density == 0;
        if (!compound(spec)) {
            boxes.push_back(b3MakeBoxHull(float(spec.half.x),float(spec.half.y),float(spec.half.z)));
            shapes.push_back({body,part,fixed,&boxes.back().base,{}});
        }
        for (const auto& h : spec.hulls) shapes.push_back({body,part++,fixed,hulls.get(h),{}});
        for (const auto& [p,r] : spec.balls)
            shapes.push_back({body,part++,fixed,nullptr,{{float(p.x),float(p.y),float(p.z)},float(r)}});
    }
    Contacts fresh(const std::vector<kp::Transform>& poses) const {
        std::vector<b3WorldTransform> transforms;
        for (const auto& p : poses) transforms.push_back(referencePose(p));
        kp::DynamicTree tree;
        tree.reserve(int(shapes.size()));
        for (size_t i = 0; i < shapes.size(); ++i)
            tree.insert(searchBounds(shapes[i],transforms[shapes[i].body]),int(i));
        Contacts contacts;
        tree.queryPairs([&](int i,int j) {
            const auto& a = shapes[std::min(i,j)];
            const auto& b = shapes[std::max(i,j)];
            if (a.body != b.body && !(a.fixed && b.fixed) && referenceContact(a,b,transforms))
                contacts.insert({a.body,b.body,a.part,b.part});
        });
        return contacts;
    }
};

struct Replay {
    KineticaGeometry original, matched;
    ReferenceGeometry reference;
    std::vector<kp::Transform> poses;

    explicit Replay(const SceneSpec& scene) {
        BodyMaker make;
        reference.boxes.reserve(scene.boxes.size());
        for (BoxSpec b : scene.boxes) {
            poses.push_back({{b.at.x,b.at.y,b.at.z},{b.turn.w,b.turn.x,b.turn.y,b.turn.z}});
            b.at={}, b.turn={1,0,0,0};
            reference.add(b,int(original.local.size()));
            original.local.push_back(make(b));
            matched.local.push_back(make(reference.hulls.realized(b)));
        }
        original.world=original.local;
        matched.world=matched.local;
    }
    void count(std::ostream& out,int frame) {
        const auto k = original.fresh(poses), m = matched.fresh(poses), b = reference.fresh(poses);
        size_t km = 0, mb = 0;
        for (const auto& key : m) km += k.count(key), mb += b.count(key);
        out << frame << ',' << k.size() << ',' << m.size() << ',' << b.size() << ',' << km << ',' << mb << '\n';
    }
    bool read(const std::string& line) {
        std::istringstream r(line);
        for (auto& pose : poses) {
            auto& p=pose.position; auto& q=pose.orientation;
            if (!(r >> p.x >> p.y >> p.z >> q.w >> q.x >> q.y >> q.z)) return false;
            const double norm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
            if (!std::isfinite(p.lengthSquare()) || !std::isfinite(norm) || std::abs(norm-1)>1e-4) return false;
        }
        std::string extra;
        return !(r>>extra);
    }
};
} // namespace

int main(int argc,char** argv) {
    if (argc!=5) return 2;
    const auto scene=editorScene(argv[1]);
    std::ifstream input(argv[2]);
    std::ofstream output(argv[3]);
    if (!input || !output || scene.boxes.empty() || !scene.joints.empty()) return 2;
    Replay replay(scene);
    const int frames=std::stoi(argv[4]);
    output << "frame,original,matched,reference,original_matched,matched_reference\n";
    for (int frame=0; frame<frames; ++frame) {
        replay.count(output,frame);
        std::string next;
        if (!std::getline(input,next) || !replay.read(next)) return 3;
    }
    std::string extra;
    output.close();
    return !output || std::getline(input,extra) ? 3 : 0;
}
