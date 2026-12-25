// Свежие площадки двух движков на одной записанной позе. Шаг динамики здесь не выполняется.
#include "ReferenceHulls.h"
#include "PoseContactWitness.h"
#include "bodies.h"
#include "dynamics/realtime/RealtimeStep.h"
#include <fstream>
#include <set>
#include <sstream>

namespace {
using posewitness::Contacts;
using posewitness::Key;

struct KineticaGeometry {
    std::vector<kp::Body> local, world;
    kp::ContactSearch search;
    std::vector<kp::ContactPair> pairs;
    posewitness::Candidates candidates;

    Contacts fresh(const std::vector<kp::Transform>& poses,bool observe) {
        const kp::StepMemory scratch;
        for (size_t i = 0; i < local.size(); ++i) {
            world[i].position = poses[i].point(local[i].position);
            world[i].orientation = poses[i].orientation * local[i].orientation;
        }
        search.collect(world, {}, {}, kp::StepSettings{}.edgeSlop, pairs);
        if (observe) candidates.update(world);
        Contacts contacts;
        for (const auto& p : pairs)
            if (p.manifold.count) contacts.insert({p.a,p.b,p.partA,p.partB});
        return contacts;
    }
    void witness(std::ostream& out,const Key& key) const {
        const auto order=[](const kp::ContactPair& p) { return Key{p.a,p.b,p.partA,p.partB}; };
        const auto found=std::lower_bound(pairs.begin(),pairs.end(),key,[&](const auto& p,const Key& k){ return order(p)<k; });
        const int collected=found!=pairs.end() && order(*found)==key ? found->manifold.count : -1;
        posewitness::kinetica(out,posewitness::proxy(world[key[0]],key[2]),posewitness::proxy(world[key[1]],key[3]),
                              candidates.contains(key),collected);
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

struct NativeContact {
    b3SATCache sat{};
    b3Vec3 normal{};
    std::vector<b3LocalManifoldPoint> points;
    bool swapped=false;
};

int referenceContact(const ReferenceShape& a,const ReferenceShape& b,const std::vector<b3WorldTransform>& poses,
                     NativeContact* capture=nullptr) {
    if (!a.hull && b.hull) {
        const int result=referenceContact(b,a,poses,capture);
        if (capture) capture->swapped=true;
        return result;
    }
    const b3Transform relative=b3InvMulWorldTransforms(poses[a.body],poses[b.body]);
    b3LocalManifoldPoint points[B3_MAX_MANIFOLD_POINTS]{};
    b3LocalManifold manifold{};
    manifold.points=points;
    b3SATCache sat{};
    if (a.hull && b.hull) {
        b3CollideHulls(&manifold,B3_MAX_MANIFOLD_POINTS,a.hull,b.hull,relative,&sat);
    } else if (a.hull) {
        b3SimplexCache simplex{};
        b3CollideHullAndSphere(&manifold,B3_MAX_MANIFOLD_POINTS,a.hull,&b.sphere,relative,&simplex);
    } else b3CollideSpheres(&manifold,B3_MAX_MANIFOLD_POINTS,&a.sphere,&b.sphere,relative);
    if (capture) {
        capture->sat=sat;
        capture->normal=manifold.normal;
        capture->points.assign(points,points+manifold.pointCount);
    }
    return manifold.pointCount;
}

int sphereHullFace(const ReferenceShape& hull,const ReferenceShape& sphere,b3Transform relative) {
    const auto centre=b3TransformPoint(relative,sphere.sphere.center);
    b3DistanceInput distance{};
    distance.proxyA={b3GetHullPoints(hull.hull),hull.hull->vertexCount,0};
    distance.proxyB={&centre,1,0};
    distance.transform=b3Transform_identity;
    b3SimplexCache simplex{};
    const auto gap=b3ShapeDistance(&distance,&simplex,nullptr,0);
    if (gap.distance>100*std::numeric_limits<float>::epsilon()) return -1;
    const auto* planes=b3GetHullPlanes(hull.hull);
    float largest=-std::numeric_limits<float>::max();
    int best=-1;
    for (int i=0; i<hull.hull->faceCount; ++i) {
        const float level=b3Dot(planes[i].normal,centre)-planes[i].offset;
        if (level>largest) largest=level,best=i;
    }
    return best;
}

// Независимый перебор только плоскостей: при пустом SAT-кэше даёт зазоры, но не объявляет ось ответом Box3D.
std::pair<int,float> nativeFaceGap(const b3HullData& owner,const b3HullData& other,b3Transform relative) {
    const auto* points=b3GetHullPoints(&other);
    const auto* faces=b3GetHullPlanes(&owner);
    std::vector<b3Vec3> vertices;
    vertices.reserve(size_t(other.vertexCount));
    for (int i=0;i<other.vertexCount;++i) vertices.push_back(b3TransformPoint(relative,points[i]));
    std::pair<int,float> best{-1,-std::numeric_limits<float>::max()};
    for (int f=0;f<owner.faceCount;++f) {
        float gap=std::numeric_limits<float>::max();
        for (auto p:vertices) gap=std::min(gap,b3Dot(faces[f].normal,p)-faces[f].offset);
        if (gap>best.second) best={f,gap};
    }
    return best;
}

void nativeAxes(std::ostream& out,const ReferenceShape& a,const ReferenceShape& b,b3Transform relative) {
    const auto fa=nativeFaceGap(*a.hull,*b.hull,relative);
    const auto fb=nativeFaceGap(*b.hull,*a.hull,b3InvertTransform(relative));
    out << "\"face_axes\":{\"face_a\":" << fa.first << ",\"gap_a_m\":" << fa.second
        << ",\"face_b\":" << fb.first << ",\"gap_b_m\":" << fb.second << "},";
}

void nativeFeature(std::ostream& out,const ReferenceShape& a,const ReferenceShape& b,b3Transform relative,const NativeContact& n) {
    if (a.hull && b.hull) {
        nativeAxes(out,a,b,relative);
        const auto& c=n.sat;
        out << "\"sat_raw\":{\"type\":" << int(c.type) << ",\"index_a\":" << int(c.indexA) << ",\"index_b\":" << int(c.indexB)
            << ",\"gap_m\":" << c.separation << ",\"hit\":" << int(c.hit) << '}';
        if (c.type==b3_faceAxisA) out << ",\"kind\":\"face\",\"owner\":\"A\",\"faces\":[" << int(c.indexA) << ']';
        else if (c.type==b3_faceAxisB) out << ",\"kind\":\"face\",\"owner\":\"B\",\"faces\":[" << int(c.indexB) << ']';
        else if (c.type==b3_edgePairAxis) out << ",\"kind\":\"edge_pair\",\"edge_a\":" << int(c.indexA) << ",\"edge_b\":" << int(c.indexB);
        else if (c.type==b3_closestPointsAxis) out << ",\"kind\":\"closest_points\"";
        else out << ",\"kind\":\"no_recorded_axis\"";
    } else if (a.hull && !n.points.empty()) {
        const int face=sphereHullFace(a,b,relative);
        if (face<0) out << "\"kind\":\"closest_points\"";
        else out << "\"kind\":\"face\",\"owner\":\"" << (n.swapped?'B':'A') << "\",\"faces\":[" << face << ']';
    } else out << "\"kind\":\"" << (n.points.empty()?"no_recorded_axis":"sphere_sphere") << '"';
}

void nativePoints(std::ostream& out,const NativeContact& n,const b3WorldTransform& queryPose) {
    const kp::Vector3 origin{queryPose.p.x,queryPose.p.y,queryPose.p.z};
    const auto worldDirection=[&](b3Vec3 v) {
        const auto p=b3RotateVector(queryPose.q,v);
        return kp::Vector3{p.x,p.y,p.z};
    };
    if (!n.points.empty()) {
        out << ",\"world_normal\":";
        posewitness::vector(out,(n.swapped?-1:1)*worldDirection(n.normal));
    }
    out << ",\"points\":[";
    const char* separator="";
    for (const auto& p:n.points) {
        out << separator << "{\"raw_feature\":[" << int(p.pair.owner1) << ',' << int(p.pair.index1) << ','
            << int(p.pair.owner2) << ',' << int(p.pair.index2) << "],\"gap_m\":" << p.separation << ",\"world_mid_m\":";
        posewitness::vector(out,origin+worldDirection(p.point));
        out << '}';
        separator=",";
    }
    out << "]}";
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
    std::vector<b3WorldTransform> transforms;

    const ReferenceShape& shape(int body,int part) const {
        const auto order=[](const auto& s){return std::make_pair(s.body,s.part);};
        const auto key=std::make_pair(body,part);
        const auto at=std::lower_bound(shapes.begin(),shapes.end(),key,[&](const auto& s,const auto& k){ return order(s)<k; });
        if (at==shapes.end() || order(*at)!=key) throw std::runtime_error("missing native shape");
        return *at;
    }
    void witness(std::ostream& out,const Key& key,bool collected) const {
        const auto& a=shape(key[0],key[2]); const auto& b=shape(key[1],key[3]);
        const bool candidate=kp::overlapping(searchBounds(a,transforms[a.body]),searchBounds(b,transforms[b.body]));
        NativeContact contact;
        referenceContact(a,b,transforms,&contact);
        const auto& first=contact.swapped?b:a; const auto& second=contact.swapped?a:b;
        out << "{\"candidate\":" << candidate << ",\"collected\":" << collected
            << ",\"fresh_points\":" << contact.points.size() << ",\"band_m\":" << float(posewitness::bandMetres)
            << ",\"margin_m\":" << float(posewitness::bandMetres) << ",\"shape_a\":\"" << (a.hull?"hull":"sphere")
            << "\",\"shape_b\":\"" << (b.hull?"hull":"sphere") << "\",\"query_a\":\"" << (contact.swapped?'B':'A') << "\",";
        nativeFeature(out,first,second,b3InvMulWorldTransforms(transforms[first.body],transforms[second.body]),contact);
        nativePoints(out,contact,transforms[first.body]);
    }
    Contacts fresh(const std::vector<kp::Transform>& poses,std::map<Key,int>* pointCounts=nullptr) {
        transforms.clear();
        for (const auto& p : poses) transforms.push_back(referencePose(p));
        kp::DynamicTree tree;
        tree.reserve(int(shapes.size()));
        for (size_t i = 0; i < shapes.size(); ++i)
            tree.insert(searchBounds(shapes[i],transforms[shapes[i].body]),int(i));
        Contacts contacts;
        tree.queryPairs([&](int i,int j) {
            const auto& a = shapes[std::min(i,j)];
            const auto& b = shapes[std::max(i,j)];
            if (a.body==b.body || (a.fixed && b.fixed)) return;
            const int count=referenceContact(a,b,transforms);
            if (count==0) return;
            const Key key{a.body,b.body,a.part,b.part};
            contacts.insert(key);
            if (pointCounts) pointCounts->emplace(key,count);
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
    std::array<bool,8> seen{};
    void witnesses(std::ostream& out,int frame,const Contacts& k,const Contacts& m,const Contacts& b) {
        const bool slice=frame==0 || frame==299 || frame==599;
        const posewitness::Masks masks(k,m,b);
        out << "{\"frame\":" << frame << ",\"mask_counts\":[0";
        for (int mask=1;mask<8;++mask) out << ',' << masks.count[mask];
        out << "],\"samples\":[";
        const char* separator="";
        for (int mask=1;mask<8;++mask) {
            if (!masks.count[mask] || (seen[mask] && !slice)) continue;
            const auto key=masks.first[mask];
            out << separator << "{\"mask\":" << mask << ",\"first_seen\":" << !seen[mask] << ",\"key\":["
                << key[0] << ',' << key[1] << ',' << key[2] << ',' << key[3] << "],\"original\":";
            original.witness(out,key);
            out << ",\"matched\":";
            matched.witness(out,key);
            out << ",\"native\":";
            reference.witness(out,key,mask&4);
            out << '}';
            seen[mask]=true;
            separator=",";
        }
        out << "]}\n";
    }
    void count(std::ostream& out,int frame,std::ostream* details) {
        const auto k=original.fresh(poses,details!=nullptr), m=matched.fresh(poses,details!=nullptr), b=reference.fresh(poses);
        size_t km = 0, mb = 0;
        for (const auto& key : m) km += k.count(key), mb += b.count(key);
        out << frame << ',' << k.size() << ',' << m.size() << ',' << b.size() << ',' << km << ',' << mb << '\n';
        if (details) witnesses(*details,frame,k,m,b);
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

#include "PoseContactAtoms.h"

int main(int argc,char** argv) {
    if (argc>1 && std::string(argv[1])=="--atoms") return poseatoms::run(argc,argv);
    if (argc!=5 && argc!=6) return 2;
    const auto scene=editorScene(argv[1]);
    std::ifstream input(argv[2]);
    std::ofstream output(argv[3]);
    if (!input || !output || scene.boxes.empty() || !scene.joints.empty()) return 2;
    std::ofstream details;
    if (argc==6) {
        details.open(argv[5]);
        if (!details) return 2;
        details << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10);
    }
    Replay replay(scene);
    const int frames=std::stoi(argv[4]);
    output << "frame,original,matched,reference,original_matched,matched_reference\n";
    for (int frame=0; frame<frames; ++frame) {
        replay.count(output,frame,argc==6 ? &details : nullptr);
        std::string next;
        if (!std::getline(input,next) || !replay.read(next)) return 3;
    }
    std::string extra;
    output.close();
    if (argc==6) { details.close(); if (!details) return 3; }
    return !output || std::getline(input,extra) ? 3 : 0;
}
