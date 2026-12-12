#pragma once
#include <collision/narrowphase/HullClip.h>
#include <collision/narrowphase/Sat.h>
// Проверяется уже найденный центр шара. Поиск центра в вычисление расстояний до плоскостей не входит.
namespace certificate {
using kp::Vector3;
constexpr double margin=posewitness::bandMetres+kp::kContactDistance;
struct Request { int frame; Key key; Vector3 centre; double radius; };

struct Planes {
    double inside=std::numeric_limits<double>::infinity(),outside=-inside,own=-inside;
    size_t faces=0,vertices=0;
};

// q записан в binary32, его норма может немного отличаться от единицы. Нормаль плоскости переводится
// через обратную транспонированную матрицу того же отображения, которое фактически преобразует вершины.
Vector3 covector(const kp::Transform& t,Vector3 n) {
    const auto x=t.direction({1,0,0}),y=t.direction({0,1,0}),z=t.direction({0,0,1});
    return (1/x.dot(y.cross(z)))*(n.x*y.cross(z)+n.y*z.cross(x)+n.z*x.cross(y));
}

Planes measure(const kp::Body& part,Vector3 centre,const std::vector<V3>& authored,const kp::Transform& author) {
    const auto* hull=part.shape->hull();
    if (!hull || authored.empty()) throw std::runtime_error("certificate requires an explicit hull");
    const auto t=part.pose();
    Planes w; w.faces=hull->faces().size(); w.vertices=hull->vertices().size();
    for (const auto& f:hull->faces()) {
        const auto n=covector(t,f.normal);
        const auto length=n.length();
        w.inside=std::min(w.inside,(f.offset-n.dot(centre-t.position))/length);
        for (const auto v:authored) {
            const auto p=author.point({v.x,v.y,v.z});
            w.outside=std::max(w.outside,(n.dot(p-t.position)-f.offset)/length);
        }
        for (const auto v:hull->vertices()) w.own=std::max(w.own,(n.dot(t.point(v)-t.position)-f.offset)/length);
    }
    return w;
}

void planeResult(std::ostream& out,const Planes& p) {
    out<<"{\"planes\":"<<p.faces<<",\"vertices\":"<<p.vertices<<",\"clearance_m\":"<<p.inside
       <<",\"max_authored_vertex_outside_m\":"<<p.outside<<",\"max_own_vertex_outside_m\":"<<p.own<<'}';
}

struct ClipTrace { int incident=-1,points=0; std::vector<int> counts; double least=std::numeric_limits<double>::infinity(); };
ClipTrace clipping(const kp::TransformedView& ref,int f,const kp::TransformedView& inc) {
    ClipTrace t;
    const auto n=ref.normals[f];
    t.incident=kp::clip::incidentPolygon(inc.shape,inc.vertices,n,[&](int i){return inc.normals[i];});
    if (t.incident<0) return t;
    const int capacity=kp::clipCapacity(ref.shape,inc.shape);
    std::array<std::vector<kp::ContactCandidate>,2> p;
    std::array<std::vector<int>,2> ids;
    for (auto& v:p) v.resize(capacity);
    for (auto& v:ids) v.resize(capacity);
    int count=inc.shape.faces[t.incident].count,at=0;
    for (int i=0;i<count;++i) {
        const int v=kp::clip::corner(inc.shape,t.incident,i);
        p[0][i]={inc.vertices[v],0,kp::clip::vertexId(v)}; ids[0][i]=v;
    }
    t.counts.push_back(count);
    for (int i=0;i<ref.shape.faces[f].count && count;++i,at=1-at) {
        const auto tail=ref.vertices[kp::clip::corner(ref.shape,f,i)],head=ref.vertices[kp::clip::corner(ref.shape,f,i+1)];
        count=kp::clip::halfPlane(p[at].data(),ids[at].data(),count,(head-tail).cross(n),tail,0,i,
                                  p[1-at].data(),ids[1-at].data(),capacity);
        t.counts.push_back(count);
    }
    const auto facePoint=ref.pointOnFace(f);
    for (int i=0;i<count;++i) t.least=std::min(t.least,n.dot(p[at][i].point-facePoint));
    t.points=kp::clip::wholePolygon(p[at].data(),count,n,facePoint,margin).count;
    return t;
}

void trace(std::ostream& out,const kp::Body& a,const kp::Body& b) {
    const kp::StepMemory scratch;
    const auto gjk=kp::closestPoints(*a.shape,a.pose(),*b.shape,b.pose(),margin);
    const kp::TransformedHull A(*a.shape->hull()),B(*b.shape->hull(),a.pose().relative(b.pose()));
    const double tie=kp::sat::axisRoundoff(A.view,B.view);
    const auto fa=kp::sat::faceAxis(A.view,B.view,tie),fb=kp::sat::faceAxis(B.view,A.view,tie);
    using Axis=kp::SeparatingAxis;
    const bool onB=fa.gap<=fb.gap;
    const Axis face=onB ? Axis{Axis::Kind::FaceB,fb.gap,-B.view.normals[fb.face],0,fb.face} :
                          Axis{Axis::Kind::FaceA,fa.gap,A.view.normals[fa.face],fa.face,0};
    const auto clip=onB ? clipping(B.view,fb.face,A.view) : clipping(A.view,fa.face,B.view);
    const double floor=clip.points ? clip.least+0.005 : std::min(face.separation,0.005);
    const bool scan=(gjk.coresOverlap ? 0. : gjk.distance)+tie>floor;
    const auto edge=scan ? kp::findEdgeAbove(A,B,face,floor,margin) : face;
    const bool valid=edge.kind==Axis::Kind::EdgePair;
    bool within=false;
    if (valid) {
        const auto e=A.view.shape.edges[edge.featureA],v=B.view.shape.edges[edge.featureB];
        const auto t=A.view.vertices[e.tail],u=B.view.vertices[v.tail];
        Vector3 ca,cb;
        within=kp::clip::closestWithinEdges(t,A.view.vertices[e.head]-t,u,B.view.vertices[v.head]-u,ca,cb);
    }
    const auto exact=kp::findSeparatingAxis(*a.shape->hull(),a.pose(),*b.shape->hull(),b.pose());
    const auto answer=kp::examineIncidentPair(a,b,posewitness::bandMetres,kp::SoftStep{}.edgeSlop,nullptr,posewitness::bandMetres);
    out<<"{\"gjk_cores_overlap\":"<<gjk.coresOverlap<<",\"gjk_iterations\":"<<gjk.iterations<<",\"gjk_distance_m\":"<<gjk.distance
       <<",\"sat_gap_m\":"<<exact.separation<<",\"face_a\":"<<fa.face<<",\"gap_a_m\":"<<fa.gap<<",\"face_b\":"<<fb.face<<",\"gap_b_m\":"<<fb.gap
       <<",\"on_b\":"<<onB<<",\"incident\":"<<clip.incident<<",\"side_counts\":[";
    for (size_t i=0;i<clip.counts.size();++i) out<<(i?",":"")<<clip.counts[i];
    out<<"],\"clip_points\":"<<clip.points<<",\"clip_min_m\":";
    if (std::isfinite(clip.least)) out<<clip.least; else out<<"null";
    out<<",\"edge_floor_m\":"<<floor<<",\"edge_scanned\":"<<scan<<",\"edge_selected\":"<<valid<<",\"edge_a\":"<<edge.featureA
       <<",\"edge_b\":"<<edge.featureB<<",\"last_axis_gap_m\":"<<edge.separation<<",\"finite_edges_meet\":"<<within
       <<",\"direct_points\":"<<(answer?answer->manifold.count:0)<<'}';
}

void write(std::ostream& out,const SceneSpec& scene,const Replay& r,const Request& s) {
    projections::Pair pair(r,s.key);
    const int a=s.key[0],b=s.key[1];
    const auto& va=scene.boxes.at(a).hulls.at(s.key[2]); const auto& vb=scene.boxes.at(b).hulls.at(s.key[3]);
    const auto ha=measure(pair.originalA,s.centre,va,r.poses[a]),hb=measure(pair.originalB,s.centre,vb,r.poses[b]);
    out<<"{\"frame\":"<<s.frame<<",\"key\":["<<a<<','<<b<<','<<s.key[2]<<','<<s.key[3]<<"],\"centre_m\":";
    posewitness::vector(out,s.centre);
    out<<",\"radius_m\":"<<s.radius<<",\"contains_ball\":"<<(std::min(ha.inside,hb.inside)>=s.radius)<<",\"original_a\":";
    planeResult(out,ha);out<<",\"original_b\":";planeResult(out,hb);
    out<<",\"matched_a\":";planeResult(out,measure(pair.matchedA,s.centre,va,r.poses[a]));
    out<<",\"matched_b\":";planeResult(out,measure(pair.matchedB,s.centre,vb,r.poses[b]));
    out<<",\"original_trace\":";trace(out,pair.originalA,pair.originalB);
    out<<",\"matched_trace\":";trace(out,pair.matchedA,pair.matchedB);
    out<<",\"original_collector_candidate\":"<<r.original.candidates.contains(s.key)<<",\"original_collector\":";
    r.original.witness(out,s.key);
    out<<",\"native\":"; NativeContact native;
    const bool positive=referenceContact(pair.a,pair.b,r.reference.transforms,&native)>0;
    r.reference.witness(out,s.key,positive);
    projections::write(out,r,s.key); out<<"}\n";
}
} // namespace certificate
