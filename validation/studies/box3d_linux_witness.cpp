// Геометрия на одном KPSTATE1, включая кадр 0. Кэш контактов перед каждым кадром пуст.
#define main poseContactsFromPostStepText
#include "../engines/pose_contacts.cpp"
#undef main
#include "../engines/AtomStateStream.h"
#include "threads/FloatEnvironment.h"
#include "collision/ReducePatch.h"
#include "box3d_linux_witness_axes.h"
#include "box3d_linux_witness_certificate.h"
#include <iostream>

namespace {
void restore(atomstudy::Stream& input,Replay& replay,int frame) {
    input.next([](size_t){ return atomstudy::Wire{}; });
    for (size_t i=0;i<replay.poses.size();++i) {
        const auto body=atomstudy::unpack(input.rows()[i],std::uint32_t(frame),i);
        replay.poses[i]={{body.at.x,body.at.y,body.at.z},{body.turn.w,body.turn.x,body.turn.y,body.turn.z}};
    }
}

// Один запрос на ключ. Сырые точки K и строки после геометрического сокращения до четырёх различаются.
struct Multiplicity {
    int original=0,matched=0,native=0,originalRows=0,matchedRows=0;
};
using Table=std::map<Key,Multiplicity>;

// Холодный запрос разделяет отказ дерева, сертификат разделяющей оси и пустую конечную площадку.
// Пустой SAT-кэш не раскрывает, какая именно сторона клиппинга отрезала последнюю точку.
void refused(std::ostream& out,int frame,const Key& key,const ReferenceGeometry& geometry) {
    const auto& a=geometry.shape(key[0],key[2]); const auto& b=geometry.shape(key[1],key[3]);
    const auto& poses=geometry.transforms;
    const bool candidate=kp::overlapping(searchBounds(a,poses[a.body]),searchBounds(b,poses[b.body]));
    NativeContact n;
    const int direct=referenceContact(a,b,poses,&n);
    if (candidate && direct) throw std::logic_error("native collector omitted positive candidate");
    const char* why="round_empty";
    if (!candidate) why="aabb";
    else if (a.hull && b.hull) {
        const bool separated=n.sat.separation>B3_SPECULATIVE_DISTANCE;
        if (separated && (n.sat.type==b3_faceAxisA || n.sat.type==b3_faceAxisB)) why="face_gap";
        else if (separated && n.sat.type==b3_edgePairAxis) why="edge_gap";
        else why="empty_hull_manifold";
    }
    out<<frame;
    for (int id:key) out<<','<<id;
    out<<','<<why<<','<<direct<<','<<int(n.sat.type)<<','<<int(n.sat.indexA)<<','<<int(n.sat.indexB)<<',';
    if (n.sat.type!=b3_invalidAxis) out<<n.sat.separation;
    out<<'\n';
}

void freshK(KineticaGeometry& geometry,const std::vector<kp::Transform>& poses,bool matched,Table& table) {
    geometry.search={};
    geometry.candidates={};
    geometry.fresh(poses,true);
    const kp::StepMemory scratch;
    const kp::boxstep::ScopedFloatControl solverMode(kp::boxstep::FloatControl::read().flush());
    for (const auto& pair:geometry.pairs) {
        if (!pair.manifold.count) continue;
        const int rows=kp::boxstep::vertices(pair,geometry.world).count;
        auto& record=table[{pair.a,pair.b,pair.partA,pair.partB}];
        if (matched) { record.matched=pair.manifold.count; record.matchedRows=rows; }
        else { record.original=pair.manifold.count; record.originalRows=rows; }
    }
}

struct FrameFiles {
    std::ofstream frames,keys,details,missing;
    explicit FrameFiles(const std::string& stem):frames(stem+".csv"),keys(stem+"-keys.csv"),details(stem+".jsonl"),missing(stem+"-refused.csv") {
        frames.exceptions(std::ios::badbit|std::ios::failbit);
        keys.exceptions(std::ios::badbit|std::ios::failbit);
        details.exceptions(std::ios::badbit|std::ios::failbit);
        missing.exceptions(std::ios::badbit|std::ios::failbit);
        frames<<"frame,original,matched,reference,original_points,matched_points,native_points,original_rows,matched_rows\n";
        keys<<"frame,body_a,body_b,part_a,part_b,original_points,matched_points,native_points,original_rows,matched_rows\n";
        details<<std::boolalpha<<std::setprecision(17);
        missing<<std::setprecision(9)<<"frame,body_a,body_b,part_a,part_b,native_reason,direct_points,sat_type,sat_a,sat_b,sat_gap_m\n";
    }
    void write(int frame,Replay& replay) {
        Table table;
        freshK(replay.original,replay.poses,false,table);
        freshK(replay.matched,replay.poses,true,table);
        std::map<Key,int> points;
        const auto native=replay.reference.fresh(replay.poses,&points);
        for (const auto& [key,n]:points) table[key].native=n;
        Contacts original,matched;
        std::array<size_t,5> total{};
        for (const auto& [key,n]:table) {
            if (!n.native) refused(missing,frame,key,replay.reference);
            if (n.original) original.insert(key);
            if (n.matched) matched.insert(key);
            total[0]+=n.original; total[1]+=n.matched; total[2]+=n.native;
            total[3]+=n.originalRows; total[4]+=n.matchedRows;
            keys<<frame;
            for (int id:key) keys<<','<<id;
            keys<<','<<n.original<<','<<n.matched<<','<<n.native<<','<<n.originalRows<<','<<n.matchedRows<<'\n';
        }
        frames<<frame<<','<<original.size()<<','<<matched.size()<<','<<native.size();
        for (auto n:total) frames<<','<<n;
        frames<<'\n';
        replay.witnesses(details,frame,original,matched,native);
    }
    void finish() { frames.close(); keys.close(); details.close(); missing.close(); }
};

void geometry(const SceneSpec& scene,const char* path,const char* stem,int frames) {
    Replay replay(scene);
    atomstudy::Stream input(replay.poses.size(),frames,nullptr,path);
    FrameFiles results(stem);
    for (int frame=0;frame<frames;++frame) {
        restore(input,replay,frame);
        results.write(frame,replay);
    }
    input.finish();
    results.finish();
}

using KeyPlan=std::map<int,std::vector<Key>>;
KeyPlan readPlan(const char* path,int frames) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open key plan");
    KeyPlan selected;
    int frame;
    while (in>>frame) {
        Key k;
        if (!(in>>k[0]>>k[1]>>k[2]>>k[3]) || frame<0 || frame>=frames || k[0]<0 || k[1]<=k[0] || k[2]<0 || k[3]<0)
            throw std::runtime_error("invalid planned body/part key");
        selected[frame].push_back(k);
    }
    if (!in.eof()) throw std::runtime_error("bad key plan");
    return selected;
}

void selected(std::ostream& out,Replay& replay,int frame,const std::vector<Key>& keys) {
    replay.original.search={}; replay.matched.search={};
    replay.original.candidates={}; replay.matched.candidates={};
    const auto k=replay.original.fresh(replay.poses,true),m=replay.matched.fresh(replay.poses,true),b=replay.reference.fresh(replay.poses);
    for (const auto& key:keys) {
        replay.reference.shape(key[0],key[2]); replay.reference.shape(key[1],key[3]);
        const auto mask=k.count(key)+2*m.count(key)+4*b.count(key);
        out<<"{\"frame\":"<<frame<<",\"key\":["<<key[0]<<','<<key[1]<<','<<key[2]<<','<<key[3]<<"],\"mask\":"<<mask<<",\"original\":";
        replay.original.witness(out,key);
        out<<",\"matched\":";
        replay.matched.witness(out,key);
        out<<",\"native\":";
        replay.reference.witness(out,key,b.count(key)>0);
        projections::write(out,replay,key);
        out<<"}\n";
    }
}

void query(const SceneSpec& scene,const char* path,const char* output,int frames,const char* plan) {
    const auto keys=readPlan(plan,frames);
    Replay r(scene);
    atomstudy::Stream input(r.poses.size(),frames,nullptr,path);
    std::ofstream out(output);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out<<std::boolalpha<<std::setprecision(17);
    for (int frame=0;frame<frames;++frame) {
        restore(input,r,frame);
        const auto found=keys.find(frame);
        if (found!=keys.end()) selected(out,r,frame,found->second);
    }
    input.finish();
    out.close();
}

void certify(const SceneSpec& scene,const char* path,const char* output,int frames,const char* plan) {
    certificate::Request s;
    std::ifstream request(plan); std::string extra;
    if (!(request>>s.frame>>s.key[0]>>s.key[1]>>s.key[2]>>s.key[3]>>s.centre.x>>s.centre.y>>s.centre.z>>s.radius)
        || (request>>extra) || s.frame<0 || s.frame>=frames || s.key[0]<0 || s.key[1]<=s.key[0] || s.key[2]<0 || s.key[3]<0
        || !std::isfinite(s.centre.lengthSquare()) || !(s.radius>0) || !std::isfinite(s.radius)) throw std::runtime_error("invalid sphere query");
    Replay r(scene);
    atomstudy::Stream input(r.poses.size(),frames,nullptr,path);
    std::ofstream out(output); out.exceptions(std::ios::badbit|std::ios::failbit);
    out<<std::boolalpha<<std::setprecision(17);
    for (int frame=0;frame<frames;++frame) {
        restore(input,r,frame);
        if (frame!=s.frame) continue;
        r.original.fresh(r.poses,true); r.matched.fresh(r.poses,true); r.reference.fresh(r.poses);
        certificate::write(out,scene,r,s);
    }
    input.finish();
    out.close();
}

void atoms(const SceneSpec& scene,const char* path,const char* output,int frames) {
    poseatoms::Frame probe(scene);
    atomstudy::Stream input(probe.replay.poses.size(),frames,nullptr,path);
    std::ofstream out(output);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    const char* first=std::getenv("KP_ATOMS_FIRST");
    if (first && std::string(first)!="ours" && std::string(first)!="box") throw std::runtime_error("invalid KP_ATOMS_FIRST");
    const bool boxFirst=first && std::string(first)=="box";
    out<<std::setprecision(17)<<"frame,suite,engine,operation,calls,accepted,points_or_iterations,ns,check\n";
    for (int frame=0;frame<frames;++frame) {
        restore(input,probe.replay,frame);
        probe.measure(out,frame,boxFirst!=(frame%2!=0));
    }
    input.finish();
    out.close();
}
} // namespace

int main(int argc,char** argv) {
    if (argc!=6 && argc!=7) return 2;
    try {
        const auto scene=editorScene(argv[2]);
        const int frames=std::stoi(argv[5]);
        if (scene.boxes.empty() || !scene.joints.empty() || frames<=0) return 2;
        if (argc==6 && std::string(argv[1])=="witness") geometry(scene,argv[3],argv[4],frames);
        else if (argc==6 && std::string(argv[1])=="atoms") atoms(scene,argv[3],argv[4],frames);
        else if (argc==7 && std::string(argv[1])=="keys") query(scene,argv[3],argv[4],frames,argv[6]);
        else if (argc==7 && std::string(argv[1])=="certificate") certify(scene,argv[3],argv[4],frames,argv[6]);
        else return 2;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 3;
    }
    return 0;
}
