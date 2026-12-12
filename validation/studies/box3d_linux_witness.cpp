// Геометрия на одном KPSTATE1, включая кадр 0. Кэш контактов перед каждым кадром пуст.
#define main poseContactsFromPostStepText
#include "../engines/pose_contacts.cpp"
#undef main
#include "../engines/AtomStateStream.h"
#include "ReducePatch.h"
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

void freshK(KineticaGeometry& geometry,const std::vector<kp::Transform>& poses,bool matched,Table& table) {
    geometry.search={};
    geometry.candidates={};
    geometry.fresh(poses,true);
    const kp::StepMemory scratch;
    for (const auto& pair:geometry.pairs) {
        if (!pair.manifold.count) continue;
        const int rows=kp::boxstep::vertices(pair,geometry.world).count;
        auto& record=table[{pair.a,pair.b,pair.partA,pair.partB}];
        if (matched) { record.matched=pair.manifold.count; record.matchedRows=rows; }
        else { record.original=pair.manifold.count; record.originalRows=rows; }
    }
}

struct FrameFiles {
    std::ofstream frames,keys,details;
    explicit FrameFiles(const std::string& stem):frames(stem+".csv"),keys(stem+"-keys.csv"),details(stem+".jsonl") {
        frames.exceptions(std::ios::badbit|std::ios::failbit);
        keys.exceptions(std::ios::badbit|std::ios::failbit);
        details.exceptions(std::ios::badbit|std::ios::failbit);
        frames<<"frame,original,matched,reference,original_points,matched_points,native_points,original_rows,matched_rows\n";
        keys<<"frame,body_a,body_b,part_a,part_b,original_points,matched_points,native_points,original_rows,matched_rows\n";
        details<<std::boolalpha<<std::setprecision(17);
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
    void finish() { frames.close(); keys.close(); details.close(); }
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
    if (argc!=6) return 2;
    try {
        const auto scene=editorScene(argv[2]);
        const int frames=std::stoi(argv[5]);
        if (scene.boxes.empty() || !scene.joints.empty() || frames<=0) return 2;
        if (std::string(argv[1])=="witness") geometry(scene,argv[3],argv[4],frames);
        else if (std::string(argv[1])=="atoms") atoms(scene,argv[3],argv[4],frames);
        else return 2;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 3;
    }
    return 0;
}
