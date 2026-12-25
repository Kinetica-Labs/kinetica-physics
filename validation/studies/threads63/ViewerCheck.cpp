// Только расчёт сцены с теми же Viewer::load и Viewer::step. Окно не создаётся.
#include <Viewer.h>
#include <math/WorkerPool.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// Таблица сцен хранит адреса этих функций. Отрисовка в проверку не входит.
void drawWaterSurface(const kp::World&) { std::abort(); }
void drawGearMarks(const kp::World&) { std::abort(); }

// Те же 13 компонент и FNV-1a, что у absorb из engines/common.h.
static void output(const Viewer& viewer) {
    std::uint64_t hash=14695981039346656037ull;
    for (const auto& body:viewer.world.bodies()) {
        const auto p=body.position, v=body.linearVelocity(), w=body.angularVelocity();
        const auto q=body.orientation;
        const double state[]={p.x,p.y,p.z,q.w,q.x,q.y,q.z,v.x,v.y,v.z,w.x,w.y,w.z};
        unsigned char bytes[sizeof(state)];
        std::memcpy(bytes,state,sizeof(state));
        for (unsigned char byte:bytes) hash=(hash^byte)*1099511628211ull;
    }
    std::printf("%d,%d,%016llx\n",viewer.frame,viewer.world.report().asleep,static_cast<unsigned long long>(hash));
}

int main(int argc,char** argv) {
    if (argc!=2) return 2;
    const auto scene=sceneIndex("rain1000");
    if (scene!=sceneIndex("44") || scene>=scenes().size() ||
        scenes()[scene].updatesPerFrame!=8 || !scenes()[scene].singleSubstep) return 3;
    auto& pool=kp::WorkerPool::shared();
    if (const char* n=std::getenv("KP_THREADS")) pool.resize(std::atoi(n));
    Viewer viewer;
    viewer.box3d=viewer.realtime=true;
    if (std::string(argv[1])=="verify") viewer.sleeping=false,viewer.damping=0;
    else if (std::string(argv[1])!="viewer") return 4;
    viewer.load(scene);
    std::fprintf(stderr,"scene=%zu N=%d bodies=%zu sleep=%d damping=%.9g\n",
                 scene+1,pool.threads(),viewer.world.bodies().size(),int(viewer.sleeping),double(viewer.damping));
    if (viewer.world.bodies().size()!=1001) return 5;
    output(viewer);
    while (viewer.frame<120) {
        viewer.step();
        if (viewer.world.report().stalled || viewer.world.report().unfinished!=0) return 6;
        output(viewer);
    }
}
