// Запускать для каждого размера в новом процессе, до первого обращения к WorkerPool.
#include <math/WorkerPool.h>
#include <world/World.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <xmmintrin.h>

int main(int argc,char** argv) {
    using namespace kp;
    const int count=argc==2 ? std::atoi(argv[1]) : 0;
    if (count<1 || count>256) return 2;
    const unsigned mask=0x8040; // FTZ и DAZ
    _mm_setcsr(_mm_getcsr()&~mask);
    World world;
    world.realtime=world.box3d=true;
    world.addBody(Body::box({300,0.1,2},0,{0,-0.1,0}));
    for (int i=0;i<count;++i) world.addBody(Body::box({0.1,0.1,0.1},1000,{Real(i),0.1,0}));
    world.step(Real(1)/60);
    const auto& step=StepObserver::boxStep(world);
    const auto caller=std::this_thread::get_id();
    std::atomic<int> workers{0}, wrong{0};
    WorkerPool::shared().run(16384,[&](size_t) {
        thread_local bool checked=false;
        if (!checked && std::this_thread::get_id()!=caller) {
            if (_mm_getcsr()&mask) ++wrong;
            ++workers;
            checked=true;
        }
        std::this_thread::yield();
    });
    std::printf("contacts=%d wide=%d workers=%d wrong=%d\n",step.solvedContacts(),
                step.wideContacts(),workers.load(),wrong.load());
    return step.solvedContacts()!=count || workers==0 || wrong!=0 || (_mm_getcsr()&mask);
}
