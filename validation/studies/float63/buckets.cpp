// След первых 240 шагов. Нулевой номер соответствует состоянию после первого шага.
#include <StandardScenes.h>
#include <math/WorkerPool.h>
#include <cstdio>
#include <cstring>

int main() {
    kp::WorkerPool::shared().resize(1);
    for (const auto& scene : standardScenes()) {
        if (std::strcmp(scene.key,"buckets") != 0) continue;
        auto world = scene.build();
        world.realtime = true;
        world.sleeping = false;
        for (int frame = 0; frame < 240; ++frame) {
            world.step(kp::Real(1)/60);
            for (size_t id = 1; id < world.bodies().size(); ++id) {
                const auto& b = world.bodies()[id];
                const auto x = b.position, p = b.linearMomentum, l = b.angularMomentum;
                const auto q = b.orientation;
                std::printf("%d %zu %.17g",frame,id,1000*kp::sqrt(x.x*x.x+x.z*x.z));
                for (auto n : {x.x,x.y,x.z,p.x,p.y,p.z,l.x,l.y,l.z,q.w,q.x,q.y,q.z}) std::printf(" %.17g",n);
                std::puts("");
            }
        }
        return 0;
    }
    return 1;
}
