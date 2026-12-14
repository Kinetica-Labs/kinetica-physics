#pragma once
// Только однопоточный прибор. Время быстрых перемещений вложено в finalize.
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace detail {
using Clock=std::chrono::steady_clock;
enum Phase { world,pairs,collide,setup,prepare,velocities,warm,push,positions,relax,bounce,store,finalize,continuous,count };
struct Log {
    std::array<std::array<long long,count>,1200> rows{};
    size_t size=0;
    ~Log() {
        if (!size) return;
        auto* f=std::fopen(std::getenv("PHASES_OUT"),"w");
        if (!f) std::abort();
        std::fprintf(f,"step,world,pairs,collide,setup,prepare,velocities,warm,push,positions,relax,bounce,store,finalize,continuous\n");
        for (size_t i=0;i<size;++i) {
            std::fprintf(f,"%zu",i);
            for (auto v:rows[i]) std::fprintf(f,",%lld",v);
            std::fputc('\n',f);
        }
        std::fclose(f);
    }
};
inline Log log;
inline Clock::time_point last;
inline void mark(Phase p) {
    auto now=Clock::now();
    log.rows[log.size][p]+=std::chrono::duration_cast<std::chrono::nanoseconds>(now-last).count();
    last=now;
}
struct Step {
    Step() {
        if (log.size>=log.rows.size() || std::atoi(std::getenv("KP_THREADS"))!=1) std::abort();
        last=Clock::now();
    }
    ~Step() { mark(world); ++log.size; }
};
struct Continuous {
    Clock::time_point before=Clock::now();
    ~Continuous() {
        log.rows[log.size][continuous]+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-before).count();
    }
};
} // namespace detail
