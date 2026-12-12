#pragma once
// Только для отдельной сборки прибора. Один вызывающий поток, один мир.
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <algorithm>

namespace probe {
using Clock = std::chrono::steady_clock;
enum Phase {
    world, gaps, shapes, tree, leaves, queries, sort, candidates, blocks, narrow,
    publish, merge, properties, slots, prepare, compact, color, pack, solve, unpack, store, finish, count
};
using Row = std::array<long long,count>;
struct alignas(64) Delay { long long ns=0; };
inline std::array<Delay,256> delays;
inline std::atomic<int> threads{0};
inline thread_local int id=threads.fetch_add(1);
inline Clock::time_point last;
inline long long ns(Clock::duration t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t).count(); }

struct Book {
    std::array<Row,1200> times{};
    std::array<long long,1200> waits{};
    std::array<std::array<int,5>,1200> plans{};
    int steps=0;
    ~Book() {
        auto* f=std::fopen(std::getenv("PHASES_OUT"),"w");
        if (!f) std::abort();
        std::fprintf(f,"step,world,gaps,shapes,tree,leaves,queries,sort,candidates,blocks,narrow,publish,merge,"
                       "properties,slots,prepare,compact,color,pack,solve,unpack,store,finish,wait_sum,"
                       "batches,chain,longest,parallel,mixed\n");
        for (int i=0;i<steps;++i) {
            std::fprintf(f,"%d",i);
            for (long long value:times[i]) std::fprintf(f,",%lld",value);
            std::fprintf(f,",%lld",waits[i]);
            for (int v:plans[i]) std::fprintf(f,",%d",v);
            std::fputc('\n',f);
        }
        std::fclose(f);
    }
};
inline Book book;
// Рёбра зависимости — предыдущая запись каждой скорости. Единица веса —
// одна пачка независимо от числа точек. Это модель, не хронометраж.
template<class Schedule,class List,class Data>
void plan(const Schedule& graph,const List& list,const Data& data) {
    std::vector<int> depth(data.size());
    int previous=-1, run=0, longest=0, mixed=0, parallel=0, chain=0;
    for (const auto& batch:graph.batches) {
        const int tag=batch.color;
        run=tag<0 || tag==23 ? 0 : (tag==previous ? run+1 : 1);
        previous=tag;
        longest=std::max(longest,run);
        mixed+=tag<0;
        int level=1;
        for (int k=0;k<batch.count;++k) {
            const auto& c=list.contacts[batch.contact[k]];
            for (int i:{c.a,c.b}) if (data[i].invMass>0) level=std::max(level,1+depth[i]);
        }
        for (int k=0;k<batch.count;++k) {
            const auto& c=list.contacts[batch.contact[k]];
            for (int i:{c.a,c.b}) if (data[i].invMass>0) depth[i]=level;
        }
        chain=std::max(chain,level);
    }
    size_t begin=0;
    for (auto stage:graph.packetStages) {
        if (stage.grain) parallel+=int(stage.end-begin);
        begin=stage.end;
    }
    book.plans[book.steps]={int(graph.batches.size()),chain,longest,parallel,mixed};
    last=Clock::now();
}
inline void mark(Phase p) {
    const auto now=Clock::now();
    book.times[book.steps][p]+=ns(now-last);
    last=now;
}
struct Step {
    Step() {
        if (book.steps==int(book.times.size())) std::abort();
        last=Clock::now();
    }
    ~Step() {
        mark(world);
        for (int i=0;i<threads.load();++i) {
            book.waits[book.steps]+=delays[i].ns;
            delays[i].ns=0;
        }
        ++book.steps;
    }
};
inline void waited(Clock::time_point start) { delays.at(id).ns+=ns(Clock::now()-start); }
} // namespace probe
