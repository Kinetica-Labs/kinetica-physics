#include "ContactData.h"
#include "Parallel.h"

namespace kp::boxstep {
namespace {
// Старые цвета занимают места до добавления новых пар. У статической опоры запись скорости отсутствует.
void color(const PairList& list, const StepArray<BodyData>& bodies, std::vector<BoxContactMemory>& cache) {
    StepArray<unsigned> used(bodies.size(),0);
    for (int pass=0; pass<2; ++pass) {
        for (size_t i=0; i<list.contacts.size(); ++i) {
            const auto& c=list.contacts[i];
            int& col=cache[c.cache].color;
            if ((pass==0)!=(col>=0)) continue;
            const bool a=bodies[c.a].dynamic, b=bodies[c.b].dynamic;
            const unsigned taken=(a ? used[c.a] : 0u)|(b ? used[c.b] : 0u);
            if (pass==0 && col<23 && (taken & (1u<<col))) { col=-1; continue; }
            if (pass==1) {
                col=23;
                if (a && b) { for (int j=0; j<20; ++j) if (!(taken&(1u<<j))) {col=j; break;} }
                else { for (int j=22; j>=1; --j) if (!(taken&(1u<<j))) {col=j; break;} }
            }
            if (a) used[c.a]|=1u<<col;
            if (b) used[c.b]|=1u<<col;
        }
    }
}

// В исходном решателе переполнение идёт до цветов 0–22, внутри цвета — по ключу пары.
void orderByColor(std::vector<int>& order, const std::vector<BoxContactMemory>& contacts) {
    std::array<size_t,24> cursor{};
    const auto bucket = [](int color) { return color == 23 ? 0 : color+1; };
    for (const auto& c : contacts) ++cursor[bucket(c.color)];
    size_t offset = 0;
    for (auto& count : cursor) {
        const size_t end = offset + count;
        count = offset;
        offset = end;
    }
    order.resize(contacts.size());
    for (size_t i=0; i<contacts.size(); ++i) order[cursor[bucket(contacts[i].color)]++] = int(i);
}

// Пачки — восьмёрки подряд из списка цвета, как широкие ограничения b3PrepareContacts_Convex у Box3D
// (solver.c, be8c73189, MIT): у последней пачки цвета пустые полосы, пачка цвета не смешивает.
// Внутри цвета подвижные тела различны, поэтому пачки цвета решаются в любом порядке.
void packByColor(std::vector<Batch>& batches, const std::vector<int>& order, const std::vector<BoxContactMemory>& cache) {
    batches.clear();
    for (size_t i=0; i<order.size();) {
        const int color=cache[size_t(order[i])].color;
        auto& batch=batches.emplace_back();
        batch.color=color;
        while (i<order.size() && batch.count<8 && cache[size_t(order[i])].color==color) batch.contact[batch.count++]=order[i++];
    }
}

// Переполнение (23) и короткие серии идут в исходном порядке.
template<class Color> void stages(std::vector<ColorStage>& out, size_t count, size_t minimum, size_t grain, Color colorOf) {
    out.clear();
    if (count<minimum) return;
    for (size_t i=0; i<count;) {
        const int tag=colorOf(i);
        size_t end=i+1;
        while (end<count && colorOf(end)==tag) ++end;
        if (tag>=0 && tag<23 && end-i>=minimum) out.push_back({end,grain});
        else if (!out.empty() && !out.back().grain) out.back().end=end;
        else out.push_back({end,0});
        i=end;
    }
    if (out.size()==1 && !out.front().grain) out.clear();
}
} // namespace

void updateSchedule(ContactSchedule& graph, const PairList& list, const StepArray<BodyData>& bodies,
                    std::vector<BoxContactMemory>& cache) {
    graph.reused = graph.initialized && list.sameTopology;
    if (graph.reused) return;
    color(list,bodies,cache);
    orderByColor(graph.scalarOrder,cache);
    packByColor(graph.batches,graph.scalarOrder,cache);
    graph.packets=graph.scalars=0;
    for (auto& batch : graph.batches) {
        // Площадки переполнения могут делить тело: в пачку их не берём, как и Box3D.
        if (batch.count>=4 && batch.color!=23) batch.packet=int(graph.packets++);
        else {
            batch.scalar=int(graph.scalars);
            graph.scalars+=batch.count;
        }
    }
    stages(graph.scalarStages,graph.scalarOrder.size(),kParallelContacts,16,
           [&](size_t i) { return cache[graph.scalarOrder[i]].color; });
    stages(graph.packetStages,graph.batches.size(),kColorPackets,4,
           [&](size_t i) { return graph.batches[i].color; });
    graph.initialized = true;
}
} // namespace kp::boxstep
