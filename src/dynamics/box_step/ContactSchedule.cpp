#include "ContactData.h"
#include "PacketOrder.h"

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
} // namespace

void updateSchedule(ContactSchedule& graph, const PairList& list, const StepArray<BodyData>& bodies,
                    std::vector<BoxContactMemory>& cache) {
    graph.reused = graph.initialized && list.sameTopology;
    if (graph.reused) return;
    color(list,bodies,cache);
    orderByColor(graph.scalarOrder,cache);
    PacketOrder order(bodies.size(),graph.batches);
    for (int id : graph.scalarOrder) {
        const auto& c = list.contacts[id];
        order.insert(id, bodies[c.a].invMass > 0 ? c.a : -1, bodies[c.b].invMass > 0 ? c.b : -1);
    }
    graph.packets = 0;
    for (auto& batch : graph.batches) if (batch.count >= 4) batch.packet = int(graph.packets++);
    graph.initialized = true;
}
} // namespace kp::boxstep
