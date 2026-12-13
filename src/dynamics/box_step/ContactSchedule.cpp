#include "ContactData.h"
#include "Parallel.h"
#include "Islands.h"
#include <algorithm>
#include <cstdint>

namespace kp::boxstep {
namespace {
// Обход по ключу пары идёт по кругу стенок составного тела, и проход с одной итерацией копит перекос: вложенное
// ведро проваливалось в 5 случаях из 20. Box3D обходит по номерам касаний, порядок вразброс; здесь вразброс — по ключу.
std::uint64_t scatter(const PairFinder::Key& key) {
    std::uint64_t h=0;
    for (int k : key) {
        h=(h^std::uint32_t(k))*0x9E3779B97F4A7C15ull;
        h^=h>>29;
    }
    return h;
}

template<class KeyOf> void byScatter(int* begin, int* end, KeyOf keyOf) {
    std::sort(begin,end,[&](int x, int y) {
        const std::uint64_t hx=scatter(keyOf(x)), hy=scatter(keyOf(y));
        return hx<hy || (hx==hy && x<y);
    });
}

// Старые цвета занимают места до новых пар, новые берут цвет в порядке вразброс. У статической опоры записи скорости нет.
void color(const PairList& list, const StepArray<BodyData>& bodies, std::vector<BoxContactMemory>& cache) {
    StepArray<unsigned> used(bodies.size(),0);
    StepArray<int> fresh;
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const auto& c=list.contacts[i];
        int& col=cache[size_t(c.cache)].color;
        const bool a=bodies[c.a].dynamic, b=bodies[c.b].dynamic;
        const unsigned taken=(a ? used[c.a] : 0u)|(b ? used[c.b] : 0u);
        if (col<23 && col>=0 && (taken & (1u<<col))) col=-1;
        if (col<0) { fresh.push_back(int(i)); continue; }
        if (a) used[c.a]|=1u<<col;
        if (b) used[c.b]|=1u<<col;
    }
    byScatter(fresh.data(),fresh.data()+fresh.size(),[&](int i) { return cache[size_t(list.contacts[size_t(i)].cache)].key; });
    for (int i : fresh) {
        const auto& c=list.contacts[size_t(i)];
        const bool a=bodies[c.a].dynamic, b=bodies[c.b].dynamic;
        const unsigned taken=(a ? used[c.a] : 0u)|(b ? used[c.b] : 0u);
        int& col=cache[size_t(c.cache)].color;
        col=23;
        if (a && b) { for (int j=0; j<20; ++j) if (!(taken&(1u<<j))) {col=j; break;} }
        else { for (int j=22; j>=1; --j) if (!(taken&(1u<<j))) {col=j; break;} }
        if (a) used[c.a]|=1u<<col;
        if (b) used[c.b]|=1u<<col;
    }
}

// В исходном решателе переполнение идёт до цветов 0–22; внутри цвета — по ключу пары, в переполнении — вразброс.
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
    byScatter(order.data(),order.data()+cursor[0],[&](int i) { return contacts[size_t(i)].key; });
}

// Пачки — восьмёрки подряд из списка цвета, как широкие ограничения b3PrepareContacts_Convex у Box3D
// (solver.c, be8c73189, MIT): у последней пачки цвета пустые полосы, пачка цвета не смешивает.
// Внутри цвета подвижные тела различны, поэтому пачки цвета решаются в любом порядке.
void packByColor(std::vector<Batch>& batches, const int* order, size_t count, const std::vector<BoxContactMemory>& cache) {
    for (size_t i=0; i<count;) {
        const int color=cache[size_t(order[i])].color;
        auto& batch=batches.emplace_back();
        batch.color=color;
        while (i<count && batch.count<8 && cache[size_t(order[i])].color==color) batch.contact[batch.count++]=order[i++];
    }
}

// Пачки расписания: сначала общие площадки по цветам — их решают стадии цветов всеми потоками; затем группы
// островов, у каждой свои пачки по цветам поперёк её островов и свои тела — их решает одно задание целиком.
void packSchedule(ContactSchedule& graph, const PairList& list, const StepArray<BodyData>& bodies,
                  const std::vector<BoxContactMemory>& cache, bool islands) {
    graph.batches.clear(), graph.islands.clear(), graph.islandBodies.clear();
    if (!islands) {
        packByColor(graph.batches,graph.scalarOrder.data(),graph.scalarOrder.size(),cache);
        graph.sharedBatches=graph.batches.size();
        return;
    }
    const IslandGroups groups(list,bodies);
    if (!groups.count()) {
        packByColor(graph.batches,graph.scalarOrder.data(),graph.scalarOrder.size(),cache);
        graph.sharedBatches=graph.batches.size();
        return;
    }
    // Одна раскладка: корзины групп и последняя — общие площадки.
    const size_t shared=groups.count();
    const Buckets contacts(graph.scalarOrder,shared+1,[&](int c) {
        const int g=groups.ofContact(c);
        return g==kShared ? int(shared) : g;
    });
    packByColor(graph.batches,contacts.begin(shared),contacts.size(shared),cache);
    graph.sharedBatches=graph.batches.size();
    std::vector<int> everyBody(bodies.size());
    std::iota(everyBody.begin(),everyBody.end(),0);
    Buckets members(everyBody,groups.count(),[&](int b) { return groups.ofBody(b); });
    for (size_t g=0; g<groups.count(); ++g) {
        packByColor(graph.batches,contacts.begin(g),contacts.size(g),cache);
        graph.islands.push_back({members.end(g),graph.batches.size()});
    }
    graph.islandBodies=members.release();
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
                    std::vector<BoxContactMemory>& cache, bool islands) {
    graph.reused = graph.initialized && list.sameTopology && graph.islandMode==islands;
    if (graph.reused) return;
    color(list,bodies,cache);
    orderByColor(graph.scalarOrder,cache);
    packSchedule(graph,list,bodies,cache,islands);
    graph.islandMode=islands;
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
    stages(graph.packetStages,graph.sharedBatches,kColorPackets,8,
           [&](size_t i) { return graph.batches[i].color; });
    graph.initialized = true;
}
} // namespace kp::boxstep
