#include "ContactData.h"
#include "Parallel.h"
#include <numeric>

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
void packByColor(std::vector<Batch>& batches, const int* order, size_t count, const std::vector<BoxContactMemory>& cache) {
    for (size_t i=0; i<count;) {
        const int color=cache[size_t(order[i])].color;
        auto& batch=batches.emplace_back();
        batch.color=color;
        while (i<count && batch.count<8 && cache[size_t(order[i])].color==color) batch.contact[batch.count++]=order[i++];
    }
}

// Остров крупнее стольких площадок решается стадиями цветов всеми потоками: один поток на нём — простой
// остальных. Выбор от числа потоков не зависит, поэтому и ответ от него не зависит.
constexpr size_t kIslandContacts = 512;
// Задание — группа соседних по порядку островов не меньше стольких площадок и тел вместе: пачки режутся
// по цветам поперёк островов группы. В острове из 10 площадок на цвет приходится 2–3, и поштучное ядро
// вместо пачки стоило решётке из 1000 кубов +30 % кадра при одном потоке. Тела считаются тоже: иначе все
// летящие без площадок тела попадали в одну группу, и один поток сдвигал их все подшаги подряд.
constexpr size_t kGroupItems = 64;

// Группа каждого острова: острова по порядку, новая группа — когда в текущей набралось kGroupItems.
StepArray<int> groupIslands(const StepArray<size_t>& items) {
    StepArray<int> group(items.size());
    int current=0;
    size_t filled=0;
    for (size_t k=0; k<items.size(); ++k) {
        if (filled>=kGroupItems) ++current, filled=0;
        group[k]=current, filled+=items[k];
    }
    return group;
}

int rootOf(StepArray<int>& parent, int x) {
    while (parent[size_t(x)]!=x) x=parent[size_t(x)]=parent[size_t(parent[size_t(x)])];
    return x;
}

// Корень острова каждого тела или −1, если тело решают общие стадии. Острова связывает площадка, обе
// стороны которой получают импульс. Остров с ведомым телом (движется без массы) — общий: сдвиг ведомого
// тела идёт в общем подшаге, а площадки острова читают его в каждом подшаге.
StepArray<int> islandOf(const PairList& list, const StepArray<BodyData>& bodies) {
    StepArray<int> parent(bodies.size());
    std::iota(parent.begin(),parent.end(),0);
    const auto written=[&](int b) { return bodies[size_t(b)].invMass>0; };
    const auto driven=[&](int b) { return bodies[size_t(b)].moving && !written(b); };
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const auto& c=list.contacts[i];
        if (written(c.a) && written(c.b)) parent[size_t(rootOf(parent,c.a))]=rootOf(parent,c.b);
    }
    StepArray<size_t> load(bodies.size(),0);
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const auto& c=list.contacts[i];
        auto& n=load[size_t(rootOf(parent,written(c.a) ? c.a : c.b))];
        n=driven(c.a) || driven(c.b) ? kIslandContacts+1 : n+1;
    }
    StepArray<int> island(bodies.size(),-1);
    for (size_t i=0; i<bodies.size(); ++i) {
        const int root=rootOf(parent,int(i));
        if (bodies[i].moving && written(int(i)) && load[size_t(root)]<=kIslandContacts) island[i]=root;
    }
    return island;
}

// Устойчивая раскладка items по корзинам bin (−1 — мимо): out подряд по корзинам, ends[k] — конец корзины k.
template<class Bin> void distribute(const std::vector<int>& items, size_t bins, const Bin& bin, std::vector<int>& out, StepArray<size_t>& ends) {
    ends.assign(bins,0);
    for (int x:items) if (bin(x)>=0) ++ends[size_t(bin(x))];
    std::partial_sum(ends.begin(),ends.end(),ends.begin());
    out.resize(bins ? ends.back() : 0);
    StepArray<size_t> cursor(bins,0);
    for (size_t k=1; k<bins; ++k) cursor[k]=ends[k-1];
    for (int x:items) if (bin(x)>=0) out[cursor[size_t(bin(x))]++]=x;
}

// Пачки: сначала общие площадки по цветам, затем группы островов (острова — по порядку их меньшего тела),
// площадки группы в порядке цветов. Острова группы не делят тел, поэтому порядок обновлений каждого тела
// тот же, что у общих стадий.
void packIslands(ContactSchedule& graph, const PairList& list, const StepArray<BodyData>& bodies,
                 const std::vector<BoxContactMemory>& cache, bool islands) {
    graph.batches.clear(), graph.islands.clear(), graph.islandBodies.clear();
    const auto island=islands ? islandOf(list,bodies) : StepArray<int>(bodies.size(),-1);
    StepArray<int> index(bodies.size(),-1);
    size_t count=0;
    for (size_t i=0; i<bodies.size(); ++i) if (island[i]>=0 && index[size_t(island[i])]<0) index[size_t(island[i])]=int(count++);
    const auto ofIsland=[&](int b) { return island[size_t(b)]<0 ? -1 : index[size_t(island[size_t(b)])]; };
    const auto writtenSide=[&](int id) {
        const auto& c=list.contacts[size_t(id)];
        return bodies[size_t(c.a)].invMass>0 ? c.a : c.b;
    };
    StepArray<size_t> load(count,0);
    for (int id:graph.scalarOrder) if (ofIsland(writtenSide(id))>=0) ++load[size_t(ofIsland(writtenSide(id)))];
    for (size_t i=0; i<bodies.size(); ++i) if (ofIsland(int(i))>=0) ++load[size_t(ofIsland(int(i)))];
    const auto group=groupIslands(load);
    count=group.empty() ? 0 : size_t(group.back())+1;
    const auto ofBody=[&](int b) { return ofIsland(b)<0 ? -1 : group[size_t(ofIsland(b))]; };
    const auto ofContact=[&](int id) { return ofBody(writtenSide(id)); };
    std::vector<int> order, all(bodies.size());
    StepArray<size_t> ends;
    distribute(graph.scalarOrder,1,[&](int id) { return ofContact(id)<0 ? 0 : -1; },order,ends);
    packByColor(graph.batches,order.data(),order.size(),cache);
    graph.sharedBatches=graph.batches.size();
    distribute(graph.scalarOrder,count,ofContact,order,ends);
    std::iota(all.begin(),all.end(),0);
    StepArray<size_t> bodyEnds;
    distribute(all,count,ofBody,graph.islandBodies,bodyEnds);
    for (size_t k=0; k<count; ++k) {
        const size_t begin=k ? ends[k-1] : 0;
        packByColor(graph.batches,order.data()+begin,ends[k]-begin,cache);
        graph.islands.push_back({bodyEnds[k],graph.batches.size()});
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
                    std::vector<BoxContactMemory>& cache, bool islands) {
    graph.reused = graph.initialized && list.sameTopology && graph.islandMode==islands;
    if (graph.reused) return;
    color(list,bodies,cache);
    orderByColor(graph.scalarOrder,cache);
    packIslands(graph,list,bodies,cache,islands);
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
