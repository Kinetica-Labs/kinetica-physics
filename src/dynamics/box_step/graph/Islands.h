#pragma once
// Острова быстрого шага M: какие тела один поток решает целиком, все подшаги подряд, без стадий цветов.
//
// Остров не делит подвижных тел ни с кем, поэтому порядок обновлений каждого тела тот же, что у общих
// стадий, и ответ бит в бит прежний при любом числе потоков. Синхронизация — одна на кадр вместо ~1200
// (13 цветов × 3 прохода × 32 подшага): решётка из 1000 кубов при 12 потоках вдвое быстрее Box3D.
#include "../solver/ContactConstraint.h"
#include <numeric>

namespace kp::boxstep {

constexpr int kShared = -1; // тело или площадка решаются общими стадиями цветов, а не островом

// Площадка как ребро графа тел. Записи площадок по 184 Б читаются один раз; острова дальше ходят по 12 Б.
struct ContactEdge {
    int written; // сторона, в которую пишет решатель: остров площадки — её остров
    int other;   // вторая сторона, если решатель пишет и в неё, иначе kShared
    bool driven; // одна из сторон — ведомое тело: остров становится общим
};
StepArray<ContactEdge> contactEdges(const PairList& list, const StepArray<BodySolverData>& bodies);

// Тела, связанные площадками, обе стороны которых получают импульс, — объединением множеств (Tarjan 1975).
// Общими остаются острова с ведомым телом (движется без массы: его сдвиг идёт в общем подшаге, а площадки
// острова читают его в каждом подшаге) и острова крупнее kMaxContacts: один поток на них — простой остальных.
class BodyIslands {
public:
    static constexpr size_t kMaxContacts = 512;
    BodyIslands(const StepArray<ContactEdge>& edges, const StepArray<BodySolverData>& bodies);
    // Номер острова — по порядку меньшего тела; у тела общих стадий — kShared.
    int of(int body) const { return m_number[size_t(body)]; }
    size_t count() const { return m_count; }

private:
    int root(int body);
    StepArray<size_t> contactsPerRoot(const StepArray<ContactEdge>& edges);
    StepArray<int> m_parent, m_number;
    size_t m_count = 0;
};

// Задания потоков: острова по порядку, сложенные в группы не меньше kMinItems площадок и тел. В группе
// пачки режутся по цветам поперёк её островов: в одном острове из 10 площадок на цвет приходится 2–3, и
// поштучное ядро вместо пачки стоило решётке +30 % кадра при одном потоке. Тела считаются тоже, иначе все
// летящие без площадок тела попадали в одну группу, и один поток сдвигал их все.
class IslandGroups {
public:
    static constexpr size_t kMinItems = 64;
    IslandGroups(const PairList& list, const StepArray<BodySolverData>& bodies);
    int ofBody(int body) const;
    int ofContact(int contact) const { return m_contactGroup[size_t(contact)]; }
    size_t count() const { return m_count; }

private:
    StepArray<ContactEdge> m_edges;
    BodyIslands m_islands;
    StepArray<int> m_group;        // группа каждого острова
    StepArray<int> m_contactGroup; // группа каждой площадки
    size_t m_count = 0;
};

// Устойчивая раскладка подсчётом: элементы корзины k лежат подряд, в исходном порядке; элементы с корзиной
// kShared отброшены.
class Buckets {
public:
    template<class Bin> Buckets(const std::vector<int>& items, size_t count, const Bin& bin) : m_ends(count,0) {
        for (int x:items) if (bin(x)!=kShared) ++m_ends[size_t(bin(x))];
        std::partial_sum(m_ends.begin(),m_ends.end(),m_ends.begin());
        m_items.resize(count ? m_ends.back() : 0);
        StepArray<size_t> cursor(count,0);
        for (size_t k=1; k<count; ++k) cursor[k]=m_ends[k-1];
        for (int x:items) if (bin(x)!=kShared) m_items[cursor[size_t(bin(x))]++]=x;
    }
    const int* begin(size_t k) const { return m_items.data()+(k ? m_ends[k-1] : 0); }
    size_t size(size_t k) const { return m_ends[k]-(k ? m_ends[k-1] : 0); }
    size_t end(size_t k) const { return m_ends[k]; }
    std::vector<int>&& release() { return std::move(m_items); }

private:
    std::vector<int> m_items;
    StepArray<size_t> m_ends;
};

} // namespace kp::boxstep
