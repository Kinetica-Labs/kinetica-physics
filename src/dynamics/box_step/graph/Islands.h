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
    int of(int body) const { return number_[size_t(body)]; }
    size_t count() const { return count_; }

private:
    int root(int body);
    StepArray<size_t> contactsPerRoot(const StepArray<ContactEdge>& edges);
    StepArray<int> parent_, number_;
    size_t count_ = 0;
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
    int ofContact(int contact) const { return contactGroup_[size_t(contact)]; }
    size_t count() const { return count_; }

private:
    StepArray<ContactEdge> edges_;
    BodyIslands islands_;
    StepArray<int> group_;        // группа каждого острова
    StepArray<int> contactGroup_; // группа каждой площадки
    size_t count_ = 0;
};

// Устойчивая раскладка подсчётом: элементы корзины k лежат подряд, в исходном порядке; элементы с корзиной
// kShared отброшены.
class Buckets {
public:
    template<class Bin> Buckets(const std::vector<int>& items, size_t count, const Bin& bin) : ends_(count,0) {
        for (int x:items) if (bin(x)!=kShared) ++ends_[size_t(bin(x))];
        std::partial_sum(ends_.begin(),ends_.end(),ends_.begin());
        items_.resize(count ? ends_.back() : 0);
        StepArray<size_t> cursor(count,0);
        for (size_t k=1; k<count; ++k) cursor[k]=ends_[k-1];
        for (int x:items) if (bin(x)!=kShared) items_[cursor[size_t(bin(x))]++]=x;
    }
    const int* begin(size_t k) const { return items_.data()+(k ? ends_[k-1] : 0); }
    size_t size(size_t k) const { return ends_[k]-(k ? ends_[k-1] : 0); }
    size_t end(size_t k) const { return ends_[k]; }
    std::vector<int>&& release() { return std::move(items_); }

private:
    std::vector<int> items_;
    StepArray<size_t> ends_;
};

} // namespace kp::boxstep
