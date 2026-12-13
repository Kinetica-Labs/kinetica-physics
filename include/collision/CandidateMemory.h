#pragma once
// Память кандидатов в пары — постоянное дерево брусков (b3BroadPhase в Box3D, «постепенный» SAP в Bullet 3):
// брусок тела в дереве шире нужного на свой запас, и пока тело из него не вышло, ни его лист, ни его пары не
// трогаются. Тело, вышедшее из бруска, вынимается из дерева и вставляется с новым бруском, а его пары ищутся
// заново запросом к дереву; пары остальных тел остаются прежними. Раньше выход одного тела перестраивал
// дерево и все пары целиком — на обрушении 1 000 кубов почти при каждом поиске (H119).
//
// Вышло ли тело: с постройки его бруска любая точка тела сместилась не больше чем на drift = |Δp| + 2 sin(θ/2) R
// (R — охватывающий радиус от центра масс), а путь досягаемости стал reach вместо reach₀. Пока
// drift + reach − reach₀ <= slack, нынешний брусок лежит внутри прежнего. Кандидаты — пары пересекшихся
// прежних брусков — поэтому содержат всех нынешних; лишнего кандидата отвергает проверка пары (examinePair),
// и список пар от этой памяти не зависит.
//
// Запас медленного тела — kSlack; быстрого — kGrowth путей досягаемости, чтобы брусок пережил несколько
// обновлений, а не одно. Брусок, запас которого больше kShrink нужных нынешней скорости, тоже строится заново:
// иначе тело, остановившееся в бруске после падения, навсегда держало бы лишних кандидатов (стопка из десяти
// кубов теряла тогдашний быстрый путь — перенос всех площадок разом — и стала на 31 % медленнее, H119).

#include <body/Body.h>
#include <collision/broadphase/DynamicTree.h>
#include <math/StepMemory.h>

#include <functional>
#include <utility>
#include <vector>

namespace kp {

class CandidateMemory {
public:
    static constexpr Real kSlack = Real(1e-3); // м: наименьший запас бруска
    static constexpr Real kGrowth = Real(2);   // запас быстрого тела в путях досягаемости
    static constexpr Real kShrink = Real(2);   // во сколько раз запас может быть больше нужного
    using Pair = std::pair<int, int>;
    // Брусок тела с номером body в нынешней позе, шире пути досягаемости на slack.
    using FatBounds = std::function<Bounds(int body, Real slack)>;
    // Синхронная выдача независимых запросов к готовому дереву, по одному разу на номер.
    using QueryJobs = void (*)(size_t count, const std::function<void(size_t)>& job);
    // Кандидаты, упорядоченные по номерам, для тел в нынешних позах с путями досягаемости reach.
    const std::vector<Pair>& update(const std::vector<Body>& bodies, const StepArray<Real>& reach,
                                    const FatBounds& fat, bool* changed = nullptr, QueryJobs jobs = nullptr);

    // Запрос по тем же брускам между обновлениями дерева, например для траектории за кадр.
    template<class Visit> void query(const Bounds& bounds, Visit&& visit) const { m_tree.query(bounds, visit); }

private:
    struct Origin {
        Vector3 position;
        Quaternion orientation;
        const ConvexShape* shape = nullptr; // у тела с другой формой брусок другой
        Real reach = 0, slack = 0;
        Bounds box;
        int leaf = -1;
    };
    static Real slackFor(Real reach) { return reach * kGrowth > kSlack ? reach * kGrowth : kSlack; }
    bool inside(const Body& body, const Origin& was, Real reach) const;
    void place(int body, const Body& state, Real reach, const FatBounds& fat);
    void rebuild(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat);
    void repair(const std::vector<Body>& bodies, const StepArray<Real>& reach, const FatBounds& fat,
                const StepArray<int>& moved, QueryJobs jobs);
    void queryMoved(const StepArray<int>& moved, QueryJobs jobs, StepArray<Pair>& fresh) const;

    DynamicTree m_tree;
    std::vector<Origin> m_origin; // всё ниже живёт между шагами
    std::vector<Pair> m_candidates, m_kept;
    std::vector<char> m_moved;
};

} // namespace kp
