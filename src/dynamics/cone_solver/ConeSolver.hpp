#pragma once
// Точный решатель острова: опору и трение всех касаний находит одной выпуклой задачей в скоростях тел, а не
// проходами по касаниям. Проходы, которые ищут опору и трение порознь, согласовать их не могут: арка и
// карточный домик от них падали.
//
// Задача. После внешних сил тела летят со скоростями v₀. В точке касания есть импульс λ = (λₙ, λₜ). Закон
// Кулона разрешает давить только от себя (λₙ ≥ 0), а трению — не больше μ λₙ: λ лежит в конусе трения.
// Точка держит (давит и сцеплена с телом), скользит или открыта (тела разошлись).
// Скорость точки относительно другой равна u = J v + b. Здесь J говорит, как она зависит от скоростей тел, а
// b не зависит от них: это разрешённое сближение и движение опор. Нужны скорости v и импульсы λ, при которых
// тела получают ровно то, что дают точки: M (v − v₀) = Jᵀ λ. Это условие минимума выпуклой функции одних
// скоростей:
//
//   v = argmin ½ |v − v₀|²_M + Σ |P(λ₀ − ρ (J v + b))|² / 2ρ,    λ = P(λ₀ − ρ (J v + b)).
//
// P — проекция импульса точки на её конус, ρ — жёсткость точки (масса точки m, делённая на податливость ε),
// λ₀ — импульсы, с которых начат круг. Первое слагаемое — энергия, которую касания передают телам, второе —
// штраф за сближение и скольжение, которых закон не разрешает.
//
// Откуда это. Касания одной выпуклой задачей в скоростях решают MuJoCo (Todorov 2014, «Convex and
// analytically-invertible dynamics with contacts and constraints») и SAP (Castro и др. 2022, arXiv
// 2110.10107). Ту же формулу, выпуклую задачу внутри проксимальных кругов, независимо опубликовали авторы
// LODOS-v2 (Beker, Geist, Martius 2026, arXiv 2611.08868).
//
// Круги. При конечной ρ точка немного податлива. Жёсткий ответ получается кругами: λ₀ следующего круга — это
// λ предыдущего, и так до тех пор, пока ответ не станет законом Кулона (проксимальный метод, Rockafellar
// 1976). Один круг решает ProximalRound, ведёт круги ConeRounds. В покое податливость ничтожна: v = 0 —
// ответ тогда и только тогда, когда опора и трение могут уравновесить вес (теорема Моро о разложении по
// конусу и двойственному ему).
//
// Скользящая точка. Конус велит скользящей точке отрываться со скоростью μ |uₜ| (de Saxcé, Feng 1998), а у
// настоящего контакта такого отрыва нет. Поэтому трение скользящей точки ограничено не нынешней опорой, а
// пределом из прошлого круга (задача Треска, Haslinger): конус заменяется цилиндром. У точек, которые не
// скользят, остаётся закон Кулона.
//
// Толчок решается одним из трёх способов, от дешёвого к дорогому:
//   накат (ConeCoast)   — ни одна точка не доходит до края конуса, и точки не нужны вовсе;
//   подстановка (HoldSubstitution) — точки в том же состоянии, что в прошлый толчок, и задача линейна: хватает готового
//                         разложения;
//   круги (ConeRounds)  — какая-то точка меняет состояние.

#include "ConeCoast.hpp"
#include "ConeKick.hpp"
#include "ConeRounds.hpp"
#include "HoldSubstitution.hpp"
#include "LandingPrediction.hpp"

#include <utility>

namespace kp {

class ConeSolver {
public:
    using Twist = ConeSystem::Twist;
    // Точки глубже depth идут к поверхности, но не дальше maxShift, м.
    struct PushOutRule {
        Real depth, maxShift;
    };

    ConeSolver() = default;
    // Накат, круги и посадка помнят, где лежат система и толчок, поэтому копировать решатель нельзя.
    ConeSolver(const ConeSolver&) = delete;
    ConeSolver& operator=(const ConeSolver&) = delete;

    // Новый остров на прежней памяти: тела и площадки добавляет вызывающий, затем build; substep — с.
    // Площадки можно добавить и посреди кадра, снова вызвав build.
    void clear();
    // isLooped — связи замкнуты в кольцо (предмет между двумя пальцами): силы внутри него движением не определены.
    void build(Real substep, bool isLooped = false);
    StepArray<ConeBody>& bodies() { return m_system.bodies; }
    StepArray<ConePatch>& patches() { return m_system.patches; }
    // Вызывающий пересчитал зазоры площадок по позам тел. Если пересчитал и плечи (arms), разложение и
    // прибавка скорости от импульсов устарели.
    void patchesRefreshed(bool arms);

    // Кадр из n подшагов — n + 1 толчок: первый и последний — в полподшага, и последний тел не двигает (схема
    // Верле «толчок — сдвиг — толчок»): второй порядок по времени при том же подшаге. Толчок в долю подшага
    // share; bodiesMove — идут ли после него тела; maxSteps — не больше шагов Ньютона. Зазоры после него
    // ставятся по скоростям точек; поворот тел меняет их вторым порядком, и это учитывает вызывающий
    // (patchesRefreshed).
    void solve(Real share, bool bodiesMove, int maxSteps);
    // Скорости начала кадра — до первого толчка и до гироскопического момента перед ним.
    void rememberFrameStart();
    // Последний толчок — половина прошлого, если после неё давящие точки не расходятся и не сходятся, а
    // держащие не скользят. Нет — скорости тел прежние, и толчок надо решать.
    bool tryHalfPreviousKick();
    // После последнего толчка: глубокие точки расходятся сдвигом поз. Ответ — было ли что раздвигать.
    bool pushOut(const PushOutRule& rule, int maxSteps);
    // Прибавка скорости за целый подшаг от импульсов прошлого толчка, M⁻¹ Jᵀ λ.
    const StepArray<Twist>& contactGain();

    // Толчки, в которых касания решать не нужно.
    ConeCoast& coast() { return m_coast; }
    // Сдвиг тела, м и рад, за последний накат или за выталкивание.
    Twist displacement(size_t body) const;
    // Энергия, которую дали телам касания, упоры и сопротивление среды с прошлого вызова, Дж. Считается у кусков с
    // сочленениями; накат в неё не входит.
    Real takeOutsideWork() { return std::exchange(m_outsideWork, 0); }
    // Наибольшая прибавка скорости тела за подшаг от внешних сил, м/с.
    Real forceSpeed() const { return m_kick.forceSpeed; }
    Real maxPointTravel() const { return m_kick.maxPointTravel; } // путь самой быстрой точки за последний вызов, м

private:
    void updateDeepest();
    void fly();
    void solveKick(int maxSteps);
    void loadSprings();
    void solveWithArcs(int maxSteps);
    void solveOnMiddleArms(int maxSteps);
    void finishPreviousSubstep(int maxSteps);
    void solveStiffened(int maxSteps, int mostSolves);
    bool settleArcs(int maxSteps, int mostSolves);
    void rememberStart();
    void returnToStart();
    void armsMoved();
    Lanes turnOfTilt(const ConePatch& patch) const;
    Real outsideWork() const;

    ConeSystem m_system;
    ConeKick m_kick;
    ConeCoast m_coast{m_system, m_kick};
    LandingPrediction m_landing{m_system};
    HoldSubstitution m_substitution{m_system, m_kick};
    ConeRounds m_rounds{m_system, m_kick};
    StepArray<Twist> m_startVelocity;   // по телам: скорости до толчка (rememberStart)
    StepArray<Twist> m_frameVelocity;   // по телам: скорости, с которыми начался кадр
    StepArray<Lanes> m_startSeparation; // по площадкам: зазоры до толчка
    bool m_startsFrame = false; // толчок — первый в кадре
    Real m_outsideWork = 0;     // Дж (takeOutsideWork)
    Real m_deepest = 0;         // м: наименьший зазор
};

} // namespace kp
