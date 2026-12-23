#pragma once
// Опора и трение острова одной выпуклой задачей в скоростях его тел (ConeRound), круг за кругом от прошлого ответа — проксимальный метод
// (Rockafellar 1976). В покое податливости 1/ρ нет: v = 0 — ответ тогда и только тогда, когда опора и трение могут уравновесить вес, —
// теорема Моро о разложении по конусу и двойственному ему. Раздельные проходы опоры и трения согласовать их не могут — арка и карточный
// домик падали.
// Пока точки держат или открыты, как в прошлый раз, задача линейна: одна подстановка готовым разложением (hold). Если скорости при этом
// так малы, что ни одна точка не дойдёт до края конуса, подшаги идут накатом — без точек вовсе (coast): в покое остров стоит дешевле
// проходов. Скользящей точке конус велит отрываться со скоростью μ |u_t| (de Saxcé, Feng 1998), поэтому её трение ограничено не
// нынешней опорой, а пределом из прошлого круга (задача Треска; Haslinger): на неподвижной точке кругов остаётся закон Кулона.

#include <dynamics/time_stepping/ConeLanding.h>
#include <dynamics/time_stepping/ConeLone.h>
#include <dynamics/time_stepping/ConeRound.h>

namespace kp {

class ConeSolver {
public:
    using Twist = ConeSystem::Twist;
    // Точки глубже depth идут к поверхности, но не дальше most, м.
    struct Parting {
        Real depth, most;
    };

    // Новый остров на прежней памяти: тела и площадки добавляет вызывающий, затем build; substep — с. Площадки можно добавить и посреди
    // кадра, снова с build.
    void clear();
    void build(Real substep);
    StepArray<ConeBody>& bodies() { return m_system.bodies; }
    StepArray<ConePatch>& patches() { return m_system.patches; }
    // Вызывающий поставил зазоры по позам; arms — и плечи: разложение и силы точек на тела — от прежних.
    void moved(bool arms);

    // Кадр из n подшагов — n + 1 толчок: первый и последний — в полподшага, и последний тел не двигает (схема Верле «толчок — сдвиг —
    // толчок»): второй порядок по времени при том же подшаге.
    // Толчок в долю подшага share, most — шагов Ньютона, не больше. Зазоры после него — по скоростям точек; поворот вызывающий сверяет сам.
    void solve(Real share, bool moves, int most);
    // Последний толчок — половина прошлого, если после неё давящие точки не расходятся и не сходятся, а держащие не скользят. Нет — скорости
    // тел прежние, и его надо решать.
    bool lasts();
    // Толчки накатом с номера first до last включительно, где last — последний толчок кадра; ответ — сколько их прошло.
    int coast(int first, int last);
    bool coastOnce(Real share, bool moves); // один толчок; импульсы и зазоры точек — потом (gather)
    // После последнего толчка: глубокие точки расходятся сдвигом поз.
    void part(const Parting& rule, int most);

    // Прибавка скорости за целый подшаг от импульсов прошлого толчка, M⁻¹ Jᵀ λ.
    const StepArray<Twist>& change();
    void gather(); // импульсы и зазоры точек после наката

    Twist travel(size_t body) const; // сдвиг тела за coast или part, м и рад
    Real passed() const { return m_passed; }   // путь самой быстрой точки за последний вызов — не больше этого, м
    Real deepest() const { return m_deepest; } // наименьший зазор, м

private:
    void lookDeep();
    void guess();
    void warmStart();
    void trust();
    void turnArms(bool turning);
    void fly(); // касаний нет
    bool hold();
    Real settleHeld();
    bool strikes() const;
    void newton(int most);
    // Наибольшие, м/с: нарушение закона Кулона у держащих и у скользящих точек, скорость точек друг относительно друга и скорость, которую
    // опора точки дала бы её массе.
    struct Violation {
        Real rest, slide, rush, load;
    };
    Violation violation(bool first);
    void judge(const Violation& off);
    bool alone();
    void rounds(Violation off, int most);
    void minimise(const Violation& off, int most);
    bool enough(const Violation& off, int round) const;
    Real held() const; // м/с: держащая точка, которая ползёт медленнее, стоит

    ConeSystem m_system;
    ConeRound m_round{m_system};
    ConeLanding m_landing{m_system};
    ConeLone m_lone{m_system};
    StepArray<Twist> m_change;            // прибавка скорости от импульсов точек за целый подшаг, M⁻¹ Jᵀ λ
    StepArray<Twist> m_pressed, m_travel; // суммы скоростей за накат: где импульсы менялись и все
    Real m_share = 1;                 // доля подшага у толчка
    Real m_slack = 0;                 // м/с: столько точкам можно пройти до смены того, что они делают
    Real m_deepest = 0, m_passed = 0;
    Real m_carried = 0, m_gained = 0; // наибольшие скорости, м/с, которые дают телу за подшаг импульсы касаний и внешние силы
    Real m_eased = 0;                 // m/ρ последнего решённого круга
    Real m_scale = 0;                 // м/с за подшаг от прежних импульсов
    bool m_moves = true;              // после толчка тела идут подшаг
    bool m_quiet = false;             // подшаг — покой, а не удар
    bool m_struck = false;            // удар в этом кадре уже был
    bool m_careful = false;           // в этом кадре жёсткий круг уже не сходился: твердеть постепенно
    bool m_calm = true;               // ни одна точка не скользит
    bool m_held = false;              // hold уже решил этот толчок, и круг начинается с его ответа
    bool m_moving = false;            // опора без массы движется
    bool m_warm = false;              // m_change — от нынешних импульсов и плеч
    bool m_coasting = false;          // толчки накатом импульсам точек ещё не прибавлены
    bool m_turning = false;           // в скоростях точек есть дуга поворота плеч
};

} // namespace kp
