#pragma once
// Нормальные импульсы всех точек контакта — одной задачей дополнительности, а не пара за парой.
//
// Обход пар передаёт нагрузку вдоль цепочки тел по одному звену за проход и при отношении масс
// 1000 : 1 не сходится; мягкий контакт к тому же пружина с жёсткостью m ω², где m — масса самой пары,
// а не груза: под тонной куб в килограмм вдавливался на 14 см (замер H39). Здесь условия жёсткие и
// решаются разом для всех точек — тем же перебором активного набора, что в точном шаге (ActiveSet):
//   λ ≥ 0,  v_n ≥ цель,  λ (v_n − цель) = 0,
// цель — −gap / h у точки, которая ещё не коснулась (сближаться можно не быстрее, чем до касания),
// скорость выталкивания biasRate · глубина (не больше pushSpeed) у вошедшей, ноль в проходе без
// поправки положения. Ответ не зависит от отношения масс.
//
// Задача решается не на всех точках островка, а на рабочем наборе: в него входят точки с накопленным
// импульсом и самые нарушенные из остальных; прочие только проверяются по скорости, и набор
// расширяется, пока нарушенных нет. На выходе это решение полной задачи — у точки вне набора λ = 0 и
// v_n ≥ цель, — а цена растёт с числом давящих точек, а не всех: у составных тел на пару приходятся
// сотни точек при шести независимых условиях, и перебор на всех точках блуждал (три вложенных ведра —
// 57 мс на кадр).
//
// Тела делятся на островки — группы, связанные контактами через подвижные тела. Островок, в котором
// точек больше rowLimit, решается по-старому, парами на пружинах (SoftContact::solveNormals): там шаг
// приближённый. Признак — по островку целиком: если часть его точек решать жёстко, а часть на
// пружинах, он не успокаивается (шары в ведре).

#include <math/StepMemory.h>
#include <dynamics/event_driven/SetFactor.h>
#include <dynamics/time_stepping/ContactLevels.h>
#include <dynamics/time_stepping/SpringContacts.h>
#include <joints/JointSet.h>

#include <vector>

namespace kp {

class IslandNormals {
public:
    // iterations — SoftStep::directIterations: шагов перебора набора на островок за одно решение, не больше; ноль — без предела.
    IslandNormals(int rowLimit, Real biasRate, int iterations, Real rollingArm = 0, bool coupled = false)
        : m_rowLimit(rowLimit), m_iterations(iterations), m_biasRate(biasRate), m_separateFriction(rollingArm == 0 && !coupled) {}
    // Островок с сочленением, чьи тела накопленные импульсы не держат, а бросают, начинает с нуля (dropThrowing).
    void warmStart(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, const JointSet& joints, Real pushSpeed);
    void rub(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, Real h, Real rollingArm, bool follow);
    // Опора и трение одной системой (IslandGrip) — островкам, где касаются подвижные тела с отношением масс от ratio, а площадки, которым
    // хватает трения, всё равно скользят. Ноль — никому.
    void grip(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, bool withBias, Real h, Real pushSpeed, Real ratio);
    SpringContacts springs;
    // moving — по телам: решаются только контакты и островки, где движется хоть одно тело; nullptr — все.
    void solve(StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, bool withBias, Real h, Real pushSpeed,
               const StepArray<char>* moving = nullptr);
    // Плечи контакта для проверки опор без обхода точек (solveSupports): тела пары и наибольшее расстояние её точек контакта от
    // центров масс тел в позах начала шага, м, — суммой модулей координат (она не меньше длины и не требует корня). arm < 0 —
    // границы нет: у скруглённой формы плечо зависит от нормали, а точка идёт за формами (SoftContact::follow).
    struct Reach {
        int a, b;
        Real armA, armB;
        static Reach of(const ContactPair& pair, Vector3 centreA, Vector3 centreB);
    };
    // Заканчивает только попарное решение больших островков. Жёсткая совместная реакция уже найдена. reach — плечи контактов,
    // созданных в начале шага, по порядку; у контактов, дописанных посреди шага, их нет.
    void solveSupports(StepArray<SoftContact>& contacts, const StepArray<Reach>& reach, const std::vector<Body>& bodies, StepArray<SolverBody>& states, Vector3 gravity,
                       Real h) const;
    // Уровни зависимости контактов шага: ими же идут проходы тёплого старта и трения (SoftStep).
    ContactLevels levels;

private:
    // Точка контакта в задаче островка; a и b — места её тел в островке.
    struct Row {
        size_t contact, point;
        int a, b;
    };
    // Островок решается своей системой, со своей нумерацией тел: цена решения зависит от его размера,
    // а не от размера мира, и островки идут в разных потоках. Одной системой на всех цена росла как
    // куб числа тел: 400 кубов столбиками по четыре стоили 800 мс на кадр (замер study-scale).
    struct Island {
        StepArray<Row> rows;      // в порядке контактов
        StepArray<int> members;   // номера тел мира
        StepArray<Body> bodies;     // их масса, инерция и нынешняя ориентация — всё, что берёт решатель
        StepArray<char> working;  // по rows: рабочий набор
        // Разложение последнего решения и строки его линий. Пока давят те же точки, а тела стоят, следующему
        // подшагу хватает подстановки (reuse): матрицу и разложение заново не строят.
        SetFactor factor{0};
        StepArray<size_t> listed;
        bool kept = false; // разложение держит ровно давящие строки
        Real spread = 1;   // наибольшее отношение масс подвижных тел в касании
        int localBody(int body, const std::vector<Body>& world, StepArray<int>& place);
    };
    struct Pass {
        bool withBias;
        Real h, pushSpeed;
    };
    // Какие контакты идут в общую задачу: островки, уложившиеся в предел.
    void choose(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies);
    Real excess(const SoftContact::NormalRow& row, const StepArray<SolverBody>& states, const Pass& pass) const;
    void solveIsland(Island& island, StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, StepArray<SolverBody>& states, const Pass& pass) const;
    // allowed — предел ActiveSet::iterations этого решения; возвращает, сколько шагов перебора ушло.
    int solveWorking(Island& island, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Pass& pass, int allowed) const;
    // Поправка импульсов давящих точек прежним разложением; false — набор уже не тот, ничего не изменено.
    bool reuse(Island& island, StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Pass& pass) const;
    bool extend(Island& island, const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states, const Pass& pass) const;

    int m_rowLimit, m_iterations;
    Real m_biasRate;
    enum class Method : char { Together, Pairwise, Layered };
    StepArray<Method> m_methods; // по контактам, одно решение на весь остров
    bool m_separateFriction, m_hasLayers = false;
    size_t m_springPairs = 0;
    StepArray<Island> m_islands;
};

} // namespace kp
