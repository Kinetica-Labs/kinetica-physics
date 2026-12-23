#pragma once
// Остров для ConeSolver: тела, площадки касаний, скорости и что делают точки в нынешнем круге — и матрица M + Jᵀ G J, по блоку 6 × 6 на
// тело и на пару связанных тел. G точки: ρ у держащей, ноль у открытой, у скользящей — ρ на производную проекции на конус трения.

#include <math/BodyMatrix.h>

namespace kp {

// Подвижное тело: масса, кг, инерция в осях мира и обратная к ней — по строкам. За подшаг скорость v ← damp v + gain, затем силы касаний.
struct ConeBody {
    Real mass = 0;
    Real radius = 0, touches = 0, lightness = 0; // ставит build: наибольшее плечо точки, м; точек на теле; 1 / mass, 1/кг
    Lanes inertia[3], inverseInertia[3];
    BodyMatrix::Twist velocity, gain, damp{all(1), all(1)};
};

// До четырёх точек двух тел; нормаль и трение у каждой свои: тело в ложбине рельефа держат разные грани. Скорость b относительно a — вдоль
// осей точки: расхождение — плюс у нормали; carry — её слагаемое от движения тел без массы. Точка с зазором вправе сблизиться на него за
// подшаг.
struct ConePatch {
    int a = -1, b = -1; // места тел; −1 (после build — место за последним телом) — тело без массы
    int count = 0;
    Lanes friction{};
    Lanes3 axes[3];    // нормаль от a к b и две касательные, правая тройка
    Lanes3 armA, armB; // точки от центров тел, оси мира, м
    Lanes gap{};       // м
    Lanes fresh = all(1); // ноль — что делает точка, видно по прошлому импульсу; единица — скажет сближение: касание ещё не давило
    Lanes3 carry;      // м/с
    Lanes3 pull;       // м/с²: ускорение тех же точек, ω × (ω × r)
    Lanes pinnedA = all(1), pinnedB = all(1); // точка — за материал тела и поворачивается с ним; ноль — катится по нему
    Lanes3 bend;       // м/с: средняя за подшаг скорость расхождения точек от поворота плеч, ½ h ω × (ω × r)
    Lanes3 impulse;    // Н·с за целый подшаг
};

// Производная ответа точки: у держащей единичная, у открытой ноль, на поверхности конуса или цилиндра — along g gᵀ + across h hᵀ,
// g = (up, lift c, lift s) — образующая, h = (0, −s, c) — поперёк скольжения.
struct ConeSlope {
    Lanes c{}, s{}, up{}, lift{}, along{}, across{};
};

// Те же точки в круге: λ₀, b и то, чем точка отвечает на скорость.
struct ConePoints {
    enum class Act : char { open, holds, slides }; // все точки открыты; прочие держат; хотя бы одна скользит
    Lanes live{}, thin{};                 // единица — полоса занята точкой; м: зазор меньше — касание
    Lanes mass{}, inverse{}, stiffness{}; // масса точки, кг, обратная к ней и ρ; у пустой полосы — ноль
    Lanes split = all(1), own = all(1);   // доля этой массы, если тела поделить между всеми их точками; и доля, взятая на этом шаге
    Lanes grip{}, slides{}, built{};      // единица — точка держит, скользит; built — держит в готовом разложении
    Lanes lift{}, limit{};                // μ у стоящей точки, ноль у скользящей; её наибольшее трение, Н·с
    Lanes3 start, aim;                    // λ₀ и b
    Lanes3 along;                         // J v + b, у шага поиска — ρ J Δv
    Lanes3 pull;                          // что проецируется на конус
    Lanes3 held, trial;                   // импульсы и чего точки хотят взамен (look); у шага поиска — проекция и она же на пробной доле
    Lanes3 found, pace;                   // ответ одной подстановки (ConeSolver::hold): импульсы и скорости J v + b
    Lanes holds{};                        // единица — pull внутри конуса
    ConeSlope slope;                      // производная проекции в pull; across — собственное число поперёк скольжения
    Act act = Act::open;
    bool rowIsB = false;                  // строки блока пары — тела b
    Lanes gap{};                          // зазор после подшага, м
    size_t link = 0;                      // место пары тел в матрице
};

struct ConeSystem {
    using Twist = BodyMatrix::Twist;

    StepArray<ConeBody> bodies;
    StepArray<ConePatch> patches;
    StepArray<ConePoints> points;    // по площадкам
    StepArray<ConeSlope> slopes;     // по площадкам: производные скользящих в готовом разложении
    StepArray<Twist> velocity, step; // по телам, последним — тело без массы; step — правая часть solve и его ответ
    Real substep = 0, softness = 0;  // с; m/ρ — доля импульса, на которую решение не доходит до жёсткого ответа
    bool kept = false;               // разложение ещё годится шагу Ньютона
    bool fits = false;               // и оно — ровно от grip
    bool pure = false;               // в готовом разложении все точки держат или открыты

    void clear();
    void build(Real substep); // тела и площадки добавлены
    void soften(Real to);
    void factorHeld(); // точки держат или открыты по grip
    // По одной: масса тел, вклад каждой площадки по act, holds и slope, разложение. among < 1 — импульсы идут своими переменными
    // (ConeRound::leap).
    void begin();
    void add(size_t patch, Real among);
    void factor();
    void solve();
    // Скорость, м/с, больше которой точки двух тел относительно друг друга не движутся: |v| + r |ω| у каждого.
    Real fastest(const StepArray<Twist>& v) const;

private:
    void weigh();
    void addMasses();
    void addHeld(const ConePatch& patch, const ConePoints& points);
    void addSloped(const ConePatch& patch, const ConePoints& points, const ConeSlope& slope);

    BodyMatrix m_matrix;
};

} // namespace kp
