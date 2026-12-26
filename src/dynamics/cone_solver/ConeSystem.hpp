#pragma once
// Остров точного решателя в том виде, в каком его видят круги: тела, площадки касаний, скорости тел и то,
// что делает каждая точка. Здесь же матрица острова
//
//   A = M + Jᵀ G J,
//
// по блоку 6 × 6 на тело и на пару связанных тел. M — массы и инерции тел, J — скорости точек по скоростям
// тел, G — отклик точки на скорость: ρ у держащей, ноль у открытой, у скользящей — ρ, умноженное на
// производную проекции на конус трения. Жёсткость ρ = effectiveMass / softness, кг. Остров собирает
// ConeSolver, по матрице решают ProximalRound, SingleBodySolver и ConeSolver::hold.

#include "math/BodyMatrix.hpp"

namespace kp {

// Подвижное тело: масса, кг, инерция в осях мира и обратная к ней — по строкам. За подшаг, пока касаний нет,
// скорость становится v ← damp v + gain (затухание и внешние силы), затем её меняют силы касаний.
struct ConeBody {
    Real mass = 0;
    Real largestArm = 0;  // м, наибольшее плечо точки на теле; ставит build
    Real pointCount = 0;  // точек на теле; ставит build
    Real inverseMass = 0; // 1/кг; ставит build
    Lanes inertia[3], inverseInertia[3];
    BodyMatrix::Twist velocity, gain, damp{all(1), all(1)};
};

// Площадка: до четырёх точек касания двух тел. Нормаль и трение у каждой точки свои: тело в ложбине рельефа
// держат разные грани. Скорости — вдоль осей точки, скорость тела b относительно a; расхождение — плюс.
struct ConePatch {
    int a = -1, b = -1; // места тел; −1 — тело без массы, после build его место — за последним телом
    int pointCount = 0;
    Lanes friction{};
    Lanes3 axes[3];     // нормаль от a к b и две касательные, правая тройка
    Lanes3 armA, armB;  // от центров тел до точек, оси мира, м
    Lanes separation{}; // м; точка с зазором вправе сблизиться на него за подшаг
    // Единица: касание ещё не давило, и что делает точка, скажет сближение. Ноль: видно по прошлому импульсу.
    Lanes fresh = all(1);
    Lanes isElastic{};     // единица: точка с отскоком
    Lanes3 drivenVelocity; // м/с, от движения тел без массы
    Lanes3 centripetal;    // м/с², ускорение тех же точек от их вращения: ω × (ω × r)
    // Единица: точка закреплена на теле и поворачивается с ним. Ноль: катится по нему.
    Lanes pinnedA = all(1), pinnedB = all(1);
    Lanes3 arcVelocity; // м/с, средняя за подшаг скорость расхождения точек от поворота плеч: ½ h ω × (ω × r)
    Lanes3 impulse;     // Н·с за целый подшаг
    // Точки сочленения (JointPatch.hpp): держат в любую сторону. jointGap — их расхождение, м, вдоль осей площадки.
    bool isJoint = false;
    Lanes3 armShiftA, armShiftB; // м: насколько плечи сочленения отодвинуты от начала подшага (JointArcs.hpp)
    Lanes3 jointGap;
    // Полосы ползуна или шарнира с приводом (LinePatch.hpp): сила только вдоль axes[0], от lowest до highest, Н·с за
    // целый подшаг. rail — плечо точки прямой на теле a, м; isPlaced — точка тела b обязана остаться на прямой;
    // lineGap — м до предела хода.
    bool isLine = false;
    // rodLength — м: точка тела b держится не на прямой, а на этом расстоянии от точки тела a; 0 — на прямой.
    // drag — кг: демпфер убавляет импульс на drag · скорость.
    Lanes lowest{}, highest{}, isPlaced{}, lineGap{}, rodLength{}, drag{};
    // Полоса упругой сварки: жёсткость, Н/м, вязкость, Н·с/м, и растяжение, м. springVelocity, м/с, — слагаемое b её
    // уравнения J v + b + c λ = 0 (ConeSolver::loadSprings).
    Lanes elasticity{}, viscosity{}, stretch{}, springVelocity{};
    Lanes3 rail;
    // Прямая — касательная к кривой: её точка уходит на ½ bend s² (1/м), где s = along · (сдвиг точки от rail), м.
    Lanes bend{};
    Lanes3 along;
    Lanes3 turningArm; // м: от середины сочленения до точки, если полоса — половина пары сил; иначе 0
    // У предела наклона — главные оси тел, угол между которыми он ограничивает; у прочих полос 0.
    Lanes3 tiltAxisA, tiltAxisB;
};

// Производная ответа точки по входу. У держащей точки она единичная, у открытой нулевая, а на поверхности
// конуса или цилиндра — сумма двух слагаемых по ортогональным направлениям:
//
//   along g gᵀ + across h hᵀ,   g = (generatrixNormal, generatrixTangent d),   h = (0, −d_z, d_y).
//
// Здесь g — образующая, h — перпендикуляр к скольжению, d = (directionY, directionZ) — единичное
// направление касательной части входа.
struct ConeProjectionDerivative {
    Lanes directionY{}, directionZ{};
    Lanes generatrixNormal{}, generatrixTangent{};
    Lanes alongWeight{}, acrossWeight{};
};

// Те же площадки в круге: λ₀ и b, и то, что точка отвечает на скорость.
struct ConePoints {
    // Что делают точки площадки вместе: все открыты; есть держащая, скользящих нет; есть скользящая.
    enum class State : char { Open, Holding, Sliding };

    Lanes live{};        // единица — полоса занята точкой
    LaneMask isLocked{}; // точка сочленения: закон Кулона её не касается
    bool isLine = false; // полосы вдоль прямых: импульс от lowest до highest, Н·с за этот толчок
    Lanes lowest{}, highest{};
    Lanes compliance{};      // c, 1/кг: на сколько полоса уступает импульсу; у жёсткой ноль
    Lanes lawMass{};         // кг: с этим множителем скорость вошла в projectionInput
    Lanes touchSeparation{}; // м; зазор меньше этого — касание
    Lanes effectiveMass{};   // кг: 1 / Σ (1/m + |r|² tr I⁻¹ / 3) по двум телам точки; у пустой полосы ноль
    Lanes inverseEffectiveMass{};
    Lanes stiffness{}; // кг: ρ = effectiveMass / softness
    // Доля массы точки, если масса каждого тела поделена между всеми его точками, и доля, взятая на шаге.
    Lanes massShare = all(1), takenShare = all(1);
    Lanes holding{}, wasSliding{}; // единица — точка держит, скользит
    Lanes holdingInFactor{};       // единица — точка держит в готовом разложении матрицы
    // Закон точки: у стоящей конус |λ_t| ≤ μ λ_n, у скользящей цилиндр |λ_t| ≤ cylinderLimit.
    Lanes coneFriction{};   // μ у стоящей точки, у скользящей ноль
    Lanes cylinderLimit{};  // Н·с, наибольшее трение скользящей точки
    Lanes3 startImpulse;    // λ₀
    Lanes3 bias;            // b
    Lanes3 axisVelocity;    // J v + b; у шага поиска ρ J Δv
    Lanes3 projectionInput; // то, что проецируется на конус трения
    // Импульсы и то, чем их велит заменить закон (lawViolationSquared); у шага поиска — проекция на доле.
    Lanes3 currentImpulse, projected;
    // Ответ ConeSolver::hold, где точки держат или открыты: импульсы и скорости J v + b.
    Lanes3 holdingImpulse, holdingVelocity;
    Lanes insideCone{};                  // единица — projectionInput внутри конуса
    ConeProjectionDerivative derivative; // производная проекции в projectionInput
    State state = State::Open;
    bool rowIsB = false;    // строки блока пары в матрице — тела b
    Lanes nextSeparation{}; // м, зазор после подшага
    size_t link = 0;        // место пары тел в матрице
};

// Какие точки держат после решения — для следующего толчка.
struct HoldingCheck {
    bool matchesFactor;      // те же, что в готовом разложении матрицы
    bool noneSliding = true; // каждая точка держит или открыта

    void record(ConePoints& points, LaneMask holds) {
        const LaneMask isOpen = points.currentImpulse.x <= Lanes{};
        points.holding = pick(holds, all(1), Lanes{});
        noneSliding = noneSliding && !any(~(holds | isOpen));
        matchesFactor = matchesFactor && !any(points.holding != points.holdingInFactor);
    }
};

// Площадка и её точки в круге — вместе: for (auto [patch, points] : system.eachPatch()).
struct PatchWalk {
    struct Pair {
        ConePatch& patch;
        ConePoints& points;
    };
    struct Iterator {
        ConePatch* patch;
        ConePoints* points;
        Pair operator*() const { return {*patch, *points}; }
        void operator++() { ++patch, ++points; }
        bool operator!=(const Iterator& other) const { return patch != other.patch; }
    };
    Iterator first, last;
    Iterator begin() const { return first; }
    Iterator end() const { return last; }
};

struct ConeSystem {
    using Twist = BodyMatrix::Twist;

    StepArray<ConeBody> bodies;
    StepArray<ConePatch> patches;
    StepArray<ConePoints> points;                    // по площадкам
    StepArray<ConeProjectionDerivative> derivatives; // по площадкам: производные скользящих точек
    // По телам, последним — тело без массы. solveVector — правая часть solve и его ответ.
    StepArray<Twist> velocity, solveVector;
    Real substep = 0;                // с
    Real softness = 0;               // ε = m / ρ: доля импульса, на которую решение не доходит до жёсткого ответа
    bool isFactorValid = false;      // разложение годится шагу Ньютона
    bool isFactorForHolding = false; // и собрано ровно для точек holding
    bool hasJoints = false;          // среди площадок есть сочленения
    bool hasLines = false;           // и среди них — ползуны и приводы
    bool hasMotors = false;          // а среди тех — приводы или трение: сила ограничена с обеих сторон
    bool hasSprings = false;         // и упругие сварки
    bool isLooped = false;           // связи замкнуты в кольцо
    PatchWalk eachPatch() {
        return {{patches.data(), points.data()}, {patches.data() + patches.size(), points.data() + points.size()}};
    }
    // Рельсы с податливостью (ConeRounds.cpp) нужны, только если сочленения спорят друг с другом.
    bool hasSoftRails() const { return hasLines && isLooped; }
    bool isHoldingOnly = false; // в разложении все точки держат или открыты

    void clear();
    void build(Real h); // тела и площадки добавлены; h — подшаг, с
    void setSoftness(Real to);
    void factorHolding(); // все точки держат или открыты по holding

    // Сборка по частям: массы тел, вклад каждой площадки по её состоянию и производной, разложение. Если
    // derivativeSoftness < 1, импульсы идут своими переменными (ProximalRound::solvePrimalDual), и производная
    // смягчена на эту долю; единица оставляет производную как есть.
    void beginAssembly();
    void addPatch(size_t patch, Real derivativeSoftness);
    void factor();
    void solve();

    // Верхняя граница скорости одной точки относительно другой, м/с, при скоростях тел острова v.
    Real pointSpeedBound(const StepArray<Twist>& v) const;
    Real pointTravelBound(const StepArray<Twist>& v) const { return substep * pointSpeedBound(v); } // за подшаг, м

private:
    void computePointMasses();
    void measurePatch(size_t patch);
    void addMasses();
    template<class LinearAngular, class AngularAngular>
    void addPatch(const ConePatch& patch, const ConePoints& point, const Lanes (&linearLinear)[3],
                  const LinearAngular& linearAngular, const AngularAngular& angularAngular);
    void addHeld(const ConePatch& patch, const ConePoints& point);
    void addSloped(const ConePatch& patch, const ConePoints& point, const ConeProjectionDerivative& slope);

    BodyMatrix m_matrix;
};

} // namespace kp
