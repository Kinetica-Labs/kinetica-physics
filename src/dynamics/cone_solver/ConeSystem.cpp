// Остров и его матрица. build готовит тела и площадки: сколько на теле точек, какие тела связаны, какую массу
// чувствует каждая точка. Потом матрицу собирают (factorHolding или beginAssembly, addPatch, factor) и
// решают.
//
// Точка с весом γ добавляет к блокам матрицы γ W Wᵀ, где W = (D, r × D) — что делает с телом единичный
// импульс вдоль направления D в точке с плечом r. Блок пары тел получает то же со знаком минус: телу a
// импульс достаётся с обратным знаком. Держащей точке нужны все три оси D, скользящей — образующая и
// перпендикуляр.

#include "ConeMath.h"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

// Зазор тоньше этой доли наибольшего плеча — касание: дрожь округления в позах не должна давать силу.
constexpr Real kTouchArmFraction = Real(1e-5);

// Места тел площадки по возрастанию: ключ блока пары в матрице.
std::pair<int, int> orderedPair(const ConePatch& patch) { return std::minmax({patch.a, patch.b}); }

// Пары тел с массой, которые связывает хоть одна площадка, по возрастанию и по разу. Заодно тело без массы
// получает место за последним телом.
BodyMatrix::Pairs findLinks(StepArray<ConePatch>& patches, int bodyCount) {
    BodyMatrix::Pairs links;
    links.reserve(patches.size());
    for (ConePatch& patch : patches) {
        if (patch.a < 0) patch.a = bodyCount;
        if (patch.b < 0) patch.b = bodyCount;
        if (patch.a < bodyCount && patch.b < bodyCount) links.push_back(orderedPair(patch));
    }
    std::sort(links.begin(), links.end());
    links.erase(std::unique(links.begin(), links.end()), links.end());
    return links;
}

// Σ (a bᵀ + c dᵀ) по точкам: матрица 3 × 3, строка i — Σ (a_i b + c_i d).
inline void sumOuterProducts(const Lanes3& a, const Lanes3& b, const Lanes3& c, const Lanes3& d, Lanes (&to)[3]) {
    to[0] = sums(a.x * b + c.x * d);
    to[1] = sums(a.y * b + c.y * d);
    to[2] = sums(a.z * b + c.z * d);
}

// Σ [r]× [s]×ᵀ = Σ ((r · s) I − s rᵀ) по точкам. Рядом с s передаётся и −s: знак меняет вызывающий, один раз.
inline void sumCrossProducts(const Lanes3& r, const Lanes3& s, const Lanes3& minusS, Lanes (&to)[3]) {
    const Lanes xx = r.x * s.x;
    const Lanes yy = r.y * s.y;
    const Lanes zz = r.z * s.z;
    to[0] = sums({yy + zz, minusS.x * r.y, minusS.x * r.z});
    to[1] = sums({minusS.y * r.x, xx + zz, minusS.y * r.z});
    to[2] = sums({minusS.z * r.x, minusS.z * r.y, xx + yy});
}

// Вклад одной стороны площадки в блоки: «линейная — угловая» и «угловая — угловая». Блок «линейная —
// линейная» у обеих сторон один.
struct SideBlocks {
    Lanes linearAngular[3];
    Lanes angularAngular[3];
};

// Прибавляет блоки стороны к диагональному блоку её тела.
inline void addToDiagonal(BodyMatrix::Block& own, const Lanes (&linearLinear)[3], const SideBlocks& side) {
    for (int k = 0; k < 3; ++k) {
        own.rows[k].linear += linearLinear[k];
        own.rows[k].angular += side.linearAngular[k];
        own.rows[3 + k].angular += side.angularAngular[k];
    }
}

// Строки матрицы [r]×ᵀ. Знаки — отдельным множителем: строка тогда собирается одной перестановкой.
inline void transposedCrossMatrix(const Lanes& r, Lanes (&rows)[3]) {
    rows[0] = Lanes{1, 1, -1, 1} * Lanes{0, r[2], r[1], 0};
    rows[1] = Lanes{-1, 1, 1, 1} * Lanes{r[2], 0, r[0], 0};
    rows[2] = Lanes{1, -1, 1, 1} * Lanes{r[1], r[0], 0, 0};
}

// Держащая точка весит на всех трёх осях: блоки стороны — суммы γ [r]×ᵀ и γ [r]× [r]×ᵀ по точкам.
inline void heldSide(const Lanes& gamma, const Lanes3& arm, SideBlocks& side) {
    const Lanes3 pull = gamma * arm;
    transposedCrossMatrix(sums(pull), side.linearAngular);
    sumCrossProducts(arm, pull, -gamma * arm, side.angularAngular);
}

} // namespace

void ConeSystem::clear() {
    bodies.clear();
    patches.clear();
    points.clear();
    isFactorValid = isFactorForHolding = isHoldingOnly = false;
    softness = 0;
}

void ConeSystem::build(Real h) {
    hasJoints = hasLines = hasMotors = false;
    substep = h;
    softness = 0;
    isFactorValid = isFactorForHolding = isHoldingOnly = false;
    for (ConeBody& body : bodies) {
        body.inverseMass = 1 / body.mass;
        body.pointCount = 0;
        body.largestArm = 0;
    }
    const int bodyCount = int(bodies.size());
    const BodyMatrix::Pairs links = findLinks(patches, bodyCount);
    velocity.assign(size_t(bodyCount) + 1, Twist{});
    solveVector.assign(size_t(bodyCount) + 1, Twist{});
    points.assign(patches.size(), ConePoints{}); // у площадки могло стать меньше точек
    if (patches.empty()) return; // тела летят

    for (size_t i = 0; i < patches.size(); ++i) {
        const ConePatch& p = patches[i];
        ConePoints& c = points[i];
        if (p.a < bodyCount && p.b < bodyCount) {
            const auto link = std::lower_bound(links.begin(), links.end(), orderedPair(p));
            c.link = size_t(link - links.begin());
        }
        for (int k = 0; k < p.pointCount; ++k) c.live[k] = 1;
        c.isLocked = p.isJoint ? c.live > Lanes{} : LaneMask{};
        c.isLine = p.isLine;
        hasJoints |= p.isJoint;
        hasLines |= p.isLine;
        hasMotors |= p.isLine && any((p.isPlaced <= Lanes{}) & (p.lowest < Lanes{}) & (p.highest > Lanes{}));
        for (const int place : {p.a, p.b})
            if (place < bodyCount) bodies[place].pointCount += Real(p.pointCount);
    }
    m_matrix.build(bodyCount, links);
    // Строки блока пары — тела с меньшим местом, если firstIsRow, иначе другого тела.
    for (size_t i = 0; i < patches.size(); ++i)
        if (patches[i].a < bodyCount && patches[i].b < bodyCount)
            points[i].rowIsB = m_matrix.firstIsRow(points[i].link) != (patches[i].a < patches[i].b);
    computePointMasses();
}

// Массы точек и их жёсткость в покое: ρ = m / ε при kRestSoftness.
void ConeSystem::computePointMasses() {
    for (size_t i = 0; i < patches.size(); ++i) measurePatch(i);
    setSoftness(kRestSoftness);
}

// Масса точки — обратное трети следа её блока J M⁻¹ Jᵀ. У плеча r след поворотной части не больше
// |r|² tr I⁻¹: для меры этого хватает. Заодно считается massShare: доля этой массы, которая остаётся точке, если
// масса каждого тела поделена между всеми его точками.
void ConeSystem::measurePatch(size_t patch) {
    const ConePatch& p = patches[patch];
    ConePoints& c = points[patch];
    Lanes inverse = all(1) - c.live; // пустая полоса получает единицу, и деления на ноль нет
    Lanes inverseWhenShared = inverse;
    Real shortestReach = std::numeric_limits<Real>::infinity();
    const auto addBody = [&](int place, const Lanes3& arm) {
        if (place == int(bodies.size())) return;
        ConeBody& body = bodies[place];
        const Lanes squaredArm = dot(arm, arm);
        const Real inverseTrace = body.inverseInertia[0][0] + body.inverseInertia[1][1] + body.inverseInertia[2][2];
        const Lanes own = all(body.inverseMass) + (inverseTrace / 3) * squaredArm;
        inverse += own;
        inverseWhenShared += body.pointCount * own;
        const Real reach = sqrt(largest(squaredArm));
        body.largestArm = std::max(body.largestArm, reach);
        shortestReach = std::min(shortestReach, reach);
    };
    addBody(p.a, p.armA);
    addBody(p.b, p.armB);
    c.effectiveMass = c.live / inverse;
    c.inverseEffectiveMass = c.live * inverse;
    c.massShare = inverse / inverseWhenShared;
    c.touchSeparation = c.live * (kTouchArmFraction * shortestReach);
}

void ConeSystem::setSoftness(Real to) {
    if (softness == to) return;
    softness = to;
    isFactorValid = isFactorForHolding = false;
    for (ConePoints& c : points) c.stiffness = c.effectiveMass * (1 / to);
}

// Точка тела движется не быстрее |v| + r |ω|, где r — наибольшее плечо, а (|v| + r |ω|)² ≤ 2 (|v|² + r² |ω|²).
// Две точки сближаются или расходятся не быстрее суммы этих скоростей, то есть не быстрее
// √(8 max (|v|² + r² |ω|²)), где max берётся по телам острова.
Real ConeSystem::pointSpeedBound(const StepArray<Twist>& v) const {
    Real most = 0;
    for (size_t b = 0; b < bodies.size(); ++b)
        most = std::max(most, sum(v[b].linear * v[b].linear +
                                  (bodies[b].largestArm * bodies[b].largestArm) * v[b].angular * v[b].angular));
    return sqrt(8 * most);
}

void ConeSystem::factorHolding() {
    addMasses();
    for (size_t i = 0; i < patches.size(); ++i) {
        points[i].holdingInFactor = points[i].holding;
        if (any(points[i].holdingInFactor > Lanes{})) addHeld(patches[i], points[i]);
    }
    m_matrix.factor();
    isHoldingOnly = isFactorForHolding = isFactorValid = true;
}

void ConeSystem::beginAssembly() {
    addMasses();
    isHoldingOnly = true;
    derivatives.resize(patches.size());
}

void ConeSystem::addPatch(size_t patch, Real derivativeSoftness) {
    const ConePatch& p = patches[patch];
    ConePoints& c = points[patch];
    c.holdingInFactor = c.insideCone;
    if (any(c.insideCone > Lanes{})) addHeld(p, c);
    if (c.state != ConePoints::State::Sliding) return;
    derivatives[patch] = derivativeSoftness < 1 ? softenedDerivative(c.derivative, derivativeSoftness * c.takenShare)
                                                : c.derivative;
    isHoldingOnly = false;
    addSloped(p, c, derivatives[patch]);
}

void ConeSystem::factor() {
    m_matrix.factor();
    isFactorValid = true;
    isFactorForHolding = false;
}

void ConeSystem::solve() {
    m_matrix.solve(solveVector);
    solveVector.back() = {}; // тело без массы не движется
}

// Диагональ матрицы острова — M: масса на линейных строках, инерция на угловых.
void ConeSystem::addMasses() {
    m_matrix.clear();
    for (size_t b = 0; b < bodies.size(); ++b) {
        BodyMatrix::Block& own = m_matrix.diagonal(int(b));
        const Real mass = bodies[b].mass;
        own = BodyMatrix::Block{};
        own.rows[0].linear = Lanes{mass, 0, 0, 0};
        own.rows[1].linear = Lanes{0, mass, 0, 0};
        own.rows[2].linear = Lanes{0, 0, mass, 0};
        for (int k = 0; k < 3; ++k) own.rows[3 + k].angular = bodies[b].inertia[k];
    }
}

void ConeSystem::addHeld(const ConePatch& p, const ConePoints& c) {
    const Lanes gamma = c.holdingInFactor * c.stiffness;
    const int massless = int(bodies.size());
    const Lanes total = all(sum(gamma));
    const Lanes linearLinear[3] = {total * Lanes{1, 0, 0, 0}, total * Lanes{0, 1, 0, 0}, total * Lanes{0, 0, 1, 0}};
    SideBlocks sideA, sideB;
    const auto addSide = [&](int body, const Lanes3& arm, SideBlocks& side) {
        heldSide(gamma, arm, side);
        addToDiagonal(m_matrix.diagonal(body), linearLinear, side);
    };
    if (p.a != massless) addSide(p.a, p.armA, sideA);
    if (p.b != massless) addSide(p.b, p.armB, sideB);
    if (p.a == massless || p.b == massless) return;

    // Блок пары: его строки — одного тела, столбцы — другого; какого, решает rowIsB.
    const SideBlocks& row = c.rowIsB ? sideB : sideA;
    const SideBlocks& column = c.rowIsB ? sideA : sideB;
    const Lanes3& armRow = c.rowIsB ? p.armB : p.armA;
    const Lanes3& armColumn = c.rowIsB ? p.armA : p.armB;
    Lanes angularAngular[3];
    sumCrossProducts(armRow, gamma * armColumn, -gamma * armColumn, angularAngular);
    BodyMatrix::Block& pair = m_matrix.link(c.link);
    for (int k = 0; k < 3; ++k) {
        pair.rows[k].linear -= linearLinear[k];
        pair.rows[k].angular -= column.linearAngular[k];
        pair.rows[3 + k].linear += row.linearAngular[k];
        pair.rows[3 + k].angular -= angularAngular[k];
    }
}

// У точки на поверхности конуса D — образующая g с весом γ · alongWeight и перпендикуляр h к скольжению
// с весом γ · acrossWeight (γ = stiffness). Блоки собираются так же, как у держащей точки.
void ConeSystem::addSloped(const ConePatch& p, const ConePoints& c, const ConeProjectionDerivative& slope) {
    const Lanes pull = c.stiffness * slope.alongWeight;
    const Lanes aside = c.stiffness * slope.acrossWeight;
    const Lanes3 g = toWorld(p, {slope.generatrixNormal, slope.generatrixTangent * slope.directionY,
                                 slope.generatrixTangent * slope.directionZ});
    const Lanes3 h = toWorld(p, {Lanes{}, -slope.directionZ, slope.directionY});
    const Lanes3 pulledG = pull * g;
    const Lanes3 pulledH = aside * h;
    const int massless = int(bodies.size());
    Lanes linearLinear[3];
    sumOuterProducts(pulledG, g, pulledH, h, linearLinear);
    SideBlocks sideA, sideB;
    const auto addSide = [&](int body, const Lanes3& arm, SideBlocks& side) {
        const Lanes3 momentG = cross(arm, g);
        const Lanes3 momentH = cross(arm, h);
        sumOuterProducts(pulledG, momentG, pulledH, momentH, side.linearAngular);
        sumOuterProducts(pull * momentG, momentG, aside * momentH, momentH, side.angularAngular);
        addToDiagonal(m_matrix.diagonal(body), linearLinear, side);
    };
    if (p.a != massless) addSide(p.a, p.armA, sideA);
    if (p.b != massless) addSide(p.b, p.armB, sideB);
    if (p.a == massless || p.b == massless) return;

    const SideBlocks& row = c.rowIsB ? sideB : sideA;
    const SideBlocks& column = c.rowIsB ? sideA : sideB;
    const Lanes3& armRow = c.rowIsB ? p.armB : p.armA;
    const Lanes3& armColumn = c.rowIsB ? p.armA : p.armB;
    Lanes angularAngular[3];
    sumOuterProducts(pull * cross(armRow, g), cross(armColumn, g), aside * cross(armRow, h), cross(armColumn, h),
                     angularAngular);
    BodyMatrix::Block& pair = m_matrix.link(c.link);
    for (int k = 0; k < 3; ++k) {
        pair.rows[k].linear -= linearLinear[k];
        pair.rows[k].angular -= column.linearAngular[k];
        pair.rows[3 + k].linear -= Lanes{row.linearAngular[0][k], row.linearAngular[1][k], row.linearAngular[2][k], 0};
        pair.rows[3 + k].angular -= angularAngular[k];
    }
}

} // namespace kp
