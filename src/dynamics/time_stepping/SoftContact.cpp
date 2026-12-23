#include <math/StepMemory.h>
#include <dynamics/time_stepping/SoftContact.h>

#include <collision/narrowphase/Gjk.h>
#include <math/Complementarity.h>

#include <algorithm>
#include <numeric>
#include <cmath>

namespace kp {
namespace {

constexpr Real kSpeculative = Real(0.02); // м: точки дальше этого на центр трения почти не влияют
constexpr Real kLeastWeight = Real(1e-3);
constexpr Real kEquallyDeep = Real(1e-3); // м: точки, чьи глубины ближе этого, считаются одинаково глубокими
constexpr Real kFlat = Real(0.05);        // наклон площадки (3°), до которого её дальний край ещё держит

// Точка ещё в пути, а не держит: зазор растёт от какой-нибудь другой точки круче плоскости, наклонённой на kFlat. Точки ближе
// nearest (квадрат, м²) — одна: у частей составного тела общие вершины, и их зазоры различаются на округление.
bool isApproaching(const ContactManifold& manifold, int k, Real nearest) {
    for (const ContactPoint& other : manifold.points) {
        const Vector3 apart = manifold.points[size_t(k)].onA - other.onA;
        const Real rise = manifold.points[size_t(k)].separation - other.separation;
        const Vector3 planar = apart - apart.dot(manifold.normal) * manifold.normal;
        if (rise > 0 && rise * rise > kFlat * kFlat * std::max(nearest, planar.lengthSquare())) return true;
    }
    return false;
}

// Четыре точки, которых хватает опоре: самая глубокая, самая далёкая от неё, та, что даёт с ними
// наибольший треугольник, и та, что добавляет наибольшую площадь по другую сторону. Так же отбирают
// точки Box3D, Jolt и ReactPhysics3D. Точка в пути берётся, только когда среди держащих выбрать некого:
// иначе она вытесняет угол опоры.
StepArray<int> fourOf(const ContactManifold& manifold) {
    const auto at = [&](int k) { return manifold.points[size_t(k)].onA; };
    int first = 0;
    for (int k = 1; k < manifold.count; ++k)
        if (manifold.points[size_t(k)].separation < manifold.points[size_t(first)].separation - kEquallyDeep) first = k;
    Real reach = 0;
    for (int k = 0; k < manifold.count; ++k) reach = std::max(reach, (at(k) - at(first)).lengthSquare());
    StepArray<char> approaching(size_t(manifold.count));
    for (int k = 0; k < manifold.count; ++k) approaching[size_t(k)] = isApproaching(manifold, k, kFlat * kFlat * reach);
    // Точка с наибольшей положительной оценкой: сначала среди держащих, затем среди остальных; нет такой — first.
    const auto best = [&](const auto& score) {
        for (const char far : {0, 1}) {
            int chosen = first;
            for (int k = 0; k < manifold.count; ++k)
                if (approaching[size_t(k)] == far && score(k) > (chosen == first ? Real(0) : score(chosen))) chosen = k;
            if (chosen != first) return chosen;
        }
        return first;
    };
    const int second = best([&](int k) { return (at(k) - at(first)).lengthSquare(); });
    const auto area = [&](int k) { return (at(second) - at(first)).cross(at(k) - at(first)).dot(manifold.normal); };
    const int third = best(area), fourth = best([&](int k) { return -area(k); });
    StepArray<int> kept;
    for (int k : {first, second, third, fourth})
        if (std::find(kept.begin(), kept.end(), k) == kept.end()) kept.push_back(k);
    std::sort(kept.begin(), kept.end());
    return kept;
}

// Память площадки на count точек: векторов 4 · count, чисел count² + 3 · count. Площадке до kSmallBlock точек
// её даёт стек вызова, большей — массивы потока: проход по контакту не выделяет память.
struct SmallBlock {
    Vector3 vectors[4 * kSmallBlock];
    Real numbers[kSmallBlock * kSmallBlock + 3 * kSmallBlock];
};
struct LargeBlock {
    std::vector<Vector3> vectors;
    std::vector<Real> numbers;
};
thread_local LargeBlock large;
constexpr std::uint32_t kEdgePair = 0xC0000000u; // номер точки пары рёбер (HullVsHullAlgorithm::clipFaces)

// Средний поворот двух тел: кватернионы складываются в одном полушарии. Нужен только паре рёбер.
Quaternion meanTurn(const Quaternion& p, const Quaternion& q) {
    const Real same = p.w * q.w + p.x * q.x + p.y * q.y + p.z * q.z < 0 ? Real(-1) : Real(1);
    return Quaternion{p.w + same * q.w, p.x + same * q.x, p.y + same * q.y, p.z + same * q.z}.unit();
}

} // namespace

// Рабочая память решения площадки: armA, armB — r × n точек, spinA, spinB — I⁻¹ (r × n), поворот тела от
// единичного импульса в точке; matrix — отклик K, q — свободные члены, scale — доля импульса точки,
// unscaled — неизвестные задачи.
struct BlockWork {
    Vector3 *armA, *armB, *spinA, *spinB;
    Real *matrix, *q, *scale, *unscaled;

    BlockWork(Vector3* vectors, Real* numbers, size_t count)
        : armA(vectors), armB(vectors + count), spinA(vectors + 2 * count), spinB(vectors + 3 * count), matrix(numbers), q(numbers + count * count),
          scale(numbers + count * count + count), unscaled(numbers + count * count + 2 * count) {}
};

SoftContact::SoftContact(const ContactPair& pair, const std::vector<Body>& bodies, const StepArray<SolverBody>& states, const Softness& soft, Span<ContactForces::Entry> known, Real h, bool fourPoints,
                         bool tracked)
    : m_a(pair.a), m_b(pair.b), m_normal(pair.manifold.normal), m_roundA(pair.manifold.roundA), m_roundB(pair.manifold.roundB), m_faceOnB(pair.manifold.faceOnB), m_soft(soft) {
    const Body &bodyA = bodies[size_t(pair.a)], &bodyB = bodies[size_t(pair.b)];
    const SolverBody &a = states[size_t(pair.a)], &b = states[size_t(pair.b)];
    if (tracked && ((m_roundA > 0 && m_roundB > 0) || (m_roundA + m_roundB > 0 && pair.manifold.count == 1))) m_shapes.track(bodyA.part(pair.partA), bodyB.part(pair.partB));
    const Vector3 aside = abs(m_normal.x) < Real(0.57) ? Vector3{1, 0, 0} : Vector3{0, 1, 0};
    m_tangent1 = m_normal.cross(aside), m_tangent1 = (1 / m_tangent1.length()) * m_tangent1, m_tangent2 = m_normal.cross(m_tangent1);
    m_friction.coefficient = sqrt(bodyA.friction * bodyB.friction), m_restitution = std::max(bodyA.restitution, bodyB.restitution);
    const CentreFriction::Carried rubbed = takePoints(pair, bodyA.position, bodyB.position, a, b, known, h, fourPoints);
    m_normal0 = m_normal, m_tangent10 = m_tangent1, m_tangent20 = m_tangent2, m_apart = bodyB.position - bodyA.position;
    m_createdA = {a.moved, a.turned}, m_createdB = {b.moved, b.turned};
    m_edges = m_points.size() == 1 && m_roundA == 0 && m_roundB == 0 && (m_points[0].key.id & kEdgePair) == kEdgePair;
    m_friction.prepare(a, b, frame(), rubbed);
}

// Точки площадки с плечами от центров масс xA и xB, их массы и накопленные импульсы из known (берётся
// последняя запись с номером точки); центр трения — среднее точек с весом по зазору. Возвращает
// накопленный импульс трения пары, мир.
CentreFriction::Carried SoftContact::takePoints(const ContactPair& pair, Vector3 xA, Vector3 xB, const SolverBody& a, const SolverBody& b, Span<ContactForces::Entry> known, Real h, bool fourPoints) {
    const Vector3 n = m_normal;
    Real weights = 0;
    CentreFriction::Carried rubbed;
    StepArray<int> kept(size_t(pair.manifold.count));
    if (fourPoints && pair.manifold.count > 4) kept = fourOf(pair.manifold);
    else std::iota(kept.begin(), kept.end(), 0);
    m_points.reserve(kept.size());
    for (int k : kept) {
        const ContactPoint& contact = pair.manifold.points[size_t(k)];
        Point& p = m_points.emplace_back(); // место под точки взято выше: копия точки (176 байт) не нужна
        p.key = {pair.a, pair.b, contact.id, pair.partA, pair.partB};
        const Vector3 at = Real(0.5) * (contact.onA + contact.onB);
        p.rA = at - xA, p.rB = at - xB;
        p.coreA = p.rA - m_roundA * n, p.coreB = p.rB + m_roundB * n;
        p.base = p.gap = p.found = contact.separation;
        if (m_restitution != 0) {
            const Real response = SolverBody::inverseMassAlong(a, b, p.rA, p.rB, n);
            p.normalMass = response > 0 ? 1 / response : 0;
            p.approach = n.dot(b.v + b.w.cross(p.rB) - a.v - a.w.cross(p.rA));
        }
        size_t last = known.size();
        while (last > 0 && known[last - 1].first.id != contact.id) --last;
        if (last > 0) p.impulse = h * known[last - 1].second.normal, rubbed.rubbed += h * known[last - 1].second.tangent, rubbed.twist += h * known[last - 1].second.twist;
        const Real weight = std::max(kLeastWeight, std::min(Real(1), 2 - contact.separation / kSpeculative));
        m_centreA += weight * p.rA, m_centreB += weight * p.rB, weights += weight;
    }
    m_centreA = (1 / weights) * m_centreA, m_centreB = (1 / weights) * m_centreB;
    m_centreCoreA = m_centreA - m_roundA * n, m_centreCoreB = m_centreB + m_roundB * n;
    for (Point& p : m_points) p.lever = (p.rA - m_centreA).length();
    return rubbed;
}


[[gnu::always_inline]] inline void SoftContact::aim(const BodyMotion& a, const BodyMotion& b, Vector3 apart, const ClosestPoints* found) {
    if (m_roundA > 0 && m_roundB > 0) {
        Vector3 between = apart + b.turned.rotate(m_points[0].coreB) - a.turned.rotate(m_points[0].coreA);
        if (found) between = found->normal;
        if (between.length() > 0) m_normal = (1 / between.length()) * between;
        m_tangent1 = m_tangent10;
    } else {
        const Quaternion turn = m_edges ? meanTurn(a.turned, b.turned) : m_faceOnB ? b.turned : a.turned;
        m_normal = turn.rotate(m_normal0), m_tangent1 = turn.rotate(m_tangent10), m_tangent2 = turn.rotate(m_tangent20);
        if (!found) return;
        m_normal = found->normal;
    }
    m_tangent1 = m_tangent1 - m_tangent1.dot(m_normal) * m_normal, m_tangent1 = (1 / m_tangent1.length()) * m_tangent1, m_tangent2 = m_normal.cross(m_tangent1);
}

void SoftContact::follow(const StepArray<SolverBody>& states) {
    const SolverBody &stateA = states[size_t(m_a)], &stateB = states[size_t(m_b)];
    const BodyMotion a{stateA.moved - m_createdA.moved, stateA.turned * m_createdA.turned.conjugate()}, b{stateB.moved - m_createdB.moved, stateB.turned * m_createdB.turned.conjugate()};
    const Vector3 apart = m_apart + b.moved - a.moved;
    // Нормаль круглого тела — по ближайшим точкам ядер. У шаров это линия центров. У капсулы и
    // цилиндра ближайшая точка ядра уходит вдоль него вместе с соседом: по точкам, закреплённым в
    // телах, нормаль наклонялась, а плечо отставало — шар, скользящий по торцу вращающегося цилиндра
    // со скоростью 4,7 м/с, входил в него на 12 мм. То же у круглого тела на ребре или вершине
    // многогранника, который вращается: нормаль, повёрнутая вместе с ним, уходит на 6–18° за
    // обновление. Поэтому ближайшие точки ищутся заново (GJK, TrackedShapes); у площадки из одной точки
    // по ним ставится и сама точка с её зазором.
    const ClosestPoints closest = m_shapes.tracking() ? m_shapes.closest(a, b, m_apart) : ClosestPoints{};
    const bool found = m_shapes.tracking() && !closest.coresOverlap;
    aim(a, b, apart, found ? &closest : nullptr);
    if (found && m_points.size() == 1) {
        const Vector3 middle = Real(0.5) * (closest.onA + closest.onB);
        m_points[0].rA = m_centreA = middle - a.moved, m_points[0].rB = m_centreB = middle - (m_apart + b.moved);
        m_points[0].gap = closest.distance;
        return;
    }
    // Плечи точек двух тел и расхождение этих точек d. Общая точка приложения — точка тела, которое
    // лежит на грани другого (она и есть место касания); у пары рёбер и у двух круглых тел — посередине.
    const Real toB = shareOfB();
    const auto meet = [&](Vector3 coreA, Vector3 coreB, Vector3& rA, Vector3& rB) __attribute__((always_inline)) { // без вызова на каждую точку
        rA = a.turned.rotate(coreA) + m_roundA * m_normal, rB = b.turned.rotate(coreB) - m_roundB * m_normal;
        const Vector3 d = apart + rB - rA;
        rA += toB * d, rB -= (1 - toB) * d;
        return d;
    };
    meet(m_centreCoreA, m_centreCoreB, m_centreA, m_centreB);
    for (Point& p : m_points) p.gap = meet(p.coreA, p.coreB, p.rA, p.rB).dot(m_normal) + p.base;
}

// Пока контактов меньше kPrefetchFrom, их данные лежат во втором уровне кэша (куча из 64 составных тел — 283 контакта, ~0,5 МБ):
// ждать нечего, а ~30 команд подкачки на контакт на проход стоили там 2–5 % кадра (пирамида из 1 015 кубов, 10 МБ, их выигрывает).
// Проверка числа контактов — во встраиваемом prefetch (заголовок): вызов ради возврата стоил на каждый контакт каждого прохода.
void SoftContact::fetchAhead(const StepArray<SoftContact>& contacts, const StepArray<SolverBody>& states, size_t near, size_t far) {
    constexpr size_t kLine = 64;
    const auto fetch = [](const void* memory, size_t bytes) {
        for (size_t offset = 0; offset < bytes; offset += kLine) __builtin_prefetch(static_cast<const char*>(memory) + offset);
    };
    if (far < contacts.size()) fetch(&contacts[far], sizeof(SoftContact));
    if (near >= contacts.size()) return;
    const SoftContact& next = contacts[near];
    fetch(next.m_points.data(), next.m_points.size() * sizeof(Point));
    fetch(&states[size_t(next.m_a)], sizeof(SolverBody)), fetch(&states[size_t(next.m_b)], sizeof(SolverBody));
}

void SoftContact::warmStart(StepArray<SolverBody>& states) const {
    if (idle()) return;
    SolverBody &a = states[size_t(m_a)], &b = states[size_t(m_b)];
    for (const Point& p : m_points) SolverBody::push(a, b, p.rA, p.rB, p.impulse * m_normal);
    m_friction.warmStart(a, b, frame());
}

// K — отклик нынешних тел: у вытянутого тела тензор инерции в мире меняется за кадр, и точное
// решение по K начала кадра раскачивало цепь брусков до 10⁵ м/с.
void SoftContact::respond(const SolverBody& a, const SolverBody& b, const BlockWork& w) const {
    const size_t count = m_points.size();
    std::fill(w.scale, w.scale + count, Real(1));
    for (size_t i = 0; i < count; ++i) {
        w.armA[i] = m_points[i].rA.cross(m_normal), w.armB[i] = m_points[i].rB.cross(m_normal);
        w.spinA[i] = a.spinFrom(w.armA[i]), w.spinB[i] = b.spinFrom(w.armB[i]);
    }
    for (size_t i = 0; i < count; ++i)
        for (size_t j = 0; j <= i; ++j)
            w.matrix[i * count + j] = w.matrix[j * count + i] = a.inverseMass + b.inverseMass + w.armA[i].dot(w.spinA[j]) + w.armB[i].dot(w.spinB[j]);
}

// Свободный член точки без вклада импульсов площадки: n · (v_b − v_a) + ω_b · (r_b × n) − ω_a · (r_a × n) + цель сближения
// (n · (ω × r) = ω · (r × n)); scale — доля импульса точки: massScale у вошедшей при withBias, иначе не меняется.
Real SoftContact::freeSpeed(const Point& p, const SolverBody& a, const SolverBody& b, bool withBias, Real h, Real pushSpeed, Real& scale) const {
    Real bias = 0;
    if (p.gap > 0) bias = p.gap / h; // до касания ещё далеко: сближаться можно не быстрее gap / h
    else if (withBias) scale = m_soft.massScale, bias = std::max(m_soft.massScale * m_soft.biasRate * p.gap, -pushSpeed) / m_soft.massScale;
    return m_normal.dot(b.v - a.v) + b.w.dot(p.rB.cross(m_normal)) - a.w.dot(p.rA.cross(m_normal)) + bias;
}

void SoftContact::solveNormals(StepArray<SolverBody>& states, bool withBias, Real h, Real pushSpeed) {
    SolverBody &a = states[size_t(m_a)], &b = states[size_t(m_b)];
    // Площадка без импульсов, чьи точки не сближаются быстрее, чем позволяет зазор: решение — нули, матрицу отклика строить незачем.
    Real unchanged = 1;
    if (std::all_of(m_points.begin(), m_points.end(), [&](const Point& p) { return p.impulse == 0 && freeSpeed(p, a, b, withBias, h, pushSpeed, unchanged) >= 0; })) return;
    const Vector3 n = m_normal;
    const size_t count = m_points.size();
    SmallBlock small;
    if (count > kSmallBlock) large.vectors.resize(4 * count), large.numbers.resize(count * count + 3 * count);
    const BlockWork w = count > kSmallBlock ? BlockWork(large.vectors.data(), large.numbers.data(), count) : BlockWork(small.vectors, small.numbers, count);
    respond(a, b, w);
    for (size_t i = 0; i < count; ++i) {
        w.q[i] = freeSpeed(m_points[i], a, b, withBias, h, pushSpeed, w.scale[i]);
        for (size_t j = 0; j < count; ++j) w.q[i] -= w.matrix[i * count + j] * m_points[j].impulse;
    }
    // Проксимальная поправка: у площадки с лишними опорами одно равновесие держат многие наборы сил,
    // и точное решение выбирало набор заново каждый проход — пирамида дрожала, цепь взрывалась.
    // Штраф ε Kᵢᵢ (μᵢ − μᵢ прошл)² делает ответ единственным и ближайшим к прошлому.
    // ε = 0,3 — по замеру ε ∈ {0,1; 0,3; 1; 3}: меньше — сдвиг пирамиды 1 мм, больше — куб 100:1 не
    // успокаивается (ε = 1) и возвращается дрожь (ε = 3: сотни разворотов скорости).
    // У одной точки равносильных наборов нет, и поправка только замедляла бы сходимость (шар в
    // ведре не успокаивался): с одной точкой это в точности ответ Box3D.
    constexpr Real kProximal = Real(0.3);
    const Real proximal = count > 1 ? kProximal : 0;
    for (size_t i = 0; i < count; ++i) {
        const Real pull = proximal * w.matrix[i * count + i];
        w.unscaled[i] = m_points[i].impulse / w.scale[i]; // прошлый ответ — тёплый старт набора давящих точек
        w.matrix[i * count + i] += pull, w.q[i] -= pull * w.unscaled[i];
    }
    solveComplementarity(w.matrix, w.q, w.unscaled, count);
    for (size_t i = 0; i < count; ++i) {
        Point& p = m_points[i];
        const Real next = w.scale[i] * w.unscaled[i], change = next - p.impulse;
        if (a.inverseMass != 0) a.v -= (a.inverseMass * change) * n, a.w -= change * w.spinA[i]; // в неподвижное тело не пишут:
        if (b.inverseMass != 0) b.v += (b.inverseMass * change) * n, b.w += change * w.spinB[i]; // оно общее у контактов разных потоков
        p.impulse = next;
    }
}

void SoftContact::setNormalImpulse(StepArray<SolverBody>& states, size_t k, Real impulse) {
    Point& p = m_points[k];
    SolverBody::push(states[size_t(m_a)], states[size_t(m_b)], p.rA, p.rB, (impulse - p.impulse) * m_normal);
    p.impulse = impulse;
}

void SoftContact::matchTrial(const StepArray<SolverBody>& states, Real h) {
    const SolverBody &a = states[size_t(m_a)], &b = states[size_t(m_b)];
    for (Point& p : m_points) {
        const Real curved = p.found - (p.gap + h * m_normal.dot(b.v + b.w.cross(p.rB) - a.v - a.w.cross(p.rA)));
        p.base += curved, p.gap += curved;
    }
}

void SoftContact::solveFriction(StepArray<SolverBody>& states, Real h, Real rollingArm) {
    if (idle()) return;
    Real load = 0, leverLoad = 0;
    for (const Point& p : m_points) load += p.impulse, leverLoad += p.lever * p.impulse;
    SolverBody &a = states[size_t(m_a)], &b = states[size_t(m_b)];
    CentreFriction::Frame at = frame();
    at.ahead = touch().slipChange(a, b, h / 2);
    m_friction.solve(a, b, at, load, leverLoad, rollingArm);
}

// Удар становится свершившимся изменением скоростей: накопленный импульс точки обнуляется, иначе
// следующее решение нормалей (оно ищет полный импульс точки) сняло бы отскок как лишний.
// Зазор не проверяется, как у Box3D: упреждающая точка останавливает быстрое тело до касания, и отскок нужен уже ей.
void SoftContact::bounce(StepArray<SolverBody>& states, Real bounceSpeed) {
    if (m_restitution == 0) return;
    SolverBody &a = states[size_t(m_a)], &b = states[size_t(m_b)];
    for (Point& p : m_points) {
        if (p.approach > -bounceSpeed || p.impulse <= 0) continue;
        const Real speed = m_normal.dot(b.v + b.w.cross(p.rB) - a.v - a.w.cross(p.rA));
        const Real next = std::max(p.impulse - p.normalMass * (speed + m_restitution * p.approach), Real(0));
        SolverBody::push(a, b, p.rA, p.rB, (next - p.impulse) * m_normal);
        p.impulse = 0, p.approach = 0;
    }
}

void SoftContact::remember(ContactForces& memory, Real h) const {
    const Real share = 1 / (h * Real(m_points.size()));
    const CentreFriction::Carried kept = m_friction.carried(frame());
    for (const Point& p : m_points) memory[p.key] = {p.impulse / h, share * kept.rubbed, share * kept.twist};
}

} // namespace kp
