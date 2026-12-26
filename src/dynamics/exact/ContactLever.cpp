#include "ContactLever.hpp"

#include "collision/narrowphase/ClosestPoints.hpp"

#include <algorithm>

namespace kp {
namespace {

// Зазор в конце отрезка, до которого контакт считается непрерывным, — доля пути
// точки касания: сила постоянна, и быстро катящееся тело чуть отходит от опоры.
constexpr Real kLiftedAway = Real(0.02);

// Точка в начале отрезка на двух поверхностях и сила на тело b в ней
struct Applied {
    Vector3 onA, onB, push;
};

bool cornerAt(const Body& body, Vector3 point) {
    const Vector3 local = body.shapePose().localPoint(point);
    const auto& vertices = body.shape->hull()->vertices();
    return std::any_of(vertices.begin(), vertices.end(),
                       [&](const Vector3& v) { return (v - local).length() <= kContactDistance; });
}

// Чья вершина точка площадки: 1 — тела b, 0 — тела a, 1/2 — обоих или пересечение рёбер. Чья грань
// опорная, не важно: у двух лежащих друг на друге граней её выбирает порядок тел, и сила ехала за
// столом, а не за кубом на нём. Угла у круглого торца нет: точка его, если не вершина другого тела.
Real cornerShare(const Body& a, const Body& b, Vector3 onA, Vector3 onB) {
    const bool sharpA = a.shape->hull();
    const bool sharpB = b.shape->hull();
    const bool ofA = sharpA ? cornerAt(a, onA) : !cornerAt(b, onB);
    const bool ofB = sharpB ? cornerAt(b, onB) : !cornerAt(a, onA);
    return ofA == ofB ? Real(0.5) : ofB ? Real(1) : Real(0);
}

struct Drift {
    const std::vector<Body>& bodies;
    const StepArray<Transform>& start;

    Vector3 ofCentre(int i) const { return bodies[i].position - start[i].position; }

    // Сдвиг точки p, взятой в начале отрезка, вместе с телом i.
    Vector3 with(int i, Vector3 p) const { return bodies[i].pose().point(start[i].localPoint(p)) - p; }

    // Точку касания несут ядра тел: доля share у тела b. Ядро круглого тела — точка его оси, у многогранника
    // — сама вершина; поверхность стоит от ядра на радиус вдоль нормали, повернувшейся за отрезок на turned.
    Vector3 borne(const ContactPair& pair, const Applied& force, Real share, Vector3 turned) const {
        const ContactManifold& m = pair.manifold;
        return (1 - share) * (with(pair.a, force.onA - m.roundA * m.normal) + m.roundA * turned) +
               share * (with(pair.b, force.onB + m.roundB * m.normal) - m.roundB * turned);
    }

    // Сдвиг точки касания; alone — пара держится на ней одной. normal — нормаль пары в конце отрезка.
    Vector3 of(const ContactPair& pair, const Applied& force, bool alone, Vector3& normal) const {
        const ContactManifold& m = pair.manifold;
        const Body a = bodies[pair.a].part(pair.partA);
        const Body b = bodies[pair.b].part(pair.partB);
        // Вершина многогранника на грани: плечо не поворачивается, как и сама сила. С повёрнутым плечом куб
        // точнее шёл к мелкому шагу, но, перекатываясь на грань, получал от опоры до 0,06 Дж за кадр.
        if (m.onFace && (m.faceOnB ? a : b).shape->hull()) {
            // позы a и b — конца отрезка
            const Real onB = cornerShare(a, b, force.onA + with(pair.a, force.onA),
                                         force.onB + with(pair.b, force.onB));
            return (1 - onB) * ofCentre(pair.a) + onB * ofCentre(pair.b);
        }
        // На грани точку несёт лежащее тело; две скруглённые поверхности
        // катятся, деля сдвиг обратно радиусам; у пары рёбер — поровну.
        const Real rounding = m.roundA + m.roundB;
        const Real share = m.onFace ? (m.faceOnB ? Real(0) : Real(1)) : rounding > 0 ? m.roundA / rounding : Real(0.5);
        const ClosestPoints now = closestPoints(*a.shape, a.shapePose(), *b.shape, b.shapePose());
        if (now.coresOverlap) return borne(pair, force, share, {});
        const Vector3 moved = Real(0.5) * (now.onA + now.onB - force.onA - force.onB);
        const bool touching = now.distance <= std::max(kContactDistance, kLiftedAway * moved.length());
        if (touching && normalIsSmooth(m, a, b)) normal = now.normal;
        if (!alone) return borne(pair, force, share, normal - m.normal);
        if (touching) return moved;
        // Касание потеряно посреди отрезка. От ребра или вершины точка уходит с круглым
        // телом: оставленная на ребре, сила толкала бы улетающее тело и дальше.
        const bool leavesEdge = !m.onFace && (m.roundA == 0) != (m.roundB == 0);
        return borne(pair, force, leavesEdge ? (m.roundB > 0 ? Real(1) : Real(0)) : share, {});
    }
};

// На сколько вектор v меняет поворот, переводящий единичный from в to: n × v + (n·v / (1 + c)) n − (1 − c) v,
// n = from × to, c = from · to. Записан разностью: у неподвижной нормали он ноль точно, а не с округлением.
Vector3 turnOf(Vector3 v, Vector3 from, Vector3 to) {
    const Vector3 axis = from.cross(to);
    const Real cosine = from.dot(to);
    const Real square = axis.lengthSquare();
    return cosine > 0 ? axis.cross(v) + (axis.dot(v) / (1 + cosine)) * axis - (square / (1 + cosine)) * v : Vector3{};
}

// Скругление, м, мельче которого место острое: за кадр в 1/60 с
// опора прямо сдвигает точку на g h² / 2 = 1,4 мм.
constexpr Real kSharp = Real(1e-3);

// Есть ли у тела в точке point гладкая поверхность: скругление или бок цилиндра.
bool smoothAt(const Body& body, Vector3 point) {
    const ShapeData data = body.shape->data();
    return data.radius > kSharp || (data.kind == ShapeKind::Cylinder &&
                                    abs(body.shapePose().localPoint(point).y) < data.halfLength - kContactDistance);
}

} // namespace

bool normalIsSmooth(const ContactManifold& manifold, const Body& a, const Body& b) {
    return manifold.onFace || smoothAt(a, manifold.points[0].onA) || smoothAt(b, manifold.points[0].onB);
}

StepArray<Rate> leverRates(const std::vector<Body>& bodies, const StepArray<Transform>& start,
                           const std::vector<ContactPair>& pairs, const ContactForces& forces) {
    const Drift drift{bodies, start};
    StepArray<Rate> rates(bodies.size());
    for (const ContactPair& pair : pairs) {
        SmallVector<Applied, 8> acting;
        int pushing = 0; // точек с нормальной силой: дальний конец линии касания в площадке есть, а силы в нём нет
        for (const ContactPoint& point : pair.manifold.points) {
            const auto found = forces.find({pair.a, pair.b, point.id, pair.partA, pair.partB});
            if (found == forces.end()) continue;
            acting.push_back(
                {point.onA, point.onB, found->second.normal * pair.manifold.normal + found->second.tangent});
            pushing += found->second.normal > 0;
        }
        for (const Applied& force : acting) {
            Vector3 normal = pair.manifold.normal;
            const Vector3 carried = drift.of(pair, force, pushing == 1, normal);
            const Vector3 turned = turnOf(force.push, pair.manifold.normal, normal);
            const Vector3 point = Real(0.5) * (force.onA + force.onB) + carried;
            const auto add = [&](int i, Real sign) {
                Rate& rate = rates[i];
                rate.force += sign * turned;
                rate.torque += sign * ((carried - drift.ofCentre(i)).cross(force.push) +
                                       (point - bodies[i].position).cross(turned));
            };
            add(pair.a, -1);
            add(pair.b, 1);
        }
    }
    return rates;
}

} // namespace kp
