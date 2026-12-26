#include "Sat.hpp"

#include "WideHullAxes.hpp"
#include "memory/StepMemory.hpp"

namespace kp {
namespace sat {
namespace {

using Kind = SeparatingAxis::Kind;

constexpr Real kInfinity = std::numeric_limits<Real>::infinity();

// Дешёвый отсев граней. Дорого в поиске лучшей грани одно: самая глубокая вершина другого тела. Но зазор вдоль нормали не
// больше расстояния от плоскости грани до любой его точки. Точка берётся одна — глубокая вершина для грани, которая
// смотрит на центр другого тела; граням, которые и с ней не дотягивают до зазора той грани, не победить.
class FaceFilter {
public:
    FaceFilter(const TransformedView& of, const TransformedView& other, Real tie) : m_of(of) {
        int guess = 0;
        Real farthest = -kInfinity;
        for (int face = 0; face < of.shape.faceCount; ++face) {
            const Real distance = distanceTo(face, other.centre);
            if (distance > farthest) {
                farthest = distance;
                guess = face;
            }
        }
        m_deepest = other.support(-of.normals[guess]);
        m_least = distanceTo(guess, m_deepest) - 4 * tie;
    }
    bool mayWin(int face) const { return distanceTo(face, m_deepest) >= m_least; }

private:
    Real distanceTo(int face, Vector3 point) const { return m_of.normals[face].dot(point - m_of.pointOnFace(face)); }

    const TransformedView& m_of;
    Vector3 m_deepest;
    Real m_least;
};

// По какую сторону плоскости дуги лежит нормаль normal. Дуга ребра edge соединяет на единичной сфере нормали двух его
// граней.
Real sideOfArc(const TransformedView& of, const HullEdge& edge, Vector3 normal) {
    return normal.dot(of.normals[edge.right].cross(of.normals[edge.left]));
}

// Образуют ли два ребра грань разности Минковского A − B: пересекаются ли на единичной сфере дуга ребра A и дуга ребра B,
// отражённая через центр (отсюда минусы). Концы каждой дуги обязаны лежать по разные стороны плоскости другой, а сами
// дуги — в одном полушарии.
//
// Конец, лежащий на чужой плоскости, — не пересечение: его сторону решало бы округление. Ось такой пары совпадает с
// нормалью грани и уже проверена.
bool formMinkowskiFace(const TransformedView& A, const HullEdge& edgeA, const TransformedView& B,
                       const HullEdge& edgeB) {
    constexpr Real kOnPlane = Real(1e-10); // смешанное произведение единичных нормалей, неотличимое от нуля
    const Real leftOfB = sideOfArc(A, edgeA, -1 * B.normals[edgeB.left]);
    const Real rightOfB = sideOfArc(A, edgeA, -1 * B.normals[edgeB.right]);
    const Real leftOfA = sideOfArc(B, edgeB, A.normals[edgeA.left]);
    const Real rightOfA = sideOfArc(B, edgeB, A.normals[edgeA.right]);

    for (const Real side : {leftOfB, rightOfB, leftOfA, rightOfA})
        if (abs(side) < kOnPlane) return false;
    return leftOfB * rightOfB < 0 && leftOfA * rightOfA < 0 && leftOfB * rightOfA > 0;
}

// Лучшая ось среди граней обоих тел. Закрытая соседней частью грань A уступает наружной грани B с тем же зазором.
AxisScan scanFaces(const TransformedView& A, const TransformedView& B, Real preference, Real tie) {
    const FaceChoice ofA = faceAxis(A, B, tie);
    const FaceChoice ofB = faceAxis(B, A, tie);
    const bool isOnSeam = A.shape.faces[ofA.face].internal && !B.shape.faces[ofB.face].internal;
    const bool takeB = (isOnSeam && ofB.gap >= ofA.maximum - tie) || ofB.gap > ofA.gap + preference;

    const SeparatingAxis face = takeB ? SeparatingAxis{Kind::FaceB, ofB.gap, -B.normals[ofB.face], 0, ofB.face}
                                      : SeparatingAxis{Kind::FaceA, ofA.gap, A.normals[ofA.face], ofA.face, 0};
    return {face, face, std::max(ofA.maximum, ofB.maximum)};
}

// Рёбра тела of, ось которых может дать зазор больше floor. Зазор не больше расстояния от плоскости, проходящей через
// ребро, до любой точки другого тела. Точек две: центр с вписанным шаром радиуса otherRadius вокруг него и deepest —
// самая глубокая вершина вдоль лучшей пока оси.
StepArray<int> edgesAbove(Real floor, const TransformedView& of, Vector3 otherCentre, Real otherRadius,
                          Vector3 deepest) {
    StepArray<int> kept;
    kept.reserve(size_t(of.shape.edgeCount));
    for (int index = 0; index < of.shape.edgeCount; ++index) {
        const HullEdge& edge = of.shape.edges[index];
        const Vector3 left = of.normals[edge.left];
        const Vector3 right = of.normals[edge.right];
        const Vector3 toCentre = otherCentre - of.vertices[edge.tail];
        const Vector3 toDeepest = deepest - of.vertices[edge.tail];
        const Real cosine = left.dot(right);
        if (arcReaches(left.dot(toCentre), right.dot(toCentre), cosine, floor + otherRadius) &&
            arcReaches(left.dot(toDeepest), right.dot(toDeepest), cosine, floor))
            kept.push_back(index);
    }
    return kept;
}

// Дополняет перебор осями пар рёбер. Зазор больше margin разделяет тела: дальше искать незачем.
void scanEdgePairs(AxisScan& scan, const TransformedView& A, const TransformedView& B, Real preference, Real margin) {
    constexpr Real kCullMargin = Real(1e-3); // запас отсева рёбер, доля размера пары
    const Real tie = axisRoundoff(A, B);
    const Real radiusA = innerRadius(A.shape);
    const Real radiusB = innerRadius(B.shape);
    const Real size = (B.centre - A.centre).length() + A.shape.boundingRadius + B.shape.boundingRadius;
    // Отсев верен, только если начала осей лежат внутри своих тел.
    const Real floor = radiusA > 0 && radiusB > 0 ? scan.best.separation - kCullMargin * size - tie : -kInfinity;

    const Vector3 deepestOfA = A.support(scan.best.normal);
    const Vector3 deepestOfB = B.support(-1 * scan.best.normal);
    const StepArray<int> edgesA = edgesAbove(floor, A, B.centre, radiusB, deepestOfB);
    const StepArray<int> edgesB = edgesAbove(floor, B, A.centre, radiusA, deepestOfA);

    for (const int edgeA : edgesA) {
        for (const int edgeB : edgesB) {
            const std::optional<SeparatingAxis> axis = edgePairAxis(A, B, edgeA, edgeB);
            if (!axis) continue;

            scan.largestGap = std::max(scan.largestGap, axis->separation);
            const Real advantage = scan.best.kind == Kind::EdgePair ? tie : preference;
            const bool separates = scan.largestGap > margin;
            if (separates || axis->separation > scan.best.separation + advantage) scan.best = *axis;
            if (separates) return;
        }
    }
}

} // namespace

FaceChoice faceAxis(const TransformedView& of, const TransformedView& other, Real tie) {
    const auto gapAlong = [&](int face) {
        const Vector3 normal = of.normals[face];
        return normal.dot(other.support(-normal) - of.pointOnFace(face));
    };
    const FaceFilter filter(of, other, tie);

    int best = -1;
    Real maximum = -kInfinity;
    Real runnerUp = -kInfinity;
    for (int face = 0; face < of.shape.faceCount; ++face) {
        if (!filter.mayWin(face)) continue;
        const Real gap = gapAlong(face);
        if (gap > maximum) {
            runnerUp = maximum;
            maximum = gap;
            best = face;
        } else {
            runnerUp = std::max(runnerUp, gap);
        }
    }
    if (maximum - runnerUp > tie) return {best, maximum, maximum};

    // Равные в пределах округления: первая наружная грань, а если все закрыты соседями — первая закрытая.
    FaceChoice first{-1, 0, maximum};
    for (int face = 0; face < of.shape.faceCount; ++face) {
        if (!filter.mayWin(face)) continue;
        const Real gap = gapAlong(face);
        if (maximum - gap > tie) continue;
        if (!of.shape.faces[face].internal) return {face, gap, maximum};
        if (first.face < 0) first = {face, gap, maximum};
    }
    return first;
}

std::optional<SeparatingAxis> edgePairAxis(const TransformedView& A, const TransformedView& B, int indexA, int indexB) {
    constexpr Real kParallel = 64 * kEpsilon; // синус угла между рёбрами
    const HullEdge& edgeA = A.shape.edges[indexA];
    const HullEdge& edgeB = B.shape.edges[indexB];
    if (!formMinkowskiFace(A, edgeA, B, edgeB)) return std::nullopt;

    const Vector3 tailA = A.vertices[edgeA.tail];
    const Vector3 tailB = B.vertices[edgeB.tail];
    const Vector3 alongA = A.vertices[edgeA.head] - tailA;
    const Vector3 alongB = B.vertices[edgeB.head] - tailB;
    const Vector3 across = alongA.cross(alongB);
    const Real length = across.length();
    if (length <= kParallel * alongA.length() * alongB.length()) return std::nullopt;

    const bool pointsInward = across.dot(tailA - A.centre) < 0;
    const Vector3 normal = (pointsInward ? -1 / length : 1 / length) * across;
    return SeparatingAxis{Kind::EdgePair, normal.dot(tailB - tailA), normal, indexA, indexB};
}

std::optional<SeparatingAxis> outerFaceAxis(const TransformedView& A, const TransformedView& B) {
    const bool isOnA = A.shape.outerFace >= 0;
    const TransformedView& owner = isOnA ? A : B;
    const TransformedView& other = isOnA ? B : A;
    const int face = owner.shape.outerFace;
    if (face < 0) return std::nullopt;

    const Vector3 normal = owner.normals[face];
    const Real gap = normal.dot(other.support(-1 * normal) - owner.pointOnFace(face));
    return isOnA ? SeparatingAxis{Kind::FaceA, gap, normal, face, 0}
                 : SeparatingAxis{Kind::FaceB, gap, -1 * normal, 0, face};
}

Real innerRadius(const HullView& hull) {
    Real radius = kInfinity;
    for (int face = 0; face < hull.faceCount; ++face) radius = std::min(radius, hull.faces[face].offset);
    return radius;
}

} // namespace sat

AxisScan scanAxes(const TransformedView& A, const TransformedView& B, Real preference, Real distance) {
    constexpr Real kDistanceRoundoff = Real(1e-9); // м: погрешность расстояния, найденного GJK
    AxisScan scan = sat::scanFaces(A, B, preference, sat::axisRoundoff(A, B));
    const bool edgesMayWin = distance + kDistanceRoundoff > scan.face.separation + preference;
    if (edgesMayWin) sat::scanEdgePairs(scan, A, B, preference, sat::kInfinity);
    return scan;
}

SeparatingAxis findEdgeAbove(const TransformedView& A, const TransformedView& B, SeparatingAxis face, Real floor,
                             Real margin, const SeparatingAxisCache* prior) {
    AxisScan scan{face, face, face.separation};
    scan.best.separation = floor;

    // Пара рёбер прошлого кадра чаще всего побеждает и теперь, а её зазор поднимает порог для прочих.
    if (prior && prior->holdsEdges(A.shape.edgeCount, B.shape.edgeCount)) {
        const std::optional<SeparatingAxis> held = sat::edgePairAxis(A, B, prior->featureA, prior->featureB);
        if (held && held->separation > floor) {
            scan.best = *held;
            scan.largestGap = std::max(scan.largestGap, held->separation);
        }
        if (scan.largestGap > margin) return scan.best;
    }
    sat::scanEdgePairs(scan, A, B, 0, margin);
    return scan.best;
}

// Работа идёт в осях тела A, где числа порядка размеров тел; в мир переводится только нормаль.
SeparatingAxis findSeparatingAxis(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                  const Transform& poseB) {
    const TransformedHull A(a);
    const TransformedHull B(b, poseA.relative(poseB));
    SeparatingAxis axis = scanAxes(A.view, B.view, kFacePreference).best;
    axis.normal = poseA.direction(axis.normal);
    return axis;
}

} // namespace kp
