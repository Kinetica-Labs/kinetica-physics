// Касание двух брусков a и b: на входе их части в позе начала кадра, на выходе нормаль и до четырёх точек.
//   1. Зазор вдоль шести осей граней: вдоль какой-нибудь он больше нужного — тела разведены.
//   2. Грань с наибольшим зазором опорная. Обращённая к ней грань другого бруска обрезается по её контуру, и углы
//      обрезки с их зазорами — точки площадки.
//   3. Если ось пары рёбер разводит тела заметно лучше, касание — одна точка на двух рёбрах.
//   4. Если обрезка пуста, а бруски вошли друг в друга, точка — самая глубокая вершина.
// Вершина бруска нумеруется тремя битами (x, y, z); единица — положительная сторона по этой оси.

#include "BoxPatch.hpp"
#include "ReducePatch.hpp"
#include "collision/narrowphase/HullClip.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Вершины граней бруска в порядке −x, +x, −y, +y, −z, +z; обход — как у ConvexHull::box.
constexpr int kFaceLoops[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}};
// Номер ребра, которое идёт от вершины вдоль оси (порядок рёбер ConvexHull). Ребро начинается в вершине с меньшим
// номером, поэтому там, где в номере вершины бит оси равен единице, стоит −1.
constexpr int kEdgeNumber[8][3] = {{0, 1, 2},  {-1, 3, 4},   {5, -1, 6},   {-1, -1, 7},
                                   {8, 9, -1}, {-1, 10, -1}, {11, -1, -1}, {-1, -1, -1}};

// Метка номера черты у касания парой рёбер, как в общем поиске (HullVsHullAlgorithm).
constexpr std::uint32_t kEdgePair = 0xc0000000u;
// Рёбра выбираются, если их зазор больше зазора обрезки больше чем на это, м (B3_LINEAR_SLOP у Box3D).
constexpr Real kEdgePreference = Real(0.005);
// Рёбра параллельны, если sin² угла между ними не больше этого.
constexpr Real kParallel = Real(1e-12);
// Два зазора равны, если различаются меньше чем на kRoundoffUnits · kEpsilon · размер пары. Размер пары — сумма
// радиусов охватывающих шаров и расстояния между центрами.
constexpr Real kRoundoffUnits = 64;
// Доля полуширины опорной грани: вершина, вылезшая за боковую плоскость меньше чем на неё, лежит на плоскости и не
// режется. У ровно стоящих кубов углы совпадают, и от округления точки менялись бы каждый кадр.
constexpr Real kOnEdge = Real(1e-6);

Real component(Vector3 v, int k) {
    if (k == 0) return v.x;
    return k == 1 ? v.y : v.z;
}

// Два бруска в осях друг друга: косинусы между осями и сдвиг центров. Считается один раз на пару.
struct RelativePose {
    Real cosine[3][3];       // [ось A][ось B]
    Real absCosine[3][3];    // его модуль
    Real offsetInA[3];       // от центра A к центру B вдоль осей A, м
    Real offsetInB[3];       // от центра B к центру A вдоль осей B, м
    Real halfA[3], halfB[3]; // полуразмеры брусков, м

    RelativePose(const PlacedPart& a, const PlacedPart& b) {
        const Vector3 shift = b.centre - a.centre;
        for (int i = 0; i < 3; ++i) {
            halfA[i] = component(a.halfExtents, i);
            halfB[i] = component(b.halfExtents, i);
            offsetInA[i] = a.axes[i].dot(shift);
            offsetInB[i] = -b.axes[i].dot(shift);
            for (int j = 0; j < 3; ++j) {
                cosine[i][j] = a.axes[i].dot(b.axes[j]);
                absCosine[i][j] = abs(cosine[i][j]);
            }
        }
    }

    // Докуда A достаёт от своего центра вдоль оси j бруска B, м; reachB — B вдоль оси i бруска A.
    Real reachA(int j) const {
        return absCosine[0][j] * halfA[0] + absCosine[1][j] * halfA[1] + absCosine[2][j] * halfA[2];
    }
    Real reachB(int i) const {
        return absCosine[i][0] * halfB[0] + absCosine[i][1] * halfB[1] + absCosine[i][2] * halfB[2];
    }
};

// Ось грани бруска: gap — зазор до другого бруска вдоль неё, sign — на какой стороне оси грань, обращённая к нему.
struct FaceAxis {
    int axis = 0;
    Real gap = 0;  // м
    Real sign = 1; // +1 — положительная сторона оси, −1 — отрицательная
};

// Бит оси k — касание вдоль неё идёт по закрытой грани (PlacedPart::sealed): либо по собственной грани бруска,
// обращённой к другому, либо по грани другого, в которую она упирается. cosine(k, j) — косинус оси k этого бруска и
// оси j другого; грань другого, в которую упирается ось k, — как в Clip: у ближайшей по направлению оси, на стороне
// против неё.
template<class Cosine>
unsigned closedAxes(const PlacedPart& box, const PlacedPart& other, const Real (&offset)[3], Real roundoff,
                    const Cosine& cosine) {
    unsigned closed = 0;
    for (int k = 0; k < 3; ++k) {
        const Real side = 2 * offset[k] > roundoff ? Real(1) : Real(-1);
        int facing = 0;
        for (int j = 1; j < 3; ++j)
            if (abs(cosine(k, j)) > abs(cosine(k, facing))) facing = j;
        const bool isOnSealedFace = box.isSealed(k, side > 0) || other.isSealed(facing, side * cosine(k, facing) < 0);
        closed |= unsigned(isOnSealedFace) << k;
    }
    return closed;
}

// Ось с наибольшим зазором gaps[k] среди не закрытых. Оси, у которых зазор различается меньше чем на roundoff, равны:
// берётся с меньшим номером, и выбор не прыгает от округления. offset — сдвиг центра другого бруска вдоль осей этого;
// при почти нулевом сдвиге грань берётся на отрицательной стороне. Все три закрыты — номер оси отрицателен.
FaceAxis pickFace(const Real (&gaps)[3], const Real (&offset)[3], Real roundoff, unsigned closed) {
    Real largest = -std::numeric_limits<Real>::infinity();
    for (int k = 0; k < 3; ++k)
        if (!(closed >> k & 1)) largest = std::max(largest, gaps[k]);
    int k = 0;
    while (k < 3 && ((closed >> k & 1) || largest - gaps[k] > roundoff)) ++k;
    if (k == 3) return {-1, largest, Real(1)};
    return {k, gaps[k], 2 * offset[k] > roundoff ? Real(1) : Real(-1)};
}

// Оси бруска относительно другого: separating — с наибольшим зазором из всех трёх (разведены вдоль неё — касания нет),
// open — с наибольшим зазором среди тех, что не упираются в закрытую соседом грань: опорная грань берётся только из
// них, потому что закрытая грань внутри неподвижного пола, а не поверхность.
struct FaceAxes {
    FaceAxis separating, open;
};

template<class GapAlong, class Cosine>
FaceAxes bestFace(const PlacedPart& box, const PlacedPart& other, const Real (&offset)[3], Real roundoff,
                  const GapAlong& gapAlong, const Cosine& cosine) {
    Real gaps[3];
    for (int k = 0; k < 3; ++k) gaps[k] = gapAlong(k);
    const FaceAxis separating = pickFace(gaps, offset, roundoff, 0);
    if ((box.sealed | other.sealed) == 0) return {separating, separating};
    return {separating, pickFace(gaps, offset, roundoff, closedAxes(box, other, offset, roundoff, cosine))};
}

// Ось пары рёбер: ребро A вдоль оси axisA и ребро B вдоль оси axisB; normal — единичная, от A к B.
struct EdgeAxis {
    int axisA = -1, axisB = -1;
    Real gap = 0; // м
    Vector3 normal;
};

// Ребро бруска box вдоль оси edgeAxis, лежащее на стороне direction, примыкает к закрытой грани: на сплошном полу
// такого ребра нет, оно — шов.
bool touchesSealedFace(const PlacedPart& box, int edgeAxis, Vector3 direction) {
    for (int step = 1; step <= 2; ++step) {
        const int k = (edgeAxis + step) % 3;
        if (box.isSealed(k, box.axes[k].dot(direction) > 0)) return true;
    }
    return false;
}

// Ось пары рёбер (ребро A вдоль оси i, ребро B вдоль оси j; offsetAlong — знак сдвига вдоль неё) идёт по шву.
bool isSeam(const PlacedPart& a, const PlacedPart& b, int i, int j, Real offsetAlong) {
    if ((a.sealed | b.sealed) == 0) return false;
    const Vector3 normal = (offsetAlong < 0 ? Real(-1) : Real(1)) * a.axes[i].cross(b.axes[j]);
    return touchesSealedFace(a, i, normal) || touchesSealedFace(b, j, -normal);
}

// Лучшая ось из девяти. Рёбра вдоль осей i и j дают ось a_i × b_j длиной sine = sin угла между рёбрами, и зазор
// вдоль неё —
//   gap = (|offset · (a_i × b_j)| − reach) / sine,
// где offset — сдвиг центров, а reach — сумма проекций обоих брусков на эту ось. Нужен зазор больше bound;
// ось, лучшая прежней меньше чем на roundoff, её не заменяет. Если такой нет, axisA отрицательна.
EdgeAxis bestEdges(const RelativePose& pose, const PlacedPart& a, const PlacedPart& b, Real bound, Real roundoff) {
    EdgeAxis best;
    best.gap = bound;
    Real bestSine = 1, bestSide = 1;
    for (int i = 0; i < 3; ++i) {
        const int i1 = (i + 1) % 3; // две другие оси бруска A, по кругу
        const int i2 = (i + 2) % 3;
        for (int j = 0; j < 3; ++j) {
            const Real sineSquare = 1 - pose.cosine[i][j] * pose.cosine[i][j];
            if (sineSquare <= kParallel) continue;

            const int j1 = (j + 1) % 3;
            const int j2 = (j + 2) % 3;
            const Real offsetAlong = pose.offsetInA[i2] * pose.cosine[i1][j] - pose.offsetInA[i1] * pose.cosine[i2][j];
            const Real reach = pose.halfA[i1] * pose.absCosine[i2][j] + pose.halfA[i2] * pose.absCosine[i1][j] +
                               pose.halfB[j1] * pose.absCosine[i][j2] + pose.halfB[j2] * pose.absCosine[i][j1];
            const Real sine = sqrt(sineSquare);
            const Real gap = (abs(offsetAlong) - reach) / sine;
            if (gap > best.gap + (best.axisA < 0 ? Real(0) : roundoff) && !isSeam(a, b, i, j, offsetAlong)) {
                best.axisA = i;
                best.axisB = j;
                best.gap = gap;
                bestSine = sine;
                bestSide = offsetAlong < 0 ? Real(-1) : Real(1);
            }
        }
    }
    if (best.axisA >= 0) best.normal = (bestSide / bestSine) * a.axes[best.axisA].cross(b.axes[best.axisB]);
    return best;
}

// Вершина бруска, самая дальняя вдоль direction, и её смещение offset от центра бруска, оси мира. Ось skip не
// в счёт: по ней берётся конец с меньшим номером, то есть начало ребра вдоль этой оси.
int farthestVertex(const PlacedPart& box, Vector3 direction, int skip, Vector3& offset) {
    int vertex = 0;
    offset = {};
    for (int k = 0; k < 3; ++k) {
        const bool isPositive = k != skip && box.axes[k].dot(direction) > 0;
        vertex |= isPositive << k;
        offset += (isPositive ? component(box.halfExtents, k) : -component(box.halfExtents, k)) * box.axes[k];
    }
    return vertex;
}

// Касание рёбрами: одна точка посередине между ближайшими местами рёбер. Ложь — эти места лежат за концами рёбер.
bool touchEdges(const PlacedPart& a, const PlacedPart& b, const EdgeAxis& axis, Contact& to) {
    // Начала рёбер (их концы с меньшим номером вершины) от центра A, оси мира.
    Vector3 startA, startB;
    const int vertexA = farthestVertex(a, axis.normal, axis.axisA, startA);
    const int vertexB = farthestVertex(b, -axis.normal, axis.axisB, startB);
    startB += b.centre - a.centre;

    Vector3 onA, onB;
    const Vector3 edgeA = 2 * component(a.halfExtents, axis.axisA) * a.axes[axis.axisA];
    const Vector3 edgeB = 2 * component(b.halfExtents, axis.axisB) * b.axes[axis.axisB];
    if (!clip::closestWithinEdges(startA, edgeA, startB, edgeB, onA, onB)) return false;

    const std::uint32_t edgeNumberA = kEdgeNumber[vertexA][axis.axisA];
    const std::uint32_t edgeNumberB = kEdgeNumber[vertexB][axis.axisB];
    to.normal = toFloat(axis.normal);
    // Номер черты: метка пары рёбер, выше двенадцатого бита — номер ребра A, ниже — ребра B.
    addPoint(to, a, b, Real(0.5) * (onA + onB), axis.normal.dot(onB - onA),
             kEdgePair | edgeNumberA << 12 | edgeNumberB);
    return true;
}

// Угол многоугольника касания: место в осях опорного бруска от его центра, м; номер черты; вершина другого бруска,
// на которой он лежит. У нового угла на разрезе вершина — тот конец ребра, что остался снаружи: по паре таких
// вершин следующий разрез узнаёт, на каком ребре лежит угол.
struct Corner {
    Real position[3];
    std::uint32_t id;
    int vertex;
};

// Многоугольник касания. Опорная грань — грань одного бруска, обращённая к другому. У другого бруска берётся
// грань, обращённая к ней сильнее всех, и обрезается четырьмя боковыми плоскостями опорной (Сазерленд — Ходжман,
// как clip::halfPlane): вылезшее отброшено, а ребро, пересёкшее плоскость, получает новый угол на ней. Всё
// считается в осях опорного бруска от его центра; боковые плоскости — position[m] = ±half[m].
class Clip {
public:
    // face — опорная грань; half, other — полуразмеры опорного и другого брусков; offset — центр другого от центра
    // опорного; всё в осях опорного. cosine(m, j) — косинус оси m опорного бруска и оси j другого.
    template<class Cosine> Clip(const FaceAxis& face, const Real (&half)[3], const Real (&other)[3],
                                const Real (&offset)[3], const Cosine& cosine)
        : m_axis(face.axis), m_sign(face.sign), m_half(half) {
        // Четыре угла грани другого бруска, обращённой к опорной: её ось ближе всех к нормали опорной грани.
        int facing = 0;
        for (int j = 1; j < 3; ++j)
            if (abs(cosine(m_axis, j)) > abs(cosine(m_axis, facing))) facing = j;

        // Обращена та сторона оси, чья наружная нормаль направлена против нормали опорной грани.
        const bool isPositiveSide = m_sign * cosine(m_axis, facing) < 0;
        for (int k = 0; k < 4; ++k) {
            Corner& corner = m_points[0][k];
            corner.vertex = kFaceLoops[2 * facing + isPositiveSide][k];
            corner.id = clip::vertexId(corner.vertex);
            for (int m = 0; m < 3; ++m) {
                corner.position[m] = offset[m];
                for (int j = 0; j < 3; ++j)
                    corner.position[m] += (corner.vertex >> j & 1 ? other[j] : -other[j]) * cosine(m, j);
            }
        }

        // У соседних вершин контура опорной грани совпадают два бита: ось самой грани и ось боковой плоскости,
        // где лежит их ребро. Единица в этом бите — положительная сторона.
        const int (&loop)[4] = kFaceLoops[2 * m_axis + (m_sign > 0)];
        for (int k = 0; k < 4 && m_count > 0; ++k) {
            const int sharedBit = ~(loop[k] ^ loop[(k + 1) % 4]) & 7 & ~(1 << m_axis);
            const int sideAxis = sharedBit >> 1; // бит оси → её номер
            cutBySide(k, sideAxis, loop[k] & sharedBit ? Real(1) : Real(-1));
        }
    }

    int count() const { return m_count; }
    const Corner& operator[](int i) const { return m_points[m_current][i]; }
    // Высота угла над опорной гранью, м; меньше нуля — угол под ней.
    Real gap(const Corner& corner) const { return m_sign * corner.position[m_axis] - m_half[m_axis]; }

    // Высота самого низкого угла над опорной гранью, м.
    Real lowestGap() const {
        Real lowest = std::numeric_limits<Real>::infinity();
        for (int i = 0; i < m_count; ++i) lowest = std::min(lowest, gap((*this)[i]));
        return lowest;
    }

private:
    // Отсекает всё дальше плоскости sign · position[axis] = half[axis]. edge — номер ребра контура, он входит в
    // номер черты нового угла.
    void cutBySide(int edge, int axis, Real sign) {
        const Corner* from = m_points[m_current];
        Real outside[8], farthestOut = 0; // выход за плоскость, м; нуль — никто не вышел
        for (int i = 0; i < m_count; ++i) {
            outside[i] = sign * from[i].position[axis] - (1 + kOnEdge) * m_half[axis];
            farthestOut = std::max(farthestOut, outside[i]);
        }
        if (farthestOut <= 0) return;

        Corner* to = m_points[1 - m_current];
        int kept = 0;
        for (int i = 0; i < m_count; ++i) {
            const int next = i + 1 == m_count ? 0 : i + 1;
            if (outside[i] <= 0) to[kept++] = from[i];
            const bool crosses = (outside[i] < 0 && outside[next] > 0) || (outside[i] > 0 && outside[next] < 0);
            if (!crosses) continue;

            const Real t = outside[i] / (outside[i] - outside[next]);
            Corner& added = to[kept++];
            for (int m = 0; m < 3; ++m)
                added.position[m] = from[i].position[m] + t * (from[next].position[m] - from[i].position[m]);
            added.position[axis] = sign * m_half[axis];
            added.id = clip::crossingId(edge, from[i].vertex, from[next].vertex);
            added.vertex = outside[i] < 0 ? from[next].vertex : from[i].vertex;
        }
        m_count = kept;
        m_current = 1 - m_current;
    }

    int m_axis, m_count = 4, m_current = 0; // m_current — в каком из двух буферов лежит готовый многоугольник
    Real m_sign;
    const Real (&m_half)[3];
    Corner m_points[2][8]; // два буфера: четыре угла и по одному новому на каждый из четырёх разрезов
};

// Грань, по которой касаются: брусок own — опорный, у другого, other, обрезается грань, обращённая к ней.
struct ReferenceFace {
    FaceAxis face;
    bool onB = false; // опорный брусок — B
    const PlacedPart &own, &other;

    Vector3 outward() const { return face.sign * own.axes[face.axis]; }
    Vector3 centreFromA() const { return onB ? own.centre - other.centre : Vector3{}; }
    std::uint32_t featureMark() const { return onB ? kFaceOnB : 0; }
};

// Опорная грань — у бруска с большим зазором по оси. Если зазоры почти равны (kFacePreference), берётся
// неподвижный брусок, а из двух подвижных — A: выбор не должен прыгать от кадра к кадру. У бруска, все оси которого
// закрыты, оси нет (номер отрицателен), зазор у неё минус бесконечность, и опорной будет грань другого.
ReferenceFace chooseReference(const FaceAxis& faceA, const FaceAxis& faceB, const PlacedPart& a, const PlacedPart& b) {
    const bool onB = b.isFixed ? faceB.gap >= faceA.gap - kFacePreference : faceB.gap > faceA.gap + kFacePreference;
    return {onB ? faceB : faceA, onB, onB ? b : a, onB ? a : b};
}

Clip clipFacingFace(const RelativePose& pose, const ReferenceFace& reference) {
    if (reference.onB)
        return Clip(reference.face, pose.halfB, pose.halfA, pose.offsetInB,
                    [&](int m, int j) { return pose.cosine[j][m]; });
    return Clip(reference.face, pose.halfA, pose.halfB, pose.offsetInA,
                [&](int m, int j) { return pose.cosine[m][j]; });
}

// Четыре угла обрезки из многих: те же, что в прошлом кадре, а если каких-то уже нет, заново (ReducePatch.hpp).
PatchIndices chooseCorners(const Clip& clip, const ReferenceFace& reference, const Contact* previous) {
    PatchIndices chosen{{0, 1, 2, 3}, clip.count()};
    const auto idOf = [&](int i) { return reference.featureMark() | clip[i].id; };
    if (clip.count() <= 4 || reusePreviousChoice(previous, clip.count(), idOf, chosen)) return chosen;

    const int axis = reference.face.axis;
    StepArray<reduction::CandidatePoint> points;
    points.reserve(size_t(clip.count()));
    for (int i = 0; i < clip.count(); ++i) {
        const Real gap = clip.gap(clip[i]);
        float middle[3] = {float(clip[i].position[0]), float(clip[i].position[1]), float(clip[i].position[2])};
        middle[axis] = float(clip[i].position[axis] - Real(0.5) * reference.face.sign * gap);
        points.push_back({Float3{middle[0], middle[1], middle[2]}, float(gap), i});
    }

    float normal[3] = {};
    normal[axis] = float(reference.face.sign);
    return reduction::choose(points, Float3{normal[0], normal[1], normal[2]});
}

// Записывает в касание до четырёх углов обрезки; точка лежит посередине между углом и опорной гранью.
void addCorners(const Clip& clip, const ReferenceFace& reference, const PlacedPart& a, const PlacedPart& b,
                const Contact* previous, Contact& to) {
    const PatchIndices chosen = chooseCorners(clip, reference, previous);
    const Vector3 outward = reference.outward();
    const Vector3 centre = reference.centreFromA();
    const Vector3* axes = reference.own.axes;
    to.normal = toFloat(reference.onB ? -outward : outward);

    for (int k = 0; k < chosen.pointCount; ++k) {
        const Corner& corner = clip[chosen.indices[k]];
        const Real gap = clip.gap(corner);
        const Vector3 fromA = centre + (corner.position[0] * axes[0] + corner.position[1] * axes[1] +
                                        corner.position[2] * axes[2]);
        addPoint(to, a, b, fromA - Real(0.5) * gap * outward, gap, reference.featureMark() | corner.id);
    }
}

// Обрезка пуста, а бруски вошли друг в друга: точка — самая глубокая вершина другого бруска.
void addDeepestVertex(const ReferenceFace& reference, const PlacedPart& a, const PlacedPart& b, Contact& to) {
    const Vector3 outward = reference.outward();
    Vector3 vertexOffset;
    const int vertex = farthestVertex(reference.other, -outward, -1, vertexOffset);
    vertexOffset += reference.other.centre - reference.own.centre;
    const Real gap = outward.dot(vertexOffset) - component(reference.own.halfExtents, reference.face.axis);
    to.normal = toFloat(reference.onB ? -outward : outward);
    addPoint(to, a, b, reference.centreFromA() + vertexOffset - Real(0.5) * gap * outward, gap,
             reference.featureMark() | clip::vertexId(vertex));
}

// Рёбра разошлись концами: точка — вершина B, ближайшая к плоскости, которая разделяет бруски.
void addNearestVertex(const PlacedPart& a, const PlacedPart& b, const EdgeAxis& axis, Contact& to) {
    Vector3 vertexOffset;
    const int vertex = farthestVertex(b, -axis.normal, -1, vertexOffset);
    to.normal = toFloat(axis.normal);
    addPoint(to, a, b, (b.centre - a.centre) + vertexOffset - Real(0.5) * axis.gap * axis.normal, axis.gap,
             clip::vertexId(vertex));
}

// Оси граней обоих брусков. Ложь — тела разведены вдоль какой-нибудь, или у обоих все оси упираются в закрытые грани:
// касания нет.
bool findFaceAxes(const PlacedPart& a, const PlacedPart& b, const RelativePose& pose, Real roundoff,
                  const Within& within, FaceAxes& axesA, FaceAxes& axesB) {
    axesA = bestFace(
        a, b, pose.offsetInA, roundoff, [&](int i) { return abs(pose.offsetInA[i]) - pose.halfA[i] - pose.reachB(i); },
        [&](int i, int j) { return pose.cosine[i][j]; });
    if (within.excludes(axesA.separating.gap, axesA.separating.sign * a.axes[axesA.separating.axis])) return false;
    axesB = bestFace(
        b, a, pose.offsetInB, roundoff, [&](int j) { return abs(pose.offsetInB[j]) - pose.halfB[j] - pose.reachA(j); },
        [&](int j, int i) { return pose.cosine[i][j]; });
    if (within.excludes(axesB.separating.gap, -axesB.separating.sign * b.axes[axesB.separating.axis])) return false;
    return axesA.open.axis >= 0 || axesB.open.axis >= 0;
}

} // namespace

bool collideBoxes(const PlacedPart& a, const PlacedPart& b, const Within& within, const Contact* previous,
                  Contact& to) {
    const RelativePose pose(a, b);
    const Real pairSize = a.boundingRadius + b.boundingRadius + (b.centre - a.centre).length();
    const Real roundoff = kRoundoffUnits * kEpsilon * pairSize;

    FaceAxes axesA, axesB;
    if (!findFaceAxes(a, b, pose, roundoff, within, axesA, axesB)) return false;

    const ReferenceFace reference = chooseReference(axesA.open, axesB.open, a, b);
    const Clip clip = clipFacingFace(pose, reference);
    const Real lowest = clip.lowestGap();
    const bool hasPoints = clip.count() >= 3 && lowest < within.maxSeparation;

    // Грань или пара рёбер — как в общем пути (finitePatch): точка обрезки ближе порога — рёбра ничего не изменят.
    const Real limit = hasPoints ? lowest + kEdgePreference : std::min(reference.face.gap, kEdgePreference);
    const Real bound = std::min(limit, within.maxSeparation);
    const bool mayPreferEdges = !hasPoints || abs(lowest) + roundoff > bound;
    const EdgeAxis edges = mayPreferEdges ? bestEdges(pose, a, b, bound, roundoff) : EdgeAxis{};
    if (edges.axisA >= 0) {
        if (within.excludes(edges.gap, edges.normal)) return false;
        if (touchEdges(a, b, edges, to)) return true;
        if (!hasPoints && !within.keepsCorners) return false;
        if (!hasPoints && edges.gap > std::max(reference.face.gap, Real(0))) {
            addNearestVertex(a, b, edges, to);
            return true;
        }
    }

    if (hasPoints) {
        addCorners(clip, reference, a, b, previous, to);
        return true;
    }
    if (!(reference.face.gap < -roundoff) && !within.keepsCorners) return false;
    addDeepestVertex(reference, a, b, to);
    return true;
}

} // namespace kp
