// Лучшая разделяющая ось двух выпуклых многогранников на AVX2. Восемь значений float лишь отбирают оси; в
// споре за опорную вершину и при окончательном сравнении с границей считаются исходные вершины Real в осях A.
//
// Box3D be8c73189, convex_manifold_wide.inl:67–125,253–825, MIT, Erin Catto.

#include "WideHullAxes.hpp"
#include <immintrin.h>

namespace kp::wideaxes {
namespace {
using Kind = SeparatingAxis::Kind;

// Больше этих размеров многогранник идёт не здесь (supported): под них рассчитаны массивы на стеке.
constexpr int kMaxVertices = 128;
constexpr int kMaxEdges = 384;
constexpr int kMaxFaces = 256;

constexpr int kLanes = 8;
constexpr float kSlop = 0.005f; // м, B3_LINEAR_SLOP у Box3D
// Запасы на ошибки float — доли размера пары: расстояния между центрами плюс радиусы.
constexpr Real kSafetyShare = 0.001;   // у границ и порогов осей
constexpr Real kCandidateShare = 1e-4; // у отбора рёбер
constexpr Real kZeroShare = 2e-6;      // у «нуля» произведений направлений: доля квадрата размера
// Относительная ошибка скалярного произведения во float.
constexpr float kDotError = 32 * std::numeric_limits<float>::epsilon();
// Рёбра, у которых длина векторного произведения направлений меньше этой доли произведения длин, параллельны.
constexpr Real kParallelTolerance = 64 * kEpsilon;
// Второй отсев рёбер по опорным вершинам окупается, если к проверке остаётся не меньше стольких пар: рёбра B,
// умноженные на число четвёрок рёбер A.
constexpr int kRefineWork = 10;
// Грань пропускается, если оценка её зазора ниже лучшего найденного больше чем на столько ошибок округления.
constexpr Real kSkipRoundoffs = 4;

using Lanes = __m256; // восемь float в одном регистре
struct Vector3Lanes {
    Lanes x, y, z;
};

Lanes splat(Real value) { return _mm256_set1_ps(float(value)); }
Lanes dot(Vector3Lanes a, Vector3 b) { return a.x * splat(b.x) + a.y * splat(b.y) + a.z * splat(b.z); }

// Координаты по осям отдельно, во float: восемь вершин (или рёбер) загружаются в регистры за раз.
template<int capacity> struct alignas(32) Coordinates {
    float x[capacity], y[capacity], z[capacity];
    void set(int i, Vector3 v) {
        x[i] = float(v.x);
        y[i] = float(v.y);
        z[i] = float(v.z);
    }
    Vector3Lanes load(int i) const { return {_mm256_load_ps(x + i), _mm256_load_ps(y + i), _mm256_load_ps(z + i)}; }
};

// Вершины одного многогранника во float. Опорная вершина — b3GetSupportWide.
struct FloatVertices {
    Coordinates<kMaxVertices> values;
    int count;

    explicit FloatVertices(const TransformedView& hull) : count(hull.shape.vertexCount) {
        for (int i = 0; i < count; ++i) values.set(i, hull.vertices[i]);
        for (int i = count; i % kLanes; ++i) values.set(i, hull.vertices[0]); // добивка до полной восьмёрки
    }

    // Вершина hull с наименьшей проекцией на n. Во float находится наименьшая проекция, а в Real сверяются все
    // вершины, которые с учётом округления могли её дать (в пределах tolerance). В отличие от Box3D номер
    // вершины не кодируется в младших битах проекции.
    Vector3 deepest(const TransformedView& hull, Vector3 n, Real tolerance) const {
        alignas(32) float projections[kMaxVertices];
        Lanes lowest = splat(std::numeric_limits<float>::infinity());
        for (int i = 0; i < count; i += kLanes) {
            const Lanes projection = dot(values.load(i), n);
            _mm256_store_ps(projections + i, projection);
            lowest = _mm256_min_ps(lowest, projection);
        }
        // Наименьшее из восьми значений во всех полосах: половины регистра, затем пары, затем соседи.
        lowest = _mm256_min_ps(lowest, _mm256_permute2f128_ps(lowest, lowest, 1));
        lowest = _mm256_min_ps(lowest, _mm256_permute_ps(lowest, 0x4e));
        lowest = _mm256_min_ps(lowest, _mm256_permute_ps(lowest, 0xb1));

        int best = -1;
        Real least = std::numeric_limits<Real>::infinity();
        for (int i = 0; i < count; i += kLanes) {
            const auto nearLowest = _mm256_cmp_ps(_mm256_load_ps(projections + i), lowest + splat(tolerance),
                                                  _CMP_LE_OQ);
            for (unsigned mask = _mm256_movemask_ps(nearLowest); mask; mask &= mask - 1) {
                const int k = i + __builtin_ctz(mask);
                if (k >= count) break; // дальше только добивка
                const Real projection = hull.vertices[k].dot(n);
                if (projection < least) {
                    least = projection;
                    best = k;
                }
            }
        }
        return best >= 0 ? hull.vertices[best] : hull.support(-n);
    }
};

// Грань, с которой начинается перебор: прошлая (cached), если она есть, иначе та, чья нормаль ближе всего к
// направлению на другое тело.
int startFace(const TransformedView& of, Vector3 towardOther, int cached) {
    if (cached >= 0 && cached < of.shape.faceCount) return cached;
    int first = 0;
    for (int i = 1; i < of.shape.faceCount; ++i)
        if (of.normals[i].dot(towardOther) > of.normals[first].dot(towardOther)) first = i;
    return first;
}

// Грань тела a, вдоль нормали которой зазор до тела b наибольший (b3GetFaceDots, b3ComputeSeparatingAxis:310–458).
// Зазор вдоль нормали n — расстояние от плоскости грани до самой глубокой вершины b. Грань пропускается, если
// оценка её зазора сверху ниже лучшего найденного. Оценок две: по радиусам вписанных шаров (radiusBound, м; центры
// тел — внутренние точки оболочек, вокруг них лежат шары) и по глубокой вершине первой грани. Зазор больше margin
// сразу кончает перебор.
sat::FaceChoice bestFace(const TransformedView& a, const TransformedView& b, int cached, Real margin,
                         Real radiusBound) {
    const Vector3 toB = b.centre - a.centre;
    const int start = startFace(a, toB, cached);
    const Real size = a.shape.boundingRadius + b.shape.boundingRadius + toB.length();
    const Real floatError = kDotError * size;
    const Real roundoff = sat::axisRoundoff(a, b);
    const FloatVertices vertices(b);
    const auto deepestOfStart = vertices.deepest(b, a.normals[start], floatError);
    const Real startGap = a.normals[start].dot(deepestOfStart - a.pointOnFace(start));
    if (startGap > margin) return {start, startGap, startGap};

    int best = start;
    Real bestGap = startGap;
    Real runnerUp = -std::numeric_limits<Real>::infinity();
    for (int i = 0; i < a.shape.faceCount; ++i) {
        if (i == start) continue;
        const auto n = a.normals[i];
        if (n.dot(toB) - radiusBound < bestGap - kSkipRoundoffs * roundoff) continue;
        if (n.dot(deepestOfStart - a.pointOnFace(i)) < bestGap - kSkipRoundoffs * roundoff) continue;

        const Real gap = n.dot(vertices.deepest(b, n, floatError) - a.pointOnFace(i));
        if (gap > margin) return {i, gap, gap};
        if (gap > bestGap) {
            runnerUp = bestGap;
            bestGap = gap;
            best = i;
        } else {
            runnerUp = std::max(runnerUp, gap);
        }
    }
    // Две грани равны в пределах округления: выбор по правилам полного перебора.
    if (bestGap - runnerUp <= roundoff) return sat::faceAxis(a, b, roundoff);
    return {best, bestGap, bestGap};
}

// Рёбра тела a, на чьих дугах ось может дать зазор больше floor (b3TestEdgeCandidateSorted,
// b3FilterEdgeCandidates: 133–245,476–545). Ребро — дуга между нормалями двух его граней; зазор вдоль оси
// дуги не больше расстояния от плоскости грани до точки другого тела. Сначала точка — центр другого тела с
// вписанным шаром, затем его опорная вершина.
struct CandidateEdges {
    int ids[kMaxEdges];
    int count = 0;

    // onlyKept — отсеивать только уже оставленные рёбра, иначе все рёбра a.
    void filter(const TransformedView& a, Vector3 point, Real floor, bool onlyKept) {
        Real distance[kMaxFaces];
        for (int i = 0; i < a.shape.faceCount; ++i) distance[i] = a.normals[i].dot(point - a.pointOnFace(i));

        const int examined = onlyKept ? count : a.shape.edgeCount;
        count = 0;
        for (int k = 0; k < examined; ++k) {
            const int i = onlyKept ? ids[k] : k;
            const auto edge = a.shape.edges[i];
            const auto cosine = a.normals[edge.left].dot(a.normals[edge.right]);
            ids[count] = i;
            count += sat::arcReaches(distance[edge.left], distance[edge.right], cosine, floor);
        }
    }
};

// Ребро тела: нормали двух его граней, начальная вершина и вектор к конечной.
struct Edge {
    Vector3 left, right, direction, point;

    Edge(const TransformedView& hull, int index) {
        const auto edge = hull.shape.edges[index];
        left = hull.normals[edge.left];
        right = hull.normals[edge.right];
        point = hull.vertices[edge.tail];
        direction = hull.vertices[edge.head] - point;
    }
};

// Восемь рёбер тела A, по ребру на полосу.
struct EdgeLanes {
    Coordinates<kLanes> left, right, direction, point;

    void set(int lane, const Edge& edge) {
        left.set(lane, edge.left);
        right.set(lane, edge.right);
        direction.set(lane, edge.direction);
        point.set(lane, edge.point);
    }
};

// Восемь рёбер A против ребра B: какие полосы остаются кандидатами (convex_manifold_wide.inl:699–772).
// Рёбра дают ось, только если дуги между нормалями их граней пересекаются на единичной сфере: так же решает
// sat::formsMinkowskiFace по знакам четырёх смешанных произведений. Полоса, где пересечение не исключено,
// остаётся кандидатом до проверки в Real; уверенно пересекающиеся полосы, чья ось не дотягивает до floor,
// отсеиваются здесь. Возвращает маску оставшихся полос.
unsigned candidateLanes(const EdgeLanes& edgesA, const Edge& edgeB, Real size, Real floor) {
    // Имена как у Box3D: A и B — нормали граней ребра A, C и D — нормали граней ребра B. Каждое число — нормаль,
    // спроектированная на минус направление ребра другого тела; знак говорит, по какую сторону плоскости дуги
    // другого ребра она лежит. Дуги пересекаются, когда cba·dba, adc·bdc и cba·bdc отрицательны.
    const Vector3Lanes direction = edgesA.direction.load(0);
    const Lanes cba = dot(direction, -edgeB.left);
    const Lanes dba = dot(direction, -edgeB.right);
    const Lanes adc = dot(edgesA.left.load(0), -edgeB.direction);
    const Lanes bdc = dot(edgesA.right.load(0), -edgeB.direction);
    const auto below = [](Lanes x, Lanes y) { return _mm256_cmp_ps(x, y, _CMP_LT_OQ); };
    const Lanes largest = _mm256_max_ps(cba * dba, _mm256_max_ps(adc * bdc, cba * bdc));

    // Около нуля пересечение не исключено, в том числе у короткого ребра.
    const Lanes possible = below(largest, splat(kZeroShare * size * size));
    const int mask = _mm256_movemask_ps(possible);
    if (!mask) return 0;

    const auto lengthSquared = direction.x * direction.x + direction.y * direction.y + direction.z * direction.z;
    const auto certain = below(largest, splat(-kSlop * kSlop)); // порог Box3D для уверенного пересечения
    const auto longEnough = below(splat(kSlop * kSlop) * lengthSquared, _mm256_max_ps(cba * cba, dba * dba));
    const auto usable = _mm256_and_ps(certain, longEnough);
    if (!_mm256_movemask_ps(usable)) return mask;

    // Ось перпендикулярна обоим рёбрам: n = C + t(D − C), где t подобрано так, чтобы n было перпендикулярно ребру
    // A. Нормаль оси от A к B равна −n / |n|. Здесь n без знака и без нормировки: зазор вдоль оси равен
    // support / length, и порог ниже умножен на length. У неиспользуемых полос деления на нуль нет.
    const auto t = cba / _mm256_blendv_ps(splat(1), cba - dba, usable);
    const auto blend = [&](Real from, Real to) { return splat(from) + t * splat(to - from); };
    const Vector3Lanes n{blend(edgeB.left.x, edgeB.right.x), blend(edgeB.left.y, edgeB.right.y),
                         blend(edgeB.left.z, edgeB.right.z)};
    const auto length = _mm256_sqrt_ps(n.x * n.x + n.y * n.y + n.z * n.z);
    const auto tail = edgesA.point.load(0);
    const auto support = n.x * tail.x + n.y * tail.y + n.z * tail.z - dot(n, edgeB.point);
    const auto tooLow = below(support, splat(floor - kSafetyShare * size) * length);
    return mask & ~_mm256_movemask_ps(_mm256_and_ps(usable, tooLow));
}

// Пара рёбер в Real: образуют ли они грань разности Минковского и лучше ли их ось найденной. Победитель
// определяется по исходным координатам, а не по порядку полос.
void consider(const TransformedView& a, const TransformedView& b, int indexA, int indexB, SeparatingAxis& best,
              Real roundoff) {
    const auto hullEdgeA = a.shape.edges[indexA];
    const auto hullEdgeB = b.shape.edges[indexB];
    const auto sideA = [&](int face) { return sat::arcSide(a, hullEdgeA, b.normals[face], -1); };
    const auto sideB = [&](int face) { return sat::arcSide(b, hullEdgeB, a.normals[face], 1); };
    if (!sat::formsMinkowskiFace(sideA(hullEdgeB.left), sideA(hullEdgeB.right), sideB(hullEdgeA.left),
                                 sideB(hullEdgeA.right)))
        return;

    const Edge edgeA(a, indexA);
    const Edge edgeB(b, indexB);
    const auto axis = edgeA.direction.cross(edgeB.direction);
    const auto length = axis.length();
    if (length <= kParallelTolerance * edgeA.direction.length() * edgeB.direction.length()) return;

    // Нормаль смотрит от центра A.
    const auto n = (axis.dot(edgeA.point - a.centre) < 0 ? -1 / length : 1 / length) * axis;
    const Real gap = n.dot(edgeB.point - edgeA.point);
    if (gap > best.separation + (best.kind == Kind::EdgePair ? roundoff : 0)) {
        best = {Kind::EdgePair, gap, n, indexA, indexB};
    }
}

// Рёбра, чьи оси могут побить best: сначала отсев по вписанным шарам, затем, если пар к проверке много, — по
// опорным вершинам.
void selectCandidates(const TransformedView& a, const TransformedView& b, const SeparatingAxis& best, Real size,
                      CandidateEdges& onA, CandidateEdges& onB) {
    const Real innerA = sat::innerRadius(a.shape);
    const Real innerB = sat::innerRadius(b.shape);
    const Real tolerance = kCandidateShare * size;
    const Real bound = best.separation;
    onA.filter(a, b.centre, bound + innerB - tolerance, false);
    onB.filter(b, a.centre, bound + innerA - tolerance, false);
    if (onB.count * ((onA.count + 3) / 4) >= kRefineWork) {
        onA.filter(a, b.support(-best.normal), bound - tolerance, true);
        onB.filter(b, a.support(best.normal), bound - tolerance, true);
    }
}
} // namespace

bool supported(const HullView& a, const HullView& b) {
    const auto fits = [](const HullView& hull) {
        return hull.vertexCount > 0 && hull.vertexCount <= kMaxVertices && hull.faceCount > 0 &&
               hull.faceCount <= kMaxFaces && hull.edgeCount <= kMaxEdges && sat::innerRadius(hull) > 0;
    };
    return fits(a) && fits(b);
}

SeparatingAxis faces(const TransformedView& a, const TransformedView& b, Real margin,
                     const SeparatingAxisCache& prior) {
    const Real radius = sat::innerRadius(a.shape) + sat::innerRadius(b.shape);
    const Real radiusBound = radius - kSlop - kSafetyShare * ((b.centre - a.centre).length() + radius);
    const auto faceOfA = bestFace(a, b, prior.kind == Kind::FaceA ? prior.featureA : -1, margin, radiusBound);
    if (faceOfA.gap > margin) return {Kind::FaceA, faceOfA.gap, a.normals[faceOfA.face], faceOfA.face, 0};

    const auto faceOfB = bestFace(b, a, prior.kind == Kind::FaceB ? prior.featureB : -1, margin, radiusBound);
    // Равны в пределах округления — грань A, как у referenceFace.
    if (faceOfA.gap >= faceOfB.gap - sat::axisRoundoff(a, b))
        return {Kind::FaceA, faceOfA.gap, a.normals[faceOfA.face], faceOfA.face, 0};
    return {Kind::FaceB, faceOfB.gap, -b.normals[faceOfB.face], 0, faceOfB.face};
}

SeparatingAxis edges(const TransformedView& a, const TransformedView& b, SeparatingAxis face, Real floor, Real margin,
                     const SeparatingAxisCache& prior) {
    const Real roundoff = sat::axisRoundoff(a, b);
    const Real distance = (b.centre - a.centre).length();
    const Real size = distance + a.shape.boundingRadius + b.shape.boundingRadius;
    auto best = face;
    best.separation = std::min(floor, margin);

    // Пара рёбер прошлого кадра чаще всего побеждает и теперь: её проверка заодно поднимает порог для прочих.
    if (prior.kind == Kind::EdgePair && prior.valid() && prior.featureA < a.shape.edgeCount &&
        prior.featureB < b.shape.edgeCount) {
        consider(a, b, prior.featureA, prior.featureB, best, roundoff);
        if (best.separation > margin) return best;
    }

    CandidateEdges onA, onB;
    selectCandidates(a, b, best, size, onA, onB);
    if (!onB.count) return best;

    for (int first = 0; first < onA.count; first += kLanes) {
        EdgeLanes group;
        const int groupSize = std::min(kLanes, onA.count - first);
        // Недостающие полосы повторяют первое ребро; их результат отбрасывает маска ниже.
        for (int lane = 0; lane < kLanes; ++lane)
            group.set(lane, Edge(a, onA.ids[first + (lane < groupSize ? lane : 0)]));
        for (int j = 0; j < onB.count; ++j) {
            const auto mask = candidateLanes(group, Edge(b, onB.ids[j]), size, best.separation);
            for (unsigned active = mask & ((1u << groupSize) - 1); active; active &= active - 1) {
                consider(a, b, onA.ids[first + __builtin_ctz(active)], onB.ids[j], best, roundoff);
                if (best.separation > margin) return best;
            }
        }
    }
    return best;
}
} // namespace kp::wideaxes
