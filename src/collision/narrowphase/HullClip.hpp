#pragma once
// Точки контакта двух многогранников по разделяющей оси (SeparatingAxis.hpp): грань одного тела,
// обращённая к опорной грани другого, обрезается по её контуру (Сазерленд — Ходжман), к
// точкам добавляются близкие вершины соседних граней, порядок — как у решателя
// (orderCandidates). Рабочие массивы даёт вызывающий (ClipScratch), точки уходят в его функцию add.

#include "collision/narrowphase/ContactCandidate.hpp"
#include "collision/shapes/Support.hpp"
#include "Sat.hpp"
#include "math/ForceInline.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>

namespace kp {

// Многоугольник, который растёт точка за точкой. vertexOf[i] — вершина обрезаемой грани, от которой произошла точка i.
// Точка сверх capacity не пишется.
struct ClipPolygon {
    ContactCandidate* points;
    int* vertexOf;
    int capacity;
    int count = 0;

    void add(const ContactCandidate& point, int vertex) {
        if (count == capacity) return;
        points[count] = point;
        vertexOf[count++] = vertex;
    }
};

// Место для двух многоугольников: обрезка переходит из одного в другой.
struct ClipScratch {
    ClipPolygon polygon, spare;
};

// Ёмкости хватает: у площадки двух выпуклых граней вершин не больше, чем у обеих граней вместе, и к ним
// добавляются вершины соседних граней.
inline int clipCapacity(const HullView& a, const HullView& b) { return 3 * std::max(a.vertexCount, b.vertexCount); }

// Точки-кандидаты в массиве вызывающего.
struct Candidates {
    const ContactCandidate* points;
    int count;
};

namespace clip {

// Номер точки: вершина обрезаемой грани — это она сама; точка пересечения — ребро опорной грани
// и ребро обрезаемой, на котором она возникла. Поля по 8 бит: вершин у грани и у тела пока не больше 256.
inline std::uint32_t vertexId(int vertex) { return std::uint32_t(vertex); }
inline std::uint32_t crossingId(int referenceEdge, int tail, int head) {
    return 0x80000000u | std::uint32_t(referenceEdge) << 16 | std::uint32_t(tail) << 8 | std::uint32_t(head);
}

inline std::uint32_t edgePairId(const SeparatingAxis& axis) {
    return 0xC0000000u | std::uint32_t(axis.featureA) << 12 | std::uint32_t(axis.featureB);
}

// k-я вершина обхода грани face, по кругу.
inline int corner(const HullView& shape, int face, int k) {
    return shape.loops[shape.faces[face].first + k % shape.faces[face].count];
}

inline bool onLoop(const HullView& shape, int face, int vertex) {
    for (int k = 0; k < shape.faces[face].count; ++k)
        if (corner(shape, face, k) == vertex) return true;
    return false;
}

// Стена над стороной грани: плоскость через угол corner. outward смотрит наружу грани, длина его — длина стороны.
struct Wall {
    Vector3 outward, corner;
};

// Грань face тела body.
struct BodyFace {
    const TransformedView& body;
    int face;

    Vector3 normal() const { return body.normals[face]; }
    int cornerCount() const { return body.shape.faces[face].count; }
    int vertex(int k) const { return clip::corner(body.shape, face, k); }
    Vector3 corner(int k) const { return body.vertices[vertex(k)]; }
    bool hasVertex(int index) const { return onLoop(body.shape, face, index); }
    Real heightOf(Vector3 point) const { return normal().dot(point - body.pointOnFace(face)); } // над плоскостью грани
    // Обход грани идёт против часовой стрелки, поэтому наружу от стороны k смотрит сторона × нормаль.
    Wall wall(int k) const { return {(corner(k + 1) - corner(k)).cross(normal()), corner(k)}; }
};

// Опорная грань: та, чьей нормалью стала ось axis.
inline BodyFace referenceFace(const TransformedView& A, const TransformedView& B, const SeparatingAxis& axis) {
    return axis.kind == SeparatingAxis::Kind::FaceB ? BodyFace{B, axis.featureB} : BodyFace{A, axis.featureA};
}

// Точка над опорной гранью. У грани A точка лежит на теле B, а на A — её проекция на плоскость грани. У B — наоборот, и
// нормаль от A к B противоположна нормали грани.
template<class Add>
void addOverFace(const SeparatingAxis& axis, Vector3 point, Real separation, std::uint32_t id, Add&& add) {
    if (axis.kind == SeparatingAxis::Kind::FaceB)
        add(point, point + separation * axis.normal, separation, 0x40000000u | id);
    else
        add(point - separation * axis.normal, point, separation, id);
}

// Обрезка многоугольника плоскостью (Сазерленд — Ходжман), одна на все виды граней. distance(i) — насколько вершина i
// за плоскостью, м. Вершина не дальше boundary остаётся: keep(i). На каждой стороне, пересекающей плоскость, появляется
// новая вершина: cross(i, next, share, outer), где share — доля пути от i к next, а outer — тот из двух концов, который
// снаружи. По нему новая вершина и называется: кусок стороны по эту сторону плоскости остаётся парой исходных вершин.
template<class Distance, class Keep, class Cross>
KP_FORCE_INLINE void cutPolygon(int count, Real boundary, const Distance& distance, const Keep& keep,
                                const Cross& cross) {
    if (count == 0) return;
    const Real first = distance(0);
    Real here = first;
    for (int i = 0; i < count; ++i) {
        const int next = i + 1 == count ? 0 : i + 1;
        const Real there = next == 0 ? first : distance(next);
        if (here <= boundary) keep(i);
        if ((here < -boundary && there > boundary) || (here > boundary && there < -boundary))
            cross(i, next, here / (here - there), here < 0 ? next : i);
        here = there;
    }
}

// Обрезает многоугольник from стеной над стороной side опорной грани; что осталось — в to. Точка не дальше boundary за
// стеной остаётся.
inline void cutByWall(const ClipPolygon& from, const Wall& wall, int side, Real boundary, ClipPolygon& to) {
    const Real wallLength = wall.outward.length();
    const auto distance = [&](int i) { return wall.outward.dot(from.points[i].point - wall.corner) / wallLength; };
    to.count = 0;
    cutPolygon(
        from.count, boundary, distance, [&](int i) { to.add(from.points[i], from.vertexOf[i]); },
        [&](int i, int next, Real share, int outer) {
            const Vector3 start = from.points[i].point;
            const std::uint32_t id = crossingId(side, from.vertexOf[i], from.vertexOf[next]);
            to.add({start + share * (from.points[next].point - start), 0, id}, from.vertexOf[outer]);
        });
}

// Грань, которой тело обращено к плоскости с нормалью n: из граней при самой глубокой вершине —
// та, что сильнее всех смотрит навстречу n. Самая глубокая вершина обязана попасть в контакт, а
// грань, которая просто сильнее всех смотрит навстречу, может её не содержать: у острой вершины
// пирамиды все грани круты, и какая-нибудь грань в стороне оказывается «более встречной». У бруска
// оба выбора совпадают.
inline int facingFace(const TransformedView& body, Vector3 n) {
    const int deepest = hullSupportVertex(body.vertices, body.shape.vertexCount, -n);
    int best = -1;
    for (int face = 0; face < body.shape.faceCount; ++face)
        if (onLoop(body.shape, face, deepest) && (best < 0 || body.normals[face].dot(n) < body.normals[best].dot(n)))
            best = face;
    return best;
}

// Box3D b3FindIncidentFace: у опорной вершины выбирается ребро, наиболее параллельное
// опорной плоскости. Из его двух граней берётся сильнее обращённая к плоскости.
template<class Normal> int incidentPolygon(const HullView& hull, const Vector3* vertices, Vector3 n, Normal normal) {
    const int deepest = hullSupportVertex(vertices, hull.vertexCount, -n);
    const HullEdge* best = nullptr;
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < hull.edgeCount; ++i) {
        const HullEdge& edge = hull.edges[i];
        if (edge.tail != deepest && edge.head != deepest) continue;
        const Vector3 d = vertices[edge.head] - vertices[edge.tail];
        const Real length = d.length();
        if (length <= 0) continue;
        const Real projection = abs(d.dot(n)) / length;
        if (projection < least) {
            least = projection;
            best = &edge;
        }
    }
    if (!best) return -1;
    return normal(best->left).dot(n) < normal(best->right).dot(n) ? best->left : best->right;
}

inline Real shortestEdge(const BodyFace& face) {
    Real shortest = std::numeric_limits<Real>::infinity();
    for (int k = 0; k < face.cornerCount(); ++k)
        shortest = std::min(shortest, (face.corner(k + 1) - face.corner(k)).length());
    return shortest;
}

// Добавляет вершины соседних с incident граней, которые тоже близки к опорной грани.
//
// Конус, катящийся по полу, касается его одной боковой гранью, а рядом уже подходит вершина следующей. Без неё о ней не
// знали бы ни поиск времени удара, ни раздвигание, и тело постепенно уходило бы в опору. У бруска соседних вершин рядом
// нет, и ничего не меняется.
inline void addNearVertices(const BodyFace& reference, const BodyFace& incident, Real margin, Real boundary,
                            ClipPolygon& near) {
    for (int vertex = 0; vertex < incident.body.shape.vertexCount; ++vertex) {
        if (incident.hasVertex(vertex)) continue;
        const Vector3 point = incident.body.vertices[vertex];
        const Real separation = reference.heightOf(point);
        if (separation > margin) continue;
        bool isInside = true;
        for (int k = 0; k < reference.cornerCount() && isInside; ++k) {
            const Wall wall = reference.wall(k);
            isInside = wall.outward.dot(point - wall.corner) <= boundary * wall.outward.length();
        }
        if (isInside) near.add({point, separation, vertexId(vertex)}, vertex);
    }
}

// Точки многоугольника все вместе, пока хотя бы одна ближе margin к опорной грани.
inline Candidates wholePolygon(const ClipPolygon& polygon, const BodyFace& reference, Real margin) {
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < polygon.count; ++i) {
        polygon.points[i].separation = reference.heightOf(polygon.points[i].point);
        least = std::min(least, polygon.points[i].separation);
    }
    return {polygon.points, polygon.count >= 3 && least < margin ? polygon.count : 0};
}

// Контакт по грани reference: обращённая к ней грань тела other обрезается стенами над её сторонами.
//
// adjacent — как в точном шаге: только точки ближе margin, но вместе с вершинами соседних граней. Иначе — как в
// основном: вся обрезанная грань целиком (wholePolygon).
template<bool adjacent = true> inline Candidates clipAgainstFace(const BodyFace& reference,
                                                                 const TransformedView& other, Real margin,
                                                                 Real boundary, const ClipScratch& scratch) {
    const Vector3 n = reference.normal();
    int facing;
    if constexpr (adjacent)
        facing = facingFace(other, n);
    else
        facing = incidentPolygon(other.shape, other.vertices, n, [&](int i) { return other.normals[i]; });
    if (facing < 0) return {scratch.polygon.points, 0};

    const BodyFace incident{other, facing};
    ClipPolygon polygon = scratch.polygon;
    ClipPolygon spare = scratch.spare;
    for (int k = 0; k < incident.cornerCount(); ++k)
        polygon.add({incident.corner(k), 0, vertexId(incident.vertex(k))}, incident.vertex(k));

    // Запас на границе — не больше сотой доли самого короткого ребра опорной грани: миллиметр, безобидный для куба, у
    // узкого клина сдвигал бы опору.
    boundary = std::min(boundary, shortestEdge(reference) / 100);
    for (int k = 0; k < reference.cornerCount() && polygon.count > 0; ++k) {
        cutByWall(polygon, reference.wall(k), k, boundary, spare);
        std::swap(polygon, spare);
    }
    if constexpr (!adjacent) return wholePolygon(polygon, reference, margin);

    ClipPolygon& near = spare;
    near.count = 0;
    for (int i = 0; i < polygon.count; ++i) {
        ContactCandidate point = polygon.points[i];
        point.separation = reference.heightOf(point.point);
        if (point.separation <= margin) near.add(point, polygon.vertexOf[i]);
    }
    addNearVertices(reference, incident, margin, boundary, near);
    orderCandidates(near.points, near.count, polygon.points);
    return {polygon.points, near.count};
}

// Ближайшие точки двух скрещённых рёбер: начала tailA и tailB, направления alongA и alongB во всю длину ребра.
inline void closestOnEdges(Vector3 tailA, Vector3 alongA, Vector3 tailB, Vector3 alongB, Vector3& onA, Vector3& onB) {
    const auto withinEdge = [](Real share) { return std::min(Real(1), std::max(Real(0), share)); };
    const Vector3 offset = tailA - tailB;
    const Real squareA = alongA.dot(alongA);
    const Real squareB = alongB.dot(alongB);
    const Real mixed = alongA.dot(alongB);
    const Real offsetA = alongA.dot(offset);
    const Real offsetB = alongB.dot(offset);
    // Не ноль: параллельные рёбра сюда не попадают (Sat.cpp, edgePairAxis).
    const Real determinant = squareA * squareB - mixed * mixed;
    const Real shareA = withinEdge((mixed * offsetB - offsetA * squareB) / determinant);
    const Real shareB = withinEdge((mixed * shareA + offsetB) / squareB);
    onA = tailA + shareA * alongA;
    onB = tailB + shareB * alongB;
}

// У общей нормали двух непараллельных прямых обе точки должны лежать на конечных
// рёбрах. Числитель и знаменатель доли длины имеют размерность м⁴.
inline bool closestWithinEdges(Vector3 a, Vector3 da, Vector3 b, Vector3 db, Vector3& onA, Vector3& onB) {
    const Vector3 axis = da.cross(db);
    const Vector3 offset = b - a;
    const Real denominator = axis.lengthSquare();
    if (denominator == 0) return false;
    const Real alongA = offset.cross(db).dot(axis);
    const Real alongB = offset.cross(da).dot(axis);
    if (alongA < 0 || alongA > denominator || alongB < 0 || alongB > denominator) return false;
    onA = a + (alongA / denominator) * da;
    onB = b + (alongB / denominator) * db;
    return true;
}

// Окончательная ось контакта: scan.best — лучшая из всех, scan.face — лучшая среди граней. Пусто — тела дальше margin.
inline std::optional<SeparatingAxis> settleAxis(const AxisScan& scan, const TransformedView& A,
                                                const TransformedView& B, Real margin, Real boundary,
                                                const ClipScratch& scratch) {
    // С телом, у которого наружу обращена одна грань, контакт идёт только через неё.
    if (const std::optional<SeparatingAxis> outer = sat::outerFaceAxis(A, B)) {
        if (outer->separation > margin) return std::nullopt;
        return outer;
    }
    const SeparatingAxis& face = scan.face;
    // Ось пары рёбер даёт одну точку. Если ось грани хуже неё меньше чем на полосу касания, грани почти параллельны и
    // касаются площадкой: все её точки уже в полосе, и удар обязан видеть их все. С одной точкой он остановил бы
    // сближение только в ней, а остальная грань прошла бы насквозь. Зазор каждой точки площадки меряется от плоскости
    // грани в самой точке, поэтому точность касания от замены оси не страдает.
    if (scan.best.kind != SeparatingAxis::Kind::EdgePair) return scan.best;
    // Замена оправдана, когда добавляет опору в нескольких точках. При одиночном
    // касании ребра с вершиной сохраняем точную ось SAT.
    if (scan.best.separation - face.separation > kContactDistance) return scan.best;
    const bool onB = face.kind == SeparatingAxis::Kind::FaceB;
    const Candidates points = clipAgainstFace(referenceFace(A, B, face), onB ? A : B, margin, boundary, scratch);
    const Real resolution = 64 * kEpsilon * (A.shape.boundingRadius + B.shape.boundingRadius);
    for (int i = 1; i < points.count; ++i)
        if ((points.points[i].point - points.points[0].point).cross(face.normal).lengthSquare() >
            resolution * resolution)
            return face;
    return scan.best;
}

// Точки контакта по окончательной оси axis (settleAxis), в
// осях, где заданы A и B: add(onA, onB, separation, id).
template<bool adjacent = true, class Add> void contactPoints(const TransformedView& A, const TransformedView& B,
                                                             const SeparatingAxis& axis, Real margin, Real boundary,
                                                             const ClipScratch& scratch, Add&& add) {
    if (axis.kind == SeparatingAxis::Kind::EdgePair) {
        const HullEdge& ea = A.shape.edges[axis.featureA];
        const HullEdge& eb = B.shape.edges[axis.featureB];
        Vector3 onA, onB;
        closestOnEdges(A.vertices[ea.tail], A.vertices[ea.head] - A.vertices[ea.tail], B.vertices[eb.tail],
                       B.vertices[eb.head] - B.vertices[eb.tail], onA, onB);
        add(onA, onB, axis.separation, edgePairId(axis));
        return;
    }
    const bool onB = axis.kind == SeparatingAxis::Kind::FaceB;
    const Candidates points =
        clipAgainstFace<adjacent>(referenceFace(A, B, axis), onB ? A : B, margin, boundary, scratch);
    for (int i = 0; i < points.count; ++i) {
        const ContactCandidate& p = points.points[i];
        addOverFace(axis, p.point, p.separation, p.id, add);
    }
}

} // namespace clip
} // namespace kp
