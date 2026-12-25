#pragma once
// Точки контакта двух многогранников по разделяющей оси (SeparatingAxis.h): грань одного тела,
// обращённая к опорной грани другого, обрезается по её контуру (Сазерленд — Ходжман), к
// точкам добавляются близкие вершины соседних граней, порядок — как у решателя
// (orderCandidates). Одна реализация для CPU (HullVsHullAlgorithm.cpp) и видеокарты (gpu/):
// рабочие массивы даёт вызывающий (ClipScratch), точки уходят в его функцию add.

#include <collision/narrowphase/ContactCandidate.h>
#include "SeparatingAxis.h"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace kp {

// Два многоугольника с номерами вершин: обрезка переходит из
// одного в другой. Ёмкость каждого — capacity точек.
struct ClipScratch {
    ContactCandidate* points[2];
    int* vertexOf[2];
    int capacity;
};

// Ёмкости хватает: у площадки двух выпуклых граней вершин не больше, чем у обеих граней вместе, и к ним
// добавляются вершины соседних граней. Сверх ёмкости точки не пишутся — у выпуклых граней этого не бывает.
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

// k-я вершина обхода грани face, по кругу.
inline int corner(const HullView& shape, int face, int k) {
    return shape.loops[shape.faces[face].first + k % shape.faces[face].count];
}

inline bool onLoop(const HullView& shape, int face, int vertex) {
    for (int k = 0; k < shape.faces[face].count; ++k)
        if (corner(shape, face, k) == vertex) return true;
    return false;
}

// Обрезает многоугольник from полуплоскостью side · (x − onPlane) <= 0 в to; ответ — число точек в
// to. Вершины внутри остаются, на каждом ребре, пересекающем границу, появляется новая вершина.
inline int halfPlane(const ContactCandidate* from, const int* vertexOf, int count, Vector3 side, Vector3 onPlane,
                     Real boundary, int referenceEdge, ContactCandidate* to, int* vertexOfTo, int capacity) {
    int kept = 0;
    const auto put = [&](const ContactCandidate& p, int vertex) {
        if (kept < capacity) {
            to[kept] = p;
            vertexOfTo[kept++] = vertex;
        }
    };
    const Real sideLength = side.length();
    // side не единичный: расстояния до границы делятся на его
    // длину. Расстояние точки j — это di следующего ребра.
    const auto distance = [&](int i) { return side.dot(from[i].point - onPlane) / sideLength; };
    const Real first = count > 0 ? distance(0) : 0;
    Real di = first;
    for (int i = 0; i < count; ++i) {
        const int j = i + 1 == count ? 0 : i + 1;
        const Real dj = j == 0 ? first : distance(j);
        if (di <= boundary) put(from[i], vertexOf[i]);
        if ((di < -boundary && dj > boundary) || (di > boundary && dj < -boundary)) {
            const Real t = di / (di - dj);
            // Новая точка наследует ту вершину ребра, которая осталась снаружи: тогда кусок
            // ребра по эту сторону границы по-прежнему называется парой исходных вершин.
            put({from[i].point + t * (from[j].point - from[i].point), 0,
                 crossingId(referenceEdge, vertexOf[i], vertexOf[j])},
                di < 0 ? vertexOf[j] : vertexOf[i]);
        }
        di = dj;
    }
    return kept;
}

// Грань, которой тело обращено к плоскости с нормалью n: из граней при самой глубокой вершине —
// та, что сильнее всех смотрит навстречу n. Самая глубокая вершина обязана попасть в контакт, а
// грань, которая просто сильнее всех смотрит навстречу, может её не содержать: у острой вершины
// пирамиды все грани круты, и какая-нибудь грань в стороне оказывается «более встречной». У бруска
// оба выбора совпадают.
inline int facingFace(const TransformedView& body, Vector3 n) {
    int deepest = 0;
    Real least = body.vertices[0].dot(n);
    for (int i = 1; i < body.shape.vertexCount; ++i)
        if (const Real along = body.vertices[i].dot(n); along < least) {
            least = along;
            deepest = i;
        }
    int best = -1;
    for (int face = 0; face < body.shape.faceCount; ++face)
        if (onLoop(body.shape, face, deepest) && (best < 0 || body.normals[face].dot(n) < body.normals[best].dot(n)))
            best = face;
    return best;
}

// Box3D b3FindIncidentFace: у опорной вершины выбирается ребро, наиболее параллельное
// опорной плоскости. Из его двух граней берётся сильнее обращённая к плоскости.
template<class Normal> int incidentPolygon(const HullView& hull, const Vector3* vertices, Vector3 n, Normal normal) {
    int deepest = 0;
    Real lowest = vertices[0].dot(n);
    for (int i = 1; i < hull.vertexCount; ++i)
        if (const Real along = vertices[i].dot(n); along < lowest) {
            lowest = along;
            deepest = i;
        }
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

inline Real shortestEdge(const TransformedView& body, int face) {
    Real shortest = std::numeric_limits<Real>::infinity();
    for (int k = 0; k < body.shape.faces[face].count; ++k)
        shortest = std::min(
            shortest,
            (body.vertices[corner(body.shape, face, k + 1)] - body.vertices[corner(body.shape, face, k)]).length());
    return shortest;
}

// У тела с мелкими гранями к опорной грани близки и вершины соседних граней: конус, катящийся по полу,
// касается его сначала одной боковой гранью, а уже подходит вершина следующей. Такие вершины тоже входят в
// контакт — иначе о них не знают ни поиск времени удара, ни раздвигание, и тело постепенно уходит в опору.
// У бруска соседних вершин рядом нет, и ничего не меняется. Ответ — число точек в near.
inline int addNearVertices(const TransformedView& reference, int face, const TransformedView& incident,
                           int incidentFace, Real margin, Real boundary, ContactCandidate* near, int count,
                           int capacity) {
    const Vector3 n = reference.normals[face];
    for (int vertex = 0; vertex < incident.shape.vertexCount && count < capacity; ++vertex) {
        if (onLoop(incident.shape, incidentFace, vertex)) continue;
        const Vector3 point = incident.vertices[vertex];
        const Real separation = n.dot(point - reference.pointOnFace(face));
        if (separation > margin) continue;
        bool inside = true;
        for (int k = 0; k < reference.shape.faces[face].count && inside; ++k) {
            const Vector3 tail = reference.vertices[corner(reference.shape, face, k)];
            const Vector3 side = (reference.vertices[corner(reference.shape, face, k + 1)] - tail).cross(n);
            inside = side.dot(point - tail) <= boundary * side.length();
        }
        if (inside) near[count++] = {point, separation, vertexId(vertex)};
    }
    return count;
}

// В сравнительном шаге зазор в метрах включает всю грань, пока хотя бы одна вершина близка.
inline Candidates wholePolygon(ContactCandidate* points, int count, Vector3 n, Vector3 origin, Real margin) {
    Real least = std::numeric_limits<Real>::infinity();
    for (int i = 0; i < count; ++i) {
        points[i].separation = n.dot(points[i].point - origin);
        least = std::min(least, points[i].separation);
    }
    return {points, count >= 3 && least < margin ? count : 0};
}

// Контакт по грани тела reference: обращённая к ней грань тела incident обрезается по её контуру.
template<bool adjacent = true> inline Candidates clipAgainstFace(const TransformedView& reference, int face,
                                                                 const TransformedView& incident, Real margin,
                                                                 Real touching, Real boundary, const ClipScratch& s) {
    const Vector3 n = reference.normals[face];
    int incidentFace;
    if constexpr (adjacent)
        incidentFace = facingFace(incident, n);
    else
        incidentFace = incidentPolygon(incident.shape, incident.vertices, n,
                                       [&](int i) { return incident.normals[i]; });
    if (incidentFace < 0) return {s.points[0], 0};
    int count = 0, at = 0;
    for (int k = 0; k < incident.shape.faces[incidentFace].count && count < s.capacity; ++k, ++count) {
        const int vertex = corner(incident.shape, incidentFace, k);
        s.points[0][count] = {incident.vertices[vertex], 0, vertexId(vertex)};
        s.vertexOf[0][count] = vertex;
    }
    // Запас на границе — не больше сотой доли самого короткого ребра опорной грани: миллиметр,
    // безобидный для куба, у клина стенки ведра сдвигал опору, и вёдра съезжали на 16 мм.
    boundary = std::min(boundary, shortestEdge(reference, face) / 100);
    for (int k = 0; k < reference.shape.faces[face].count && count > 0; ++k, at = 1 - at) {
        const Vector3 tail = reference.vertices[corner(reference.shape, face, k)];
        const Vector3 head = reference.vertices[corner(reference.shape, face, k + 1)];
        // Обход грани идёт против часовой стрелки, поэтому наружу от ребра смотрит edge × n.
        count = halfPlane(s.points[at], s.vertexOf[at], count, (head - tail).cross(n), tail, boundary, k,
                          s.points[1 - at], s.vertexOf[1 - at], s.capacity);
    }
    if constexpr (!adjacent) return wholePolygon(s.points[at], count, n, reference.pointOnFace(face), margin);
    ContactCandidate* near = s.points[1 - at];
    int nearCount = 0;
    for (int i = 0; i < count; ++i) {
        ContactCandidate p = s.points[at][i];
        p.separation = n.dot(p.point - reference.pointOnFace(face));
        if (p.separation <= margin) near[nearCount++] = p;
    }
    nearCount = addNearVertices(reference, face, incident, incidentFace, margin, boundary, near, nearCount, s.capacity);
    orderCandidates(near, nearCount, touching, s.points[at]);
    return {s.points[at], nearCount};
}

// Ближайшие точки двух скрещённых рёбер: на прямых p + s d, отрезками они ограничены здесь же.
inline void closestOnEdges(Vector3 p1, Vector3 d1, Vector3 p2, Vector3 d2, Vector3& on1, Vector3& on2) {
    const Vector3 r = p1 - p2;
    const Real a = d1.dot(d1);
    const Real e = d2.dot(d2);
    const Real b = d1.dot(d2);
    const Real c = d1.dot(r);
    const Real f = d2.dot(r);
    // Не ноль: параллельные рёбра сюда не попадают (SeparatingAxis.h, bestEdgePair).
    const Real denominator = a * e - b * b;
    const Real s = std::min(Real(1), std::max(Real(0), (b * f - c * e) / denominator));
    const Real t = std::min(Real(1), std::max(Real(0), (b * s + f) / e));
    on1 = p1 + s * d1;
    on2 = p2 + t * d2;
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

// Окончательная ось контакта; false — тела дальше запаса. faces — лучшая ось граней,
// если поиск оси её уже знает (sat::scanAxes, faceAxis): тот же bestFaceInA с теми же
// preference = boundary и запасом axisRoundoff, перебор граней не повторяется.
inline bool settleAxis(SeparatingAxis& axis, const TransformedView& A, const TransformedView& B, Real margin,
                       Real touching, Real boundary, const ClipScratch& scratch,
                       const SeparatingAxis* faces = nullptr) {
    // С телом, у которого наружу обращена одна грань, контакт идёт только через неё.
    if (SeparatingAxis outer; sat::outerFaceAxis(A, B, outer)) {
        if (outer.separation > margin) return false;
        axis = outer;
    }
    // Ось пары рёбер даёт одну точку. Если ось грани хуже неё меньше чем на полосу касания, грани
    // почти параллельны и касаются площадкой: все её точки уже в полосе, и удар обязан видеть их
    // все. С одной точкой он останавливал сближение только в ней, а остальная грань шла насквозь:
    // два бруска на 100 м/с входили друг в друга на 36 см. Зазор каждой точки площадки меряется
    // от плоскости грани в самой точке, поэтому точность касания от замены оси не страдает.
    if (axis.kind != SeparatingAxis::Kind::EdgePair) return true;
    Real maximum;
    const SeparatingAxis face = faces ? *faces : sat::bestFaceInA(A, B, boundary, sat::axisRoundoff(A, B), maximum);
    // Замена оправдана, когда добавляет опору в нескольких точках. При одиночном
    // касании ребра с вершиной сохраняем точную ось SAT.
    if (axis.separation - face.separation > touching) return true;
    const bool onB = face.kind == SeparatingAxis::Kind::FaceB;
    const Candidates points = clipAgainstFace(onB ? B : A, onB ? face.featureB : face.featureA, onB ? A : B, margin,
                                              touching, boundary, scratch);
    const Real resolution = 64 * kEpsilon * (A.shape.boundingRadius + B.shape.boundingRadius);
    for (int i = 1; i < points.count; ++i)
        if ((points.points[i].point - points.points[0].point).cross(face.normal).lengthSquare() >
            resolution * resolution) {
            axis = face;
            break;
        }
    return true;
}

// Точки контакта по окончательной оси axis (settleAxis), в
// осях, где заданы A и B: add(onA, onB, separation, id).
template<bool adjacent = true, class Add> void contactPoints(const TransformedView& A, const TransformedView& B,
                                                             const SeparatingAxis& axis, Real margin, Real touching,
                                                             Real boundary, const ClipScratch& scratch, Add&& add) {
    if (axis.kind == SeparatingAxis::Kind::EdgePair) {
        const HullEdge& ea = A.shape.edges[axis.featureA];
        const HullEdge& eb = B.shape.edges[axis.featureB];
        Vector3 onA, onB;
        closestOnEdges(A.vertices[ea.tail], A.vertices[ea.head] - A.vertices[ea.tail], B.vertices[eb.tail],
                       B.vertices[eb.head] - B.vertices[eb.tail], onA, onB);
        add(onA, onB, axis.separation, 0xC0000000u | std::uint32_t(axis.featureA) << 12 | std::uint32_t(axis.featureB));
        return;
    }
    // Опорная грань у A: точки лежат на грани B, на A — их проекции на плоскость опорной
    // грани. У B — наоборот, и нормаль от A к B противоположна нормали грани.
    const bool onB = axis.kind == SeparatingAxis::Kind::FaceB;
    const Candidates points = onB ? clipAgainstFace<adjacent>(B, axis.featureB, A, margin, touching, boundary, scratch)
                                  : clipAgainstFace<adjacent>(A, axis.featureA, B, margin, touching, boundary, scratch);
    for (int i = 0; i < points.count; ++i) {
        const ContactCandidate& p = points.points[i];
        if (onB)
            add(p.point, p.point + p.separation * axis.normal, p.separation, 0x40000000u | p.id);
        else
            add(p.point - p.separation * axis.normal, p.point, p.separation, p.id);
    }
}

} // namespace clip
} // namespace kp
