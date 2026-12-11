#include <collision/narrowphase/HullVsHullAlgorithm.h>

#include <collision/narrowphase/HullClip.h>
#include <collision/narrowphase/Sat.h>
#include <collision/narrowphase/TransformedHull.h>
#include <math/StepMemory.h>

namespace kp {
namespace {

// Рабочий массив отсечения из запаса шага без заполнения: его пишет само отсечение, а нули в двух массивах точек и двух массивах номеров
// (по три вершины самой крупной оболочки на точку — у оболочек в 86 вершин 22 КБ) стоили на каждой паре заметной доли её поиска.
template <class T> class Uninitialized {
public:
    explicit Uninitialized(size_t count) : data_(static_cast<T*>(StepMemory::take(count * sizeof(T)))) {}
    ~Uninitialized() { StepMemory::give(data_); }
    Uninitialized(const Uninitialized&) = delete;
    Uninitialized& operator=(const Uninitialized&) = delete;
    T* data() const { return data_; }

private:
    T* data_;
};

// Тела вошли друг в друга глубже запаса boundary (на столько ось грани предпочитается паре рёбер и обрезка терпит совпадающие рёбра),
// а обрезка по контуру опорной грани не оставила точек: контакт у края грани, где ось выбрана гранью. Без точки такая пара не
// расталкивалась вовсе и стояла в перекрытии (куча из 64 составных тел: до 16 мм). Точка — самая глубокая вершина вошедшего тела вдоль
// оси: её зазор — зазор оси, и тела расходятся по оси наименьшего проникновения. Как точки обрезки (HullClip.h, contactPoints): у грани
// A точка лежит на B, у грани B — на A. У призмы рельефа (outerFace) контакт идёт только через наружную грань, и запасной точки нет.
void addDeepestVertex(const TransformedView& A, const TransformedView& B, const SeparatingAxis& axis, const Transform& poseA, ContactManifold& manifold) {
    const bool onB = axis.kind == SeparatingAxis::Kind::FaceB;
    const TransformedView& incident = onB ? A : B;
    const Vector3 into = onB ? axis.normal : -1 * axis.normal; // внутрь опорного тела
    int deepest = 0;
    Real most = incident.vertices[0].dot(into);
    for (int i = 1; i < incident.shape.vertexCount; ++i)
        if (const Real along = incident.vertices[i].dot(into); along > most) most = along, deepest = i;
    const Vector3 vertex = incident.vertices[deepest];
    const std::uint32_t id = clip::vertexId(deepest);
    if (onB) {
        const Vector3 n = B.normals[axis.featureB];
        const Real separation = n.dot(vertex - B.pointOnFace(axis.featureB));
        manifold.add({poseA.point(vertex), poseA.point(vertex + separation * axis.normal), separation, 0x40000000u | id});
    } else {
        const Real separation = axis.normal.dot(vertex - A.pointOnFace(axis.featureA));
        manifold.add({poseA.point(vertex - separation * axis.normal), poseA.point(vertex), separation, id});
    }
}

} // namespace

ContactManifold HullVsHullAlgorithm::clipFaces(const ConvexHull& a, const Transform& poseA, const ConvexHull& b, const Transform& poseB, Real margin, Real touching, Real boundary) {
    return clip<true>(a, poseA, b, poseB, margin, touching, boundary, false, std::numeric_limits<Real>::infinity());
}

template <bool adjacent>
ContactManifold HullVsHullAlgorithm::clip(const ConvexHull& a, const Transform& poseA, const ConvexHull& b, const Transform& poseB, Real margin, Real touching, Real boundary,
                                          bool pushOut, Real distance) {
    // Рабочие массивы поиска (таблицы осей, точки отсечения) отдаются сразу после пары: следующая пара берёт ту же, ещё горячую
    // память, а не сдвигает запас шага дальше. Ответ — ContactManifold — в запасе не лежит.
    const StepMemory::Scope scope;
    ContactManifold manifold;
    // Как и разделяющая ось, работа идёт в осях тела A; в мир переводится ответ.
    const TransformedHull A(a), B(b, poseA.relative(poseB));
    SeparatingAxis axis, faces;
    if (!findContactAxis(A, B, margin, boundary, axis, &faces, distance)) return manifold;
    const int capacity = clipCapacity(A.view.shape, B.view.shape);
    const size_t points = size_t(capacity);
    const Uninitialized<ContactCandidate> first(points), second(points);
    const Uninitialized<int> firstOf(points), secondOf(points);
    const ClipScratch scratch{{first.data(), second.data()}, {firstOf.data(), secondOf.data()}, capacity};
    if (!clip::settleAxis(axis, A.view, B.view, margin, touching, boundary, scratch, &faces)) return manifold;
    manifold.normal = poseA.direction(axis.normal);
    manifold.faceOnB = axis.kind == SeparatingAxis::Kind::FaceB;
    clip::contactPoints<adjacent>(A.view, B.view, axis, margin, touching, boundary, scratch, [&](Vector3 onA, Vector3 onB, Real separation, std::uint32_t id) {
        manifold.add({poseA.point(onA), poseA.point(onB), separation, id});
    });
    if (pushOut && manifold.count == 0 && axis.separation < -boundary && axis.kind != SeparatingAxis::Kind::EdgePair && a.outerFace < 0 && b.outerFace < 0)
        addDeepestVertex(A.view, B.view, axis, poseA, manifold);
    return manifold;
}

ContactManifold HullVsHullAlgorithm::collide(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB, const ClosestPoints& closest, Real margin,
                                             Real touching, Real boundary) const {
    return collideHulls<true>(a, poseA, b, poseB, closest, margin, touching, boundary);
}

ContactManifold HullVsHullAlgorithm::incidentPatch(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB,
                                                  const ClosestPoints& closest, Real margin, Real touching, Real boundary) {
    return collideHulls<false>(a, poseA, b, poseB, closest, margin, touching, boundary);
}

template <bool adjacent>
ContactManifold HullVsHullAlgorithm::collideHulls(const ConvexShape& a, const Transform& poseA, const ConvexShape& b, const Transform& poseB,
                                                const ClosestPoints& closest, Real margin, Real touching, Real boundary) {
    const ConvexHull &hullA = *a.hull(), &hullB = *b.hull();
    ContactManifold manifold = clip<adjacent>(hullA, poseA, hullB, poseB, margin, touching, boundary, true, closest.coresOverlap ? Real(0) : closest.distance);
    // Отсечение граней даёт точки, только когда грани перекрываются в плане. Если тела
    // касаются вершиной или ребром в стороне от грани, отсечение не оставляет ни одной точки,
    // хотя касание есть; тогда контакт — ближайшие точки, как у скруглённых форм.
    if (manifold.count > 0 || closest.coresOverlap) return manifold;
    // У призмы рельефа запасного контакта «ближайшими точками» нет: рядом со швом ближайшие
    // точки — ребро бруска и боковое ребро призмы, нормаль между ними почти горизонтальна,
    // и такой контакт останавливал бы брусок, подъезжающий к шву.
    if (hullA.outerFace >= 0 || hullB.outerFace >= 0) return manifold;
    if (closest.distance > margin) return manifold;
    manifold.normal = closest.normal;
    manifold.roundA = a.radius, manifold.roundB = b.radius;
    manifold.add({closest.onA, closest.onB, closest.distance, 0});
    return manifold;
}

} // namespace kp
