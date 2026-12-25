// Контакт кусков со скруглённой формой — шар (ядро — точка) и капсула (ядро — отрезок вдоль оси Y) плюс радиус, как у CPU
// (HullVsRoundAlgorithm, RoundVsRoundAlgorithm): расстояние ядер — тот же GJK (closestPointsOf), что у CPU. Капсула, лежащая
// вдоль грани многогранника, касается её отрезком: концы отрезка, отсечённого сторонами грани (b3CollideCapsuleAndHull у Box3D);
// капсула вдоль капсулы — концы общего участка (RoundVsRoundAlgorithm::tubeContacts). Иначе точка одна — ближайшие точки.
// Включается в CubeManifolds.cu.

namespace {

constexpr kp::Real kAlongFace = kp::Real(0.99); // косинус угла нормали грани с нормалью контакта, при котором капсула лежит на грани
constexpr kp::Real kFlatAxis = kp::Real(0.2);   // синус наклона оси капсулы к грани, до которого она касается грани отрезком

__device__ bool isRound(const kp::ShapeData& shape) { return shape.kind == kp::ShapeKind::Point || shape.kind == kp::ShapeKind::Segment; }

// Ядро скруглённой формы в мире: концы отрезка (у точки — оба в центре).
struct Core {
    kp::Vector3 from, to;
    kp::Real radius;
};

__device__ Core coreOf(const kp::ShapeData& shape, const kp::Transform& pose) {
    const kp::Real h = shape.kind == kp::ShapeKind::Segment ? shape.halfLength : kp::Real(0);
    return {pose.point({0, -h, 0}), pose.point({0, h, 0}), shape.radius};
}

__device__ void addPoint(kp::gpu::HullContact& contact, kp::Vector3 onA, kp::Vector3 onB, kp::Real separation, std::uint32_t id) {
    if (contact.count < kp::gpu::HullContact::kPoints)
        contact.onA[contact.count] = onA, contact.onB[contact.count] = onB, contact.separation[contact.count] = separation, contact.id[contact.count] = id;
    ++contact.count;
}

// Нормаль грани f в мире и её высота над гранью: n · (x − центр) = offset.
__device__ kp::Real heightOver(const kp::HullView& hull, const kp::Transform& pose, int f, kp::Vector3 x) {
    return pose.direction(hull.faces[f].normal).dot(x - pose.position) - hull.faces[f].offset;
}

// Часть ядра над гранью f — отрезок, отсечённый плоскостями её сторон, — точками контакта с гранью (нормаль грани n): у каждого конца
// высота над гранью h, зазор h − r. Точки с зазором больше margin не берутся. false — над гранью ядра нет.
__device__ bool clipOnFace(const kp::HullView& hull, const kp::Transform& pose, int f, const Core& core, kp::Real margin, kp::gpu::HullContact& contact) {
    const kp::HullFace& face = hull.faces[f];
    const kp::Vector3 n = pose.direction(face.normal);
    kp::Vector3 centre;
    for (int k = 0; k < face.count; ++k) centre += pose.point(hull.vertices[hull.loops[face.first + k]]);
    centre = (kp::Real(1) / kp::Real(face.count)) * centre;
    kp::Real enter = 0, leave = 1;
    const kp::Vector3 along = core.to - core.from;
    for (int k = 0; k < face.count && enter <= leave; ++k) {
        const kp::Vector3 v = pose.point(hull.vertices[hull.loops[face.first + k]]), w = pose.point(hull.vertices[hull.loops[face.first + (k + 1) % face.count]]);
        kp::Vector3 side = (w - v).cross(n);
        if (side.dot(centre - v) > 0) side = -1 * side; // наружу от грани при любом обходе
        const kp::Real start = side.dot(core.from - v), rate = side.dot(along); // внутри: start + t rate ≤ 0
        if (rate == 0 && start > 0) return false;
        if (rate > 0 && -start / rate < leave) leave = -start / rate;
        if (rate < 0 && -start / rate > enter) enter = -start / rate;
    }
    if (enter > leave) return false;
    contact.normal = n, contact.count = 0;
    for (const kp::Real t : {enter, leave}) {
        const kp::Vector3 x = core.from + t * along;
        const kp::Real h = heightOver(hull, pose, f, x);
        if (h - core.radius <= margin && (t == enter || (leave - enter) * along.length() > kp::Real(1e-6))) addPoint(contact, x - h * n, x - core.radius * n, h - core.radius, 1 + std::uint32_t(t == leave));
    }
    return contact.count > 0;
}

// Грань многогранника, нормаль которой ближе всего к n, и косинус угла между ними.
__device__ int faceAlong(const kp::HullView& hull, const kp::Transform& pose, kp::Vector3 n, kp::Real& cosine) {
    int best = 0;
    cosine = -2;
    for (int f = 0; f < hull.faceCount; ++f)
        if (const kp::Real c = pose.direction(hull.faces[f].normal).dot(n); c > cosine) cosine = c, best = f;
    return best;
}

// Ядро вошло в многогранник: грань, вдоль нормали которой ядро вошло меньше всего (разделяющая ось по нормалям граней), и точки на
// ней; без части ядра над гранью — самая глубокая точка ядра.
__device__ void deepOnHull(const kp::HullView& hull, const kp::Transform& pose, const Core& core, kp::Real margin, kp::gpu::HullContact& contact) {
    int face = 0;
    kp::Real best = -std::numeric_limits<kp::Real>::infinity();
    kp::Vector3 deepest;
    for (int f = 0; f < hull.faceCount; ++f) {
        const kp::Real a = heightOver(hull, pose, f, core.from), b = heightOver(hull, pose, f, core.to);
        if ((a < b ? a : b) > best) best = a < b ? a : b, face = f, deepest = a < b ? core.from : core.to;
    }
    if (clipOnFace(hull, pose, face, core, margin, contact)) return;
    const kp::Vector3 n = pose.direction(hull.faces[face].normal);
    contact.normal = n, contact.count = 0;
    addPoint(contact, deepest - best * n, deepest - core.radius * n, best - core.radius, 0);
}

// Многогранник A и скруглённая форма B; нормаль — от A к B.
__device__ void hullRoundOf(const kp::gpu::HullArrays& hulls, int hullShape, const kp::Transform& A, int roundShape, const kp::Transform& B, kp::Real margin,
                            kp::gpu::HullContact& contact) {
    const kp::HullView hull = hullOf(hulls, hullShape);
    const Core core = coreOf(hulls.shapes[roundShape], B);
    const kp::ClosestPoints c = kp::closestPointsOf(hulls.shapes[hullShape], hulls.vertices, A, hulls.shapes[roundShape], hulls.vertices, B, margin);
    if (c.coresOverlap) return deepOnHull(hull, A, core, margin, contact);
    if (c.beyond || c.distance > margin) return;
    kp::Real cosine;
    const int face = faceAlong(hull, A, c.normal, cosine);
    const kp::Vector3 axis = core.to - core.from;
    const kp::Real sine = axis.dot(A.direction(hull.faces[face].normal));
    if (cosine >= kAlongFace && sine * sine <= kFlatAxis * kFlatAxis * axis.lengthSquare() && axis.lengthSquare() > 0 && clipOnFace(hull, A, face, core, margin, contact)) return;
    contact.normal = c.normal, contact.count = 0;
    addPoint(contact, c.onA, c.onB, c.distance, 0);
}

// Точка x оси капсулы upper над осью капсулы lower (прямой через from, to): точки на поверхностях и зазор, как above у CPU.
__device__ void addAbove(const Core& lower, const Core& upper, kp::Vector3 x, kp::Real margin, kp::Real least, std::uint32_t id, kp::gpu::HullContact& contact) {
    const kp::Vector3 axis = lower.to - lower.from;
    const kp::Vector3 nearest = lower.from + (axis.dot(x - lower.from) / axis.lengthSquare()) * axis, gap = x - nearest;
    const kp::Real distance = gap.length();
    if (distance == 0) return;
    const kp::Vector3 away = (1 / distance) * gap;
    const kp::Real separation = distance - lower.radius - upper.radius;
    if (separation <= margin && separation >= least - kp::Real(1e-9)) addPoint(contact, nearest + lower.radius * away, x - upper.radius * away, separation, id);
}

// Две скруглённые формы: ближайшие точки; две капсулы, лежащие почти вдоль друг друга, — ещё концы общего участка их осей.
__device__ void roundRoundOf(const kp::gpu::HullArrays& hulls, int shapeA, const kp::Transform& A, int shapeB, const kp::Transform& B, kp::Real margin,
                             kp::gpu::HullContact& contact) {
    const kp::ClosestPoints c = kp::closestPointsOf(hulls.shapes[shapeA], hulls.vertices, A, hulls.shapes[shapeB], hulls.vertices, B, margin);
    if (c.coresOverlap || c.beyond || c.distance > margin) return;
    contact.normal = c.normal;
    addPoint(contact, c.onA, c.onB, c.distance, 0);
    const Core a = coreOf(hulls.shapes[shapeA], A), b = coreOf(hulls.shapes[shapeB], B);
    const kp::Vector3 axisA = a.to - a.from, axisB = b.to - b.from;
    const kp::Real lengths = axisA.lengthSquare() * axisB.lengthSquare(), dot = axisA.dot(axisB);
    if (lengths == 0 || dot * dot < kAlongFace * kAlongFace * lengths) return;
    const kp::Real s0 = axisA.dot(b.from - a.from) / axisA.lengthSquare(), s1 = axisA.dot(b.to - a.from) / axisA.lengthSquare(); // концы B по оси A, 0…1
    const kp::Real enter = (s0 < s1 ? s0 : s1) > 0 ? (s0 < s1 ? s0 : s1) : 0, leave = (s0 > s1 ? s0 : s1) < 1 ? (s0 > s1 ? s0 : s1) : 1;
    if (enter >= leave) return;
    for (const kp::Real s : {enter, leave}) { // точка оси B над точкой s оси A
        const kp::Real t = (s - s0) / (s1 - s0);
        addAbove(a, b, b.from + t * axisB, margin, c.distance, 1 + std::uint32_t(s == leave), contact);
    }
}

// Пара, где хотя бы один кусок скруглён: площадка в contact (нормаль от A к B).
__device__ void roundContactOf(const kp::gpu::HullArrays& hulls, int shapeA, const kp::Transform& A, int shapeB, const kp::Transform& B, kp::Real margin,
                               kp::gpu::HullContact& contact) {
    contact.count = 0, contact.faceOnB = false;
    if (!isRound(hulls.shapes[shapeA])) return hullRoundOf(hulls, shapeA, A, shapeB, B, margin, contact);
    if (isRound(hulls.shapes[shapeB])) return roundRoundOf(hulls, shapeA, A, shapeB, B, margin, contact);
    hullRoundOf(hulls, shapeB, B, shapeA, A, margin, contact);
    contact.normal = -1 * contact.normal;
    const int n = contact.count < kp::gpu::HullContact::kPoints ? contact.count : kp::gpu::HullContact::kPoints;
    for (int k = 0; k < n; ++k) {
        const kp::Vector3 onA = contact.onB[k];
        contact.onB[k] = contact.onA[k], contact.onA[k] = onA;
    }
}

} // namespace
