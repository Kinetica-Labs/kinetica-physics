// Расстановка частей тел в начале кадра (PartPlacement.hpp). Для каждого тела: форма и место его частей, их
// поза в мире, сдвиг тела за кадр по скорости, рамки для отсева пар и две отметки — «вход поиска прежний до
// бита» и «тело стоит». Неподвижное тело, которое никто не двигает, сверяется с прошлым кадром одной записью
// и дальше не читается: у рельефа тысячи частей.

#include "PartPlacement.hpp"
#include "BodyPath.hpp"
#include "SealedFaces.hpp"
#include "body/BodyState.hpp"
#include "math/ForceInline.hpp"
#include "threads/FrameScheduler.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace kp {
namespace {

constexpr size_t kPlacementJobs = 32;    // на столько заданий делятся тела при расстановке потоками
constexpr Real kFloatError = Real(3e-7); // доля координаты: ошибка округления рамки отсева до float
constexpr Real kFacetLever = Real(1e4);  // м: условное плечо поворота рельефа, заведомо дальше любого соседа


// Место части в теле: у составного тела своё у каждой части, у простого — общее, если задано.
Transform placementOf(const Body& body, int partNumber) {
    if (body.parts) return (*body.parts)[partNumber].placement;
    return body.placed ? body.placement : Transform{};
}

// Вход поиска у части: до флагов лежат одни числа без пустот, и сравниваются они побайтно.
bool sameInput(const PlacedPart& a, const PlacedPart& b) {
    static_assert(offsetof(PlacedPart, isFixed) == 23 * sizeof(Real));
    return std::memcmp(&a, &b, offsetof(PlacedPart, isFixed)) == 0 && a.isFixed == b.isFixed && a.isFast == b.isFast &&
           a.compound == b.compound;
}

// На сколько путь быстрой части за кадр раздувает её рамку в дереве с каждой стороны по каждой оси, м: поворот —
// со всех сторон, сдвиг — в обе, чтобы центр рамки остался центром части и разбиение дерева (ShapeTree::Rebuild)
// не зависело от скорости. У медленной части ноль.
Vector3 growthOf(const PlacedPart& part) {
    if (!part.isFast) return {};
    return {abs(part.shift.x) + part.rotationShift, abs(part.shift.y) + part.rotationShift,
            abs(part.shift.z) + part.rotationShift};
}

// Часть в осях мира: поза, плечо от центра масс тела, оси и размеры бруска — у прочих форм размеров нет.
PlacedPart partInWorld(const Body& proxy, const ConvexHull* hull, const Transform& pose, Vector3 bodyCentre,
                       const PlacedPart& motion) {
    const Vector3* boxHalf = hull ? hull->boxHalf() : nullptr;
    PlacedPart placed = motion;
    placed.centre = pose.position;
    placed.arm = pose.position - bodyCentre;
    placed.setAxes(pose);
    placed.halfExtents = boxHalf ? *boxHalf : Vector3{};
    placed.boundingRadius = boxHalf ? boxHalf->length() : proxy.boundingRadius();
    return placed;
}

} // namespace

bool PartPlacement::place(const std::vector<Body>& bodies, const BodyStates& states, Real dt, FrameScheduler* task) {
    resize(bodies);
    const Changes changes = placeBodies(bodies, states, dt, task);
    hasCompound = changes.hasCompound;
    if (m_layoutChanged || changes.fixedChanged) sealFaces();
    if (!changes.reshaped && !m_layoutChanged) return false;
    tree.reset(proxies, owners);
    for (size_t k = 0; k < parts.size(); ++k) // reset строит рамки без пути, быстрым частям он задаётся сразу
        if (parts[k].isFast) tree.update(int(k), proxies[k], growthOf(parts[k]));
    return true;
}

// Закрытые грани неподвижных брусков считаются заново; тело, у которого отметка изменилась, ищет касания заново.
void PartPlacement::sealFaces() {
    for (const int part : sealCoveredFaces(parts)) isInputUnchanged[size_t(owners[size_t(part)].first)] = 0;
}

void PartPlacement::halt(int body) {
    for (int k = firstPart[size_t(body)]; k < firstPart[size_t(body) + 1]; ++k) {
        PlacedPart& part = parts[k];
        part.shift = {};
        part.rotationShift = 0;
        part.isFast = false;
        updateCoarseBox(size_t(k));
    }
}

void PartPlacement::forgetBody(int body) {
    if (size_t(body) + 1 >= firstPart.size()) return; // тело добавлено и убрано между шагами
    for (int k = firstPart[size_t(body)]; k < firstPart[size_t(body) + 1]; ++k) shapes[size_t(k)].shape = nullptr;
    m_fixedBodies[size_t(body)] = {};
}

Real PartPlacement::rotationShiftOf(int body, const Body& at, Vector3 turn) const {
    const PartShape& part = shapes[firstPart[size_t(body)]];
    if (part.core.hull || at.parts)
        return boxRotationShift(at.orientation.rotateInverse(turn), bodyExtents[size_t(body)].halfExtents).length();

    const Vector3 arm = at.orientation.rotate(part.local.position);
    const Vector3 axis = at.orientation.rotate(part.local.orientation.rotate({0, 1, 0}));
    const Real reach = sqrt(part.core.halfLength * part.core.halfLength + part.core.coreRadius * part.core.coreRadius);
    return turn.cross(arm).length() + reach * turn.cross(axis).length();
}

void PartPlacement::resize(const std::vector<Body>& bodies) {
    size_t partCount = 0;
    firstPart.resize(bodies.size() + 1);
    for (size_t i = 0; i < bodies.size(); ++i) {
        firstPart[i] = int(partCount);
        if (bodies[i].shape) partCount += size_t(bodies[i].partCount());
    }
    firstPart.back() = int(partCount);
    m_layoutChanged = owners.size() != partCount;

    owners.resize(partCount, {-1, -1});
    proxies.resize(partCount);
    shapes.resize(partCount);
    parts.resize(partCount);
    coarseBoxes.resize(partCount);
    contactProperties.resize(partCount);
    rotationPath.resize(partCount, 0);

    bodyExtents.resize(bodies.size());
    rotationSinceLastFrame.resize(bodies.size());
    m_fixedBodies.resize(bodies.size());
    isInputUnchanged.assign(bodies.size(), 0);
    isStationary.assign(bodies.size(), 0);
    isReshaped.assign(bodies.size(), 0);
}

// Тела делятся на блоки, блоки идут по потокам, и отметки об изменениях складываются.
PartPlacement::Changes PartPlacement::placeBodies(const std::vector<Body>& bodies, const BodyStates& states, Real dt,
                                                  FrameScheduler* task) {
    const bool parallel = task && shouldRunParallel(proxies.size(), kParallelBodies);
    const size_t grain = parallel ? (bodies.size() + kPlacementJobs - 1) / kPlacementJobs
                                  : std::max(bodies.size(), size_t(1));
    std::array<Changes, kPlacementJobs> changesOfBlock{};
    const auto placeBlock = [&](size_t block) {
        Changes changes;
        for (size_t i = block * grain; i < std::min((block + 1) * grain, bodies.size()); ++i)
            placeBody(int(i), bodies[i], states[i], dt, changes);
        changesOfBlock[block] = changes;
    };
    if (parallel)
        StageRunner{task}.runJobs(FrameStage::Shapes, (bodies.size() + grain - 1) / grain, placeBlock);
    else
        placeBlock(0);

    Changes total;
    for (const Changes& changes : changesOfBlock) total.add(changes);
    return total;
}

KP_FORCE_INLINE void PartPlacement::placeBody(int id, const Body& body, const BodyState& state, Real dt,
                                              Changes& changes) {
    const size_t i = size_t(id);
    const size_t first = size_t(firstPart[i]);
    const size_t end = size_t(firstPart[i + 1]);
    if (first == end) return;
    if (isSameFixedBody(id, body)) {
        rotationSinceLastFrame[i] = {};
        isInputUnchanged[i] = 1;
        isStationary[i] = isZero(body.force) && isZero(body.torque);
        changes.hasCompound |= body.parts != nullptr;
        return;
    }

    const bool reshaped = reshape(id, body);
    const PlacedPart motion = motionOf(id, body, state, dt);
    const Quaternion orientationBefore = proxies[first].orientation;
    const bool wasFixed = parts[first].isFixed;
    bool unchanged = !reshaped;
    for (size_t k = first; k < end; ++k) unchanged &= placePart(k, body, int(k - first), motion);
    changes.fixedChanged |= !unchanged && (wasFixed || motion.isFixed);
    if (!unchanged && !m_layoutChanged)
        for (size_t k = first; k < end; ++k) tree.update(int(k), proxies[k], growthOf(parts[k]));

    rotationSinceLastFrame[i] = proxies[first].orientation * orientationBefore.conjugate();
    isReshaped[i] = reshaped;
    isInputUnchanged[i] = unchanged;
    isStationary[i] = unchanged && isZero(motion.shift) && isZero(toReal(state.angularVelocity)) &&
                      isZero(body.force) && isZero(body.torque) && !isDriven(body);
    changes.reshaped |= reshaped;
    changes.hasCompound |= motion.compound;
}

// Тело без массы, которое ничто не двигает, — то же и там же, где в прошлом кадре.
KP_FORCE_INLINE bool PartPlacement::isSameFixedBody(int id, const Body& body) {
    FixedBodySnapshot& snapshot = m_fixedBodies[size_t(id)];
    const bool isFixed = body.hasInfiniteMass() && !isDriven(body);
    if (!isFixed) {
        if (snapshot.shape || snapshot.parts) snapshot = {};
        return false;
    }
    if (!m_layoutChanged && owners[firstPart[size_t(id)]] == std::pair(id, 0) && snapshot.matches(body)) return true;
    snapshot.capture(body);
    return false;
}

// Форма и место каждой части в теле. Ответ: сменилось ли что-то; тогда пересчитываются и размеры тела.
bool PartPlacement::reshape(int id, const Body& body) {
    const size_t first = size_t(firstPart[size_t(id)]);
    const size_t end = size_t(firstPart[size_t(id) + 1]);
    bool reshaped = false;
    for (size_t k = first; k < end; ++k) reshaped |= updatePartShape(k, body, id, int(k - first));
    if (!reshaped) return false;

    BodyExtent extent;
    for (size_t k = first; k < end; ++k) {
        extent.halfExtents = larger(extent.halfExtents, shapes[k].halfExtents);
        extent.inscribedRadius = std::min(extent.inscribedRadius, shapes[k].inscribedRadius);
    }
    bodyExtents[size_t(id)] = extent;
    return true;
}

// Что тело проходит за кадр: сдвиг центра масс, сдвиг точек от поворота и признак «быстрое»: путь быстрого
// тела проверяется на удар (ContinuousCollision.cpp).
KP_FORCE_INLINE PlacedPart PartPlacement::motionOf(int id, const Body& body, const BodyState& state, Real dt) const {
    PlacedPart motion;
    motion.isFixed = body.hasInfiniteMass() && !isDriven(body);
    motion.compound = body.parts != nullptr;
    if (motion.isFixed) return motion;

    Vector3 velocity = toReal(state.linearVelocity);
    Vector3 spin = toReal(state.angularVelocity);
    if (isForced(body)) { // берётся скорость конца кадра: больше внешняя сила за кадр не прибавит
        velocity += dt * body.mass.inverseMass * body.force;
        spin += dt * body.inverseInertiaTimes(body.torque);
    }
    motion.shift = dt * velocity;
    motion.rotationShift = rotationShiftOf(id, body, dt * spin);
    motion.isFast = !body.hasInfiniteMass() &&
                    motion.shift.length() + motion.rotationShift > kFastShare * bodyExtents[size_t(id)].inscribedRadius;
    return motion;
}

// Форма части и её место в теле. Ответ: сменились ли они.
bool PartPlacement::updatePartShape(size_t partIndex, const Body& body, int id, int partNumber) {
    const std::pair<int, int> owner{id, partNumber};
    const bool movedToOtherOwner = owners[partIndex] != owner;
    owners[partIndex] = owner;

    const auto& shape = body.parts ? (*body.parts)[partNumber].shape : body.shape;
    Body& proxy = proxies[partIndex];
    if (proxy.shape != shape) proxy.shape = shape; // у неизменной формы счёт ссылок не трогается: он атомарный
    proxy.mass.inverseMass = body.mass.inverseMass;
    return shapes[partIndex].update(shape.get(), placementOf(body, partNumber)) || movedToOtherOwner;
}

// Ставит часть в мире. Ответ: весь её вход в поиск прежний до бита.
bool PartPlacement::placePart(size_t partIndex, const Body& body, int partNumber, const PlacedPart& motion) {
    Body& proxy = proxies[partIndex];
    const Transform pose = body.partPose(partNumber);
    const Quaternion orientationBefore = proxy.orientation;
    proxy.position = pose.position;
    proxy.orientation = pose.orientation;

    const ConvexHull* hull = proxy.shape ? proxy.shape->hull() : nullptr;
    PlacedPart placed = partInWorld(proxy, hull, pose, body.position, motion);
    placed.sealed = parts[partIndex].sealed; // не вход поиска: его даёт sealFaces после расстановки всех частей
    const ContactProperties properties{body.filter, float(body.friction), float(body.restitution),
                                       body.hasInfiniteMass()};
    const bool unchanged = sameInput(placed, parts[partIndex]) && properties == contactProperties[partIndex];
    if (!unchanged) {
        // Тело вращения от поворота вокруг своей оси не меняется, и его путь — поворот оси. Рельеф меряет
        // соседа в своих осях (OnFacet::spare) и дальше собственного края: плечо у него заведомо большое.
        const Real lever = shapes[partIndex].core.facet ? kFacetLever : placed.boundingRadius;
        const Real chord = hull ? rotationChord(pose.orientation, orientationBefore)
                                : (placed.axes[1] - parts[partIndex].axes[1]).length();
        rotationPath[partIndex] += lever * chord;
    }
    parts[partIndex] = placed;
    contactProperties[partIndex] = properties;
    if (!unchanged) updateCoarseBox(partIndex);
    return unchanged;
}

// Рамка отсева из позы и сдвига части: раздута на поворот за кадр, ошибку округления до float и половину
// запаса касания — у пары вместе набирается весь запас.
void PartPlacement::updateCoarseBox(size_t partIndex) {
    const PlacedPart& part = parts[partIndex];
    const Vector3 centre = part.centre;
    const Vector3 frame = part.boundsHalfExtents(part.axes);
    const Vector3 shift = part.shift;
    const Real uncertainty = part.rotationShift +
                             kFloatError * (abs(centre.x) + abs(centre.y) + abs(centre.z) + shift.length());
    const Real padding = uncertainty + (kSpeculativeDistance + kContactDistance) / 2;
    coarseBoxes[partIndex] = {
        {float(centre.x), float(centre.y), float(centre.z), 0},
        {float(frame.x + padding), float(frame.y + padding), float(frame.z + padding), float(uncertainty)},
        {float(shift.x), float(shift.y), float(shift.z), 0}};
}

} // namespace kp
