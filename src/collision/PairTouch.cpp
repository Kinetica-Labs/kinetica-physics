#include "PairTouch.hpp"

#include "ContactFromManifold.hpp"
#include "PairCulling.hpp"
#include "collision/contact_patch/BoxPatch.hpp"
#include "collision/contact_patch/FacetPatch.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"

#include <algorithm>
#include <limits>

namespace kp {
namespace {

// Решатель останавливает тела у плоскости касания и на подшаг вперёд, поэтому путь смотрят немного дальше кадра.
constexpr Real kPathAhead = Real(1.25); // кадров

// Тела ещё врозь, но плоскость касания остановит их уже в этом кадре.
bool wouldStrike(const Contact& contact, const PairMotion& motion) {
    Real gap = std::numeric_limits<Real>::infinity();
    for (size_t k = 0; k < contact.pointCount; ++k) gap = std::min(gap, Real(contact.points[k].separation));
    return gap > kContactDistance && kPathAhead * -toReal(contact.normal).dot(motion.shift) > gap;
}

// Встретятся ли шары радиусов, сумма которых reach, если центры идут по прямой: расстояние между ними
// d + t s, t от 0 до 1, и |d + t s| = reach — квадратное уравнение по t. normal — единичная линия центров от a к b
// в миг встречи; уже пересекающиеся шары встречаются в начале кадра.
bool movingBallsMeet(Vector3 apart, Vector3 closing, Real reach, Vector3& normal) {
    const Real outside = apart.lengthSquare() - reach * reach;
    Real time = 0;
    if (outside > 0) {
        const Real along = apart.dot(closing);
        const Real speed = closing.lengthSquare();
        const Real discriminant = along * along - speed * outside;
        if (!(along < 0) || discriminant < 0) return false;
        time = (-along - rootOf(discriminant)) / speed;
        if (time > 1) return false;
    }
    const Vector3 atMeeting = apart + time * closing;
    const Real distance = atMeeting.length();
    if (!(distance > kEpsilon)) return false;
    normal = (1 / distance) * atMeeting;
    return true;
}

} // namespace

bool PairTouch::findPoints(Pair& pair, const Contact* previous, Contact& contact) const {
    const PlacedPart& a = placement.parts[pair.partA];
    const PlacedPart& b = placement.parts[pair.partB];
    const PairMotion motion{b.shift - a.shift, a.rotationShift + b.rotationShift, kSpeculativeDistance};
    const bool isStoppedLater = isPathChecked(pair);
    // Звено цепи за кадр успевает развернуться, и по скоростям начала кадра о сближении звеньев не судят.
    const bool mayTurnBack = isLinked(pair.partA) && isLinked(pair.partB);

    const Real reach =
        kSpeculativeDistance + (isStoppedLater ? Real(0) : motion.shift.length() + motion.rotationShift);
    Real separationBound = 0; // м: на столько тела разошлись, если касания нет
    const Within within{reach + kContactDistance, isStoppedLater || mayTurnBack ? nullptr : &motion, separationBound,
                        mayTurnBack};

    contact.key = pair.key;
    if (!collide(pair, within, previous, contact)) {
        rememberApart(pair, separationBound, placement);
        return false;
    }
    return mayTurnBack || !wouldStrike(contact, motion) || !passesBy(pair, motion);
}

// Быстрое тело у неподвижного остановит проверка пути (ContactSearch::sweepFraction), а площадка издали дала бы удар в
// воздухе. Против подвижного проверки пути нет: в падающем столбике куб иначе входил в остановленный под ним куб.
//
// Нет её и у быстрого тела на сочленении: конец кадра остановил бы его одного, сосед шёл бы дальше, и сочленение
// рвалось бы на длину недоделанного пути. Сочленение самой опоры не в счёт: за неё держится нить мыши в окне, и тогда
// без проверки пути остались бы все тела над полом.
bool PairTouch::isPathChecked(const Pair& pair) const {
    const PlacedPart& a = placement.parts[pair.partA];
    const PlacedPart& b = placement.parts[pair.partB];
    return (a.isFast && b.isFixed && !isLinked(pair.partA)) || (b.isFast && a.isFixed && !isLinked(pair.partB));
}

// Разминутся ли части. Плоскость касания взята в начале кадра: мяч, летящий над самым кубом, видит у его угла
// плоскость, стоящую наискось поперёк пути, и отскочил бы от воздуха.
//
// Часть b проходит свой путь относительно a. Между ближайшими точками стоит плоскость, разделяющая части: пока не
// пройден зазор вдоль её нормали, встречи нет, и на столько можно продвинуться (TimeOfImpact.hpp). Если вдоль неё
// части больше не сближаются, они уже не сойдутся. Поворот в путь не входит: части, которые прошли бы ближе
// rotationShift, разминувшимися не считаются.
bool PairTouch::passesBy(const Pair& pair, const PairMotion& motion) const {
    constexpr int kMaxAdvances = 25;
    const Body& a = placement.proxies[pair.partA];
    const Body& b = placement.proxies[pair.partB];
    const Real nearest = kContactDistance + motion.rotationShift; // м: ближе — встреча
    Transform pose = b.shapePose();
    Real passed = 0; // кадров
    for (int i = 0; i < kMaxAdvances && passed < kPathAhead; ++i) {
        pose.position = b.shapePose().position + passed * motion.shift;
        const ClosestPoints gap = closestPoints(*a.shape, a.shapePose(), *b.shape, pose);
        if (gap.coresOverlap || gap.distance <= Real(1.5) * nearest) return false;
        const Real closing = -gap.normal.dot(motion.shift);
        if (!(closing > 0)) return true;
        passed += (gap.distance - nearest) / closing;
    }
    return passed >= kPathAhead;
}

// Расчёт касания по виду форм: бруски и круглые тела — короткими путями, прочее — общим поиском.
bool PairTouch::collide(Pair& pair, const Within& within, const Contact* previous, Contact& contact) const {
    const PlacedPart& a = placement.parts[pair.partA];
    const PlacedPart& b = placement.parts[pair.partB];
    if (a.isBox() && b.isBox()) {
        if (!collideBoxes(a, b, within, previous, contact)) return false;
        contact.pinnedA = true;
        contact.pinnedB = true;
        return true;
    }

    const ShapedPart shapeA{a, placement.shapes[pair.partA].core};
    const ShapedPart shapeB{b, placement.shapes[pair.partB].core};
    const bool isOnFacet = shapeA.core.facet || shapeB.core.facet;
    const TouchResult result =
        isOnFacet ? collideOnFacet(shapeA, shapeB, within, boundary, previous, pair.simplexCache, contact)
                  : collideRound(shapeA, shapeB, within, previous, pair.simplexCache, contact);
    if (result == TouchResult::Apart) return false;
    return result == TouchResult::Touching || collideGeneral(pair, within, previous, contact);
}

// Общий поиск по самим формам (examineIncidentPair), когда короткие пути ответа не дали.
bool PairTouch::collideGeneral(Pair& pair, const Within& within, const Contact* previous, Contact& contact) const {
    const Body& a = placement.proxies[pair.partA];
    const Body& b = placement.proxies[pair.partB];
    if (const Real distance = sphereGap(a, b); distance > within.maxSeparation) {
        within.separationBound = distance;
        return false;
    }

    const Real reach = within.maxSeparation - kContactDistance;
    Real provenGap = 0;
    auto found = examineIncidentPair(a, b, reach, boundary, &provenGap,
                                     {&pair.axisCache, &pair.simplexCache, within.motion});
    if (!found) {
        within.separationBound = provenGap;
        return false;
    }
    found->a = pair.key[0];
    found->b = pair.key[1];
    found->partA = pair.key[2];
    found->partB = pair.key[3];
    fillFromManifold(contact, *found, bodies[size_t(pair.key[0])], bodies[size_t(pair.key[1])], previous);
    return contact.pointCount > 0;
}

bool PairTouch::ballsMeet(const Pair& pair, Vector3& normal) const {
    const PlacedPart& a = placement.parts[pair.partA];
    const PlacedPart& b = placement.parts[pair.partB];
    if (!(a.isFast || b.isFast) || placement.contactProperties[pair.partA].isStatic ||
        placement.contactProperties[pair.partB].isStatic)
        return false;

    // Насквозь за кадр проходит лишь пара, чей относительный сдвиг больше толщины тоньше из двух частей: падающий
    // столбик и стопка в ограничении шара не нуждаются, и оно только удваивало бы их касания.
    const Real radiusA = placement.shapes[pair.partA].inscribedRadius;
    const Real radiusB = placement.shapes[pair.partB].inscribedRadius;
    const Vector3 closing = b.shift - a.shift;
    return closing.length() > 2 * std::min(radiusA, radiusB) &&
           movingBallsMeet(b.centre - a.centre, closing, radiusA + radiusB, normal);
}

void PairTouch::fillBallContact(const Pair& pair, Vector3 normal, Contact& contact) const {
    const PlacedPart& a = placement.parts[pair.partA];
    const PlacedPart& b = placement.parts[pair.partB];
    const Real radiusA = placement.shapes[pair.partA].inscribedRadius;
    const Real radiusB = placement.shapes[pair.partB].inscribedRadius;
    contact.key = pair.key;
    contact.normal = toFloat(normal);
    contact.pointCount = 1;
    contact.points[0] = {toFloat(radiusA * normal + a.arm), toFloat(-radiusB * normal + b.arm),
                         float((b.centre - a.centre).dot(normal) - radiusA - radiusB), 0};
    contact.pinnedA = true;
    contact.pinnedB = true;
    setMaterial(pair, contact);
    contact.friction = 0;
}

void PairTouch::setMaterial(const Pair& pair, Contact& contact) const {
    const ContactProperties& a = placement.contactProperties[pair.partA];
    const ContactProperties& b = placement.contactProperties[pair.partB];
    contact.friction = rootOf(a.friction * b.friction);
    contact.restitution = std::max(a.restitution, b.restitution);
    contact.isDynamicA = !a.isStatic;
    contact.isDynamicB = !b.isStatic;
}

} // namespace kp
