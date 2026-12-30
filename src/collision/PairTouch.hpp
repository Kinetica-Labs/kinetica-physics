#pragma once
// Касание одной пары частей: есть ли оно в этом кадре, где его точки и какое у него трение.

#include "Neighbours.hpp"
#include "PartPlacement.hpp"
#include "collision/contact_patch/PatchPoint.hpp"
#include "collision/narrowphase/Contact.hpp"

namespace kp {

struct PairTouch {
    using Pair = Neighbours::Pair;

    const std::vector<Body>& bodies;
    const PartPlacement& placement;
    const std::vector<char>& isLinkedBody; // по телам: держит ли его сочленение; пусто, если сочленений нет
    Real boundary;                         // м: точка ближе этого к краю грани считается лежащей на нём

    // Точки касания пары в этом кадре; previous — её касание в прошлом кадре или nullptr. false — касания нет.
    //
    // Касание нужно, если зазор меньше kSpeculativeDistance плюс сближение пары за кадр: иначе быстрое тело вошло бы
    // в опору, не получив площадки. Кого останавливает проверка пути, тому площадка издали не нужна (isPathChecked).
    bool findPoints(Pair& pair, const Contact* previous, Contact& contact) const;

    // Встретятся ли за кадр вписанные шары двух частей; normal — единичная линия центров от a к b в миг встречи.
    //
    // Идея Bullet (btDiscreteDynamicsWorld::createPredictiveContactsInternal): вписанные шары не пересекаются ни при
    // каком повороте, поэтому их встреча — законное ограничение, даже когда грани и рёбра площадки ещё далеко.
    bool ballsMeet(const Pair& pair, Vector3& normal) const;
    // Касание вписанных шаров: одна точка без трения, зазор — в начале кадра вдоль normal. Плечи обеих точек идут
    // вдоль normal, момента нет. Лежит рядом с настоящим касанием пары, под тем же ключом.
    void fillBallContact(const Pair& pair, Vector3 normal, Contact& contact) const;

    // Трение — среднее геометрическое, упругость — большая из двух.
    void setMaterial(const Pair& pair, Contact& contact) const;

private:
    bool isLinked(int part) const {
        return !isLinkedBody.empty() && isLinkedBody[size_t(placement.owners[size_t(part)].first)];
    }
    bool isPathChecked(const Pair& pair) const;
    bool passesBy(const Pair& pair, const PairMotion& motion) const;
    bool collide(Pair& pair, const Within& within, const Contact* previous, Contact& contact) const;
    bool collideGeneral(Pair& pair, const Within& within, const Contact* previous, Contact& contact) const;
};

} // namespace kp
