#pragma once
// Где стоят части тел в начале кадра. Основной шаг ищет касания каждый кадр заново, по позам его начала. Для
// этого о каждой выпуклой части держатся форма, поза, рамки и сдвиг за кадр, а о каждом теле — размеры и
// отметки о том, что изменилось с прошлого кадра. Часть, чей вход в поиск не изменился ни на бит, не
// пересчитывается и не двигается в дереве рамок: стоящий рельеф из тысяч частей почти ничего не стоит.

#include "body/CollisionFilter.hpp"
#include "ShapeTree.hpp"
#include "collision/narrowphase/PlacedPart.hpp"

#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace kp {

class FrameScheduler;
template<class T> struct LaneBodyState;

// Форма части и её размеры вокруг начала осей тела.
struct PartShape {
    const ConvexShape* shape = nullptr;
    Transform local;          // место части в теле
    PartCore core;            // то, что нужно проверке пары
    Real inscribedRadius = 0; // м: шар, целиком лежащий внутри части, — мерка её толщины
    Vector3 halfExtents;      // м: полуразмеры части в осях тела

    // Ответ: сменились ли форма или место части.
    bool update(const ConvexShape* next, const Transform& placement);
};

struct BodyExtent {                                          // размеры тела вокруг начала его осей
    Vector3 halfExtents;                                     // м: наибольшие полуразмеры его частей в осях тела
    Real inscribedRadius = std::numeric_limits<Real>::max(); // м: меньший из вписанных шаров его частей
};

// Рамка части для первого отсева пар (boxesApart в ContactSearch.cpp): центр, полуразмеры вдоль осей мира и сдвиг
// за кадр, м. Полуразмеры раздуты на поворот за кадр, половину запаса касания и ошибку округления до float;
// четвёртое число у half — поворот и ошибка округления без запаса. Лежит плотно и считается четвёрками:
// отсев идёт по всем соседям.
struct alignas(16) CoarseBox {
    float centre[4], half[4], shift[4];
};

// То, что касание берёт от каждой из двух своих частей.
struct ContactProperties {
    CollisionFilter filter;
    float friction = 0, restitution = 0;
    bool isStatic = false; // без массы
    bool operator==(const ContactProperties& other) const {
        return filter.marks == other.filter.marks && filter.ignores == other.filter.ignores &&
               filter.group == other.filter.group && friction == other.friction && restitution == other.restitution &&
               isStatic == other.isStatic;
    }
};

struct PartPlacement {
    using BodyStates = StepArray<LaneBodyState<float>>;

    // Ставит части всех тел по позам, скоростям и силам начала кадра за время dt. Ответ: набор форм сменился,
    // дерево построено заново и соседи, найденные по прежнему, недействительны.
    bool place(const std::vector<Body>& bodies, const BodyStates& states, Real dt, FrameScheduler* task);
    // Оставляет тело в позе начала кадра и без скорости: следующий поиск примет его за стоявшее.
    void halt(int body);
    // Забывает формы тела, и следующее на этом месте считается сменившим форму, даже если она та же.
    void forgetBody(int body);
    // На столько сдвинется поверхность тела at при повороте на малый вектор turn, м; тело вращения вокруг
    // своей оси поворачивается в себя.
    Real rotationShiftOf(int body, const Body& at, Vector3 turn) const;
    // Центр масс тела в начале кадра.
    Vector3 startPosition(int body) const {
        const PlacedPart& part = parts[firstPart[size_t(body)]];
        return part.centre - part.arm;
    }

    // Пишут place и halt, прочие читают. По частям: все части всех тел подряд.
    std::vector<std::pair<int, int>> owners; // тело и номер части в нём
    std::vector<Body> proxies;               // часть как тело: начало осей — у формы
    std::vector<PartShape> shapes;
    std::vector<PlacedPart> parts;
    std::vector<CoarseBox> coarseBoxes;
    std::vector<ContactProperties> contactProperties;
    std::vector<Real> rotationPath; // м: путь самой дальней точки части от поворотов, сумма за все кадры
    ShapeTree tree;                 // рамки частей; лист — часть
    // По телам: firstPart[i] — первая часть тела i, firstPart[i + 1] — конец его частей.
    std::vector<int> firstPart;
    std::vector<BodyExtent> bodyExtents;
    std::vector<Quaternion> rotationSinceLastFrame; // поворот тела с начала прошлого кадра
    std::vector<unsigned char> isInputUnchanged;    // вход поиска прежний до бита
    std::vector<unsigned char> isStationary;        // поза та же до бита, скорости, сила и момент — ноль
    std::vector<unsigned char> isReshaped;          // форма части или её место в теле сменились
    bool hasCompound = false;                       // есть тела из нескольких частей

private:
    // Неподвижное тело, каким его видел прошлый кадр. Формы держит сама запись: по тому же адресу не может
    // оказаться другая.
    struct FixedBodySnapshot {
        std::shared_ptr<const ConvexShape> shape;
        std::shared_ptr<const std::vector<Body::Part>> parts;
        Transform pose, placement;
        CollisionFilter filter;
        Real friction = 0, restitution = 0;
        bool placed = false;
        bool matches(const Body& body) const;
        void capture(const Body& body);
    };
    // Что за кадр изменилось у какой-то из частей; потоки собирают по блоку и складывают.
    struct Changes {
        bool reshaped = false, hasCompound = false;
        bool fixedChanged = false; // сменилась неподвижная часть: закрытые грани считаются заново (SealedFaces.hpp)
        void add(const Changes& other) {
            reshaped |= other.reshaped;
            hasCompound |= other.hasCompound;
            fixedChanged |= other.fixedChanged;
        }
    };

    void resize(const std::vector<Body>& bodies);
    void sealFaces();
    Changes placeBodies(const std::vector<Body>& bodies, const BodyStates& states, Real dt, FrameScheduler* task);
    void placeBody(int id, const Body& body, const LaneBodyState<float>& state, Real dt, Changes& changes);
    bool isSameFixedBody(int id, const Body& body);
    bool reshape(int id, const Body& body);
    PlacedPart motionOf(int id, const Body& body, const LaneBodyState<float>& state, Real dt) const;
    bool updatePartShape(size_t partIndex, const Body& body, int id, int partNumber);
    bool placePart(size_t partIndex, const Body& body, int partNumber, const PlacedPart& motion);
    void updateCoarseBox(size_t partIndex);

    std::vector<FixedBodySnapshot> m_fixedBodies;
    bool m_layoutChanged = true;
};

} // namespace kp
