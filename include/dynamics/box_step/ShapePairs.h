#pragma once
// Поиск касаний шага M: лист дерева — выпуклая часть тела. Касания ищутся каждый кадр заново, по позам его начала; номера в ответе — тел
// и их частей.

#include <body/CollisionFilter.h>
#include <collision/narrowphase/BoxAxes.h>
#include <dynamics/box_step/Contact.h>
#include <dynamics/box_step/ContactGraph.h>
#include <dynamics/box_step/Neighbours.h>
#include <dynamics/box_step/PlacedPart.h>
#include <dynamics/box_step/ShapeTree.h>
#include <joints/JointSet.h>

namespace kp {
namespace boxstep { template<class T> struct State; }

class ShapePairSearch {
public:
    using BodyStates = StepArray<boxstep::State<float>>;
    struct Rules {
        Real boundary = 0; // м: точка так близко к краю грани — на нём
        Real dt = 0;       // кадр, с
    };
    struct Found {
        bool sameTopology = true; // касания — те же, что в прошлом кадре, и на тех же местах
        bool bounce = false;      // есть упругие
    };
    struct Touching { // касания по возрастанию ключей и их рёбра
        boxstep::ContactArray contacts;
        boxstep::EdgeArray edges;
    };
    // Касания кадра — в now; last — касания прошлого кадра, states — скорости тел в начале этого.
    Found collect(const std::vector<Body>& bodies, const BodyStates& states, const JointSet& joints, const Rules& rules, const Touching& last,
                  Touching& now, boxstep::SolverTask* task = nullptr);
    bool parallelSearch() const;
    // Тело стоит: поза с прошлого кадра та же до бита, скорости, сила и момент — ноль.
    bool untouched(int body) const { return m_untouched[size_t(body)] != 0; }
    // Тело оставлено в позе начала кадра и без скорости: следующий поиск примет его за стоявшее, а касания его — за прежние.
    void halt(int body);
    // Область тела — номер от нуля до regions() — 1: места, которые решаются врозь (ContactSchedule).
    int region(int body) const { const size_t i = size_t(body); return m_firstPart[i] < m_firstPart[i + 1] ? m_tree.region(m_firstPart[i]) : 0; }
    size_t regions() const { return m_tree.regions(); }
    // Центр масс тела в начале кадра.
    Vector3 origin(int body) const { const boxstep::PlacedPart& part = m_parts[size_t(m_firstPart[size_t(body)])]; return part.centre - part.arm; }

    // Проверка пути (Continuous.cpp). Препятствие быстрого тела — стоящее без массы, как у Box3D, и медленное подвижное, с которым касания
    // ещё нет: оно в позе начала кадра, как цель пули у Box3D. Иначе куб 10 м/с проходит верхний куб стопки за кадр насквозь.
    enum class Obstacle : unsigned char { none, fixed, slow };
    struct Obstacles {
        const Obstacle* kind;                // по телам
        const boxstep::ContactEdge* edges;   // касания кадра по возрастанию пар
        const int* first;                    // первое касание каждого тела среди тех, где оно a, и конец
        const unsigned char* branches;       // ветви дерева, где есть препятствия (obstacleBranches)
        bool touching(int a, int b) const
        {
            for (int c = first[a]; c < first[a + 1]; ++c)
                if (edges[c].b == b) return true;
            return false;
        }
    };
    // Чем тело служит чужим путям: move — его сдвиг за кадр, м; медленное проходит не больше половины своей меньшей стороны.
    Obstacle obstacle(int body, Vector3 move) const;
    StepArray<unsigned char> obstacleBranches(const Obstacle* kind) const { return m_tree.branchesOf([&](int body) { return kind[body] != Obstacle::none; }); }
    // Проверять ли путь тела из позы at: за кадр оно прошло больше половины своей меньшей стороны — или прошло бы по скорости начала кадра, и
    // дальних касаний с неподвижными поиск ему не дал.
    bool fast(int body, const Body& at, Vector3 delta, Quaternion turn) const;
    // Доля кадра, которую тело пройдёт до удара.
    Real sweepFraction(int body, Vector3 delta, Quaternion turn, const Obstacles& obstacles) const;

private:
    struct Search;
    struct Changes;
    struct Sweep;
    struct Extent {
        const ConvexShape* shape = nullptr;
        Transform local;
        boxstep::PartCore core;
        Real inner = 0, outer = 0; // inner — вписанный шар части, outer — охватывающий, вокруг центра масс тела
        Vector3 bounds;
        bool update(const ConvexShape* next, const Transform& placement);
    };
    struct Span { // размеры тела вокруг центра масс, м
        Vector3 half;                                     // полуразмеры в осях тела
        Real inner = std::numeric_limits<Real>::max(), outer = 0; // шары: внутри меньшей части и вокруг всех
    };
    // Часть для первого отсева пар: рамка вдоль осей мира с поворотом за кадр, половиной упреждения и ошибкой округления и сдвиг за
    // кадр, м. Четвёртое число half — тот же поворот и ошибка без прочего. Лежит плотно и считается четвёрками: отсев идёт по всем соседям.
    struct alignas(16) Reach { float centre[4], half[4], shift[4]; };
    // Неподвижное тело, каким его видел прошлый кадр. Формы держит сама запись: по тому же адресу не может оказаться другая.
    struct Fixture {
        std::shared_ptr<const ConvexShape> shape;
        std::shared_ptr<const std::vector<Body::Part>> parts;
        Transform pose, placement;
        CollisionFilter filter;
        Real friction = 0, restitution = 0;
        bool placed = false;
        bool holds(const Body& body) const;
        void take(const Body& body);
    };
    struct Traits {
        CollisionFilter filter;
        float friction = 0, restitution = 0;
        bool still = false; // без массы
        bool operator==(const Traits& o) const
        {
            return filter.marks == o.filter.marks && filter.ignores == o.filter.ignores && filter.group == o.filter.group && friction == o.friction &&
                   restitution == o.restitution && still == o.still;
        }
    };
    using Neighbour = boxstep::Neighbours::Pair;
    bool obstructs(int other, int body, const Obstacles& obstacles) const;
    // На столько поверхность тела at сдвинется при повороте на малый вектор turn, м; тело вращения вокруг своей оси поворачивается в себя.
    Real swing(int body, const Body& at, Vector3 turn) const;
    void resize(const std::vector<Body>& bodies);
    bool takeShape(size_t k, const Body& body, int id, int part);
    bool placePart(size_t k, const Body& body, int part, const boxstep::PlacedPart& motion);
    void takeReach(size_t k); // m_reach по m_parts
    bool standsFixed(int id, const Body& body);
    void placeBody(int id, const Body& body, const boxstep::State<float>& state, Real dt, Changes& changes);
    void updateShapes(const std::vector<Body>& bodies, const BodyStates& states, Real dt, boxstep::SolverTask* task);

    // По частям:
    std::vector<std::pair<int, int>> m_owners; // тело и номер части в нём
    std::vector<Body> m_proxies;               // часть как тело: начало осей — у формы
    std::vector<Extent> m_extent;
    std::vector<boxstep::PlacedPart> m_parts;
    std::vector<Reach> m_reach;
    std::vector<Traits> m_traits;
    std::vector<Real> m_spun;                  // путь самой дальней точки части от поворотов — с начала, м
    // По телам:
    std::vector<int> m_firstPart;
    std::vector<Span> m_span;
    std::vector<Quaternion> m_turned;                                 // поворот с начала прошлого кадра
    std::vector<Fixture> m_fixtures;
    std::vector<unsigned char> m_same, m_untouched, m_reshaped;       // вход поиска прежний до бита; тело стоит; форма сменилась

    std::vector<std::pair<int, int>> m_jointed, m_wereJointed; // пары тел, которым сочленение запрещает касаться
    boxstep::Neighbours m_neighbours;
    bool m_layoutChanged = true, m_compound = false;
    boxstep::ShapeTree m_tree;
};
} // namespace kp
