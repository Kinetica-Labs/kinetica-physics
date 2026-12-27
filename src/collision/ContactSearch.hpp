#pragma once
// Поиск касаний основного шага (RealtimeStep).
//
// Листья дерева — выпуклые части тел (PartPlacement). Для каждой пары соседних частей поиск решает, есть ли между ними
// касание, и переносит в него импульсы прошлого кадра. Касания ищутся каждый кадр заново, по позам его начала; номера
// в ответе — тел и их частей. Тот же класс проверяет путь быстрых тел (ContinuousCollision.cpp).
//
// Точный шаг ищет пары другим кодом: PairFinder.

#include "ContactGraph.hpp"
#include "Neighbours.hpp"
#include "PartPlacement.hpp"
#include "collision/narrowphase/Contact.hpp"
#include "joints/JointSet.hpp"

namespace kp {

class ContactSearch {
public:
    using BodyStates = PartPlacement::BodyStates;
    struct Rules {
        Real boundary = 0; // м: точка ближе этого к краю грани считается лежащей на нём
        Real dt = 0;       // кадр, с
    };
    struct Summary {
        bool sameTopology = true;    // касания — те же, что в прошлом кадре, и на тех же местах
        bool hasRestitution = false; // есть упругие
    };
    struct FrameContacts { // касания по возрастанию ключей и их рёбра
        ContactArray contacts;
        EdgeArray edges;
    };

    // Ищет касания кадра и кладёт их в now; last — касания прошлого кадра, states — скорости тел в начале кадра.
    Summary findContacts(const std::vector<Body>& bodies, const BodyStates& states, const JointSet& joints,
                         const Rules& rules, const FrameContacts& last, FrameContacts& now,
                         FrameScheduler* task = nullptr);
    const PartPlacement& placement() const { return m_placement; }
    // Стоит ли звать findContacts на потоках: много соседей или много тел.
    bool parallelSearch() const;
    // Тело стоит: поза с прошлого кадра та же до бита, скорости, сила и момент — ноль.
    bool isStationary(int body) const { return m_placement.isStationary[size_t(body)] != 0; }
    // Оставляет тело в позе начала кадра и без скорости: следующий поиск примет его за стоявшее, а касания
    // его — за прежние.
    void halt(int body) { m_placement.halt(body); }
    // Тело ушло из мира: то, что встанет на его место, поиск примет за новое.
    void forgetBody(int body) { m_placement.forgetBody(body); }
    // Область тела — номер от нуля до regions() − 1; тела разных областей решаются врозь (ContactSchedule).
    int region(int body) const {
        const int first = m_placement.firstPart[size_t(body)];
        const int end = m_placement.firstPart[size_t(body) + 1];
        return first < end ? m_placement.tree.region(first) : 0;
    }
    size_t regions() const { return m_placement.tree.regions(); }
    // Центр масс тела в начале кадра.
    Vector3 startPosition(int body) const { return m_placement.startPosition(body); }

    // Проверка пути быстрых тел (ContinuousCollision.cpp): быстрое тело не должно за кадр пройти сквозь препятствие.
    // Препятствия трёх родов:
    //   Fixed — стоящие тела без массы;
    //   Slow  — медленные подвижные, с которыми у тела ещё нет касания. Они берутся в позе начала кадра, как цель для
    //           «пуль» (bullet) у Box3D: иначе быстрый куб пролетал бы насквозь верхний куб стопки;
    //   Fast  — другие быстрые тела. Они идут сами, поэтому путь меряется по относительному сдвигу пары, как у Bepu:
    //           два тела, что едут вместе, друг друга не останавливают.
    //
    // Почему быстрой паре нужны и касание, и путь. Признаки касания (грань, ребро) взяты в позе начала кадра, а удар
    // придётся на другие. Но если пара уже касается вплотную и за кадр сдвинется меньше толщины, её ведёт решатель, и
    // путь не режется.
    //
    // Тело, уже касающееся препятствия, решатель может закрутить так, что оно пойдёт сквозь него. Проверка по
    // поверхности здесь отказывает, и остаётся слабая: центр части не подойдёт к препятствию ближе половины вписанного
    // радиуса (Sweep::coreHit).
    enum class Obstacle : unsigned char { None, Fixed, Slow, Fast };
    // Движение тела за кадр: сдвиг центра масс и наибольший сдвиг точки тела от поворота, м.
    struct BodyMove {
        Vector3 delta;
        Real turnReach = 0;
    };
    struct Obstacles {
        const Obstacle* kindOfBody;    // по телам
        const ContactEdge* edges;      // касания кадра по возрастанию пар
        const int* firstContactOfBody; // первое касание каждого тела среди тех, где оно a, и конец
        const unsigned char* branches; // ветви дерева, где есть препятствия (obstacleBranches)
        const BodyMove* moveOfBody = nullptr; // по телам; читается у быстрых препятствий
        // По телам: группа связанных сочленениями. Столкновения внутри неё ведёт решатель: срезанный путь одного
        // звена порвал бы сочленения с соседями. Пусто, если сочленений нет.
        const int* mechanismOfBody = nullptr;
        bool isOneMechanism(int a, int b) const {
            return mechanismOfBody && mechanismOfBody[a] == mechanismOfBody[b];
        }
        bool hasContactBetween(int a, int b) const {
            for (int c = firstContactOfBody[a]; c < firstContactOfBody[a + 1]; ++c)
                if (edges[c].b == b) return true;
            return false;
        }
    };
    // Чем тело служит чужим путям; move — его сдвиг за кадр, м. Медленным оно остаётся, пока проходит не больше
    // половины своего вписанного радиуса, то есть меньшей полутолщины.
    Obstacle obstacle(int body, Vector3 move) const;
    StepArray<unsigned char> obstacleBranches(const Obstacle* kind) const {
        return m_placement.tree.branchesOf([&](int body) { return kind[body] != Obstacle::None; });
    }
    // Движение тела из позы at за кадр: сдвиг delta и поворот turn.
    BodyMove moveOf(int body, const Body& at, Vector3 delta, Quaternion turn) const;
    // Нужно ли проверять путь тела. Да, если по скорости начала кадра оно было быстрым (тогда поиск не искал ему
    // касаний с неподвижными телами издали), за кадр прошло больше половины вписанного радиуса или ушло от движения,
    // для которого искались касания, дальше их запаса.
    bool isFast(int body, const BodyMove& move) const;
    // Доля кадра, которую тело пройдёт до удара.
    Real sweepFraction(int body, Vector3 delta, Quaternion turn, const Obstacles& obstacles) const;

private:
    struct FrameSearch;
    struct Sweep;
    bool obstructs(int obstaclePart, int body, const Obstacles& obstacles, const Sweep& seen, Real thickness) const;

    PartPlacement m_placement;
    // Пары тел, которым сочленение запрещает касаться, — в этом кадре и в прошлом.
    std::vector<std::pair<int, int>> m_jointed, m_wereJointed;
    std::vector<char> m_isLinked; // по телам: держит ли его сочленение
    Neighbours m_neighbours;
};

} // namespace kp
