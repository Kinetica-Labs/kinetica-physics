#pragma once
// Кусок острова, записанный задачей решателя, — и ответ решателя, записанный обратно в касания.
//
// Касание приходит с точками, плечами и импульсами конца прошлого кадра: это тёплый старт. Точки ложатся в площадки
// решателя, до четырёх точек одной пары тел в каждой, а PatchOrigin запоминает, откуда взялась каждая точка и где
// она была в начале кадра. Пока кадр идёт, точки сверяются с позами тел: решатель двигает их по скоростям, то есть в
// первом порядке по времени, и поворота тел не видит (refreshFromPoses). В конце импульсы идут обратно в касания.
//
// Три файла: PieceProblem.cpp — задача из касаний и импульсы обратно, PieceProblemPoses.cpp — точки вслед за телами,
// PieceContacts.cpp — касания звеньев, найденные заново посреди кадра.

#include "ConeSolver.hpp"
#include "DrivenSupports.hpp"
#include "IslandGraph.hpp"
#include "JointPatch.hpp"
#include "LinePatch.hpp"

namespace kp {

struct PairTravel; // путь пары тел с начала кадра (PieceContacts.cpp)

class PieceProblem {
public:
    PieceProblem(const ConeFrame& frame, IslandGraph& island, ConeSolver& solver)
        : m_frame(frame), m_island(island), m_solver(solver) {}

    // Задача куска в начале кадра.
    void build(const Piece& piece);
    // Точки, у которых закрылся зазор, — в задачу; при takeAll — все точки вне задачи.
    void takeInJoiningPoints(bool takeAll);
    // Импульсы — в касания.
    void storeImpulses();
    // Звено, которое натяжение найденного толчка качает быстрее, чем успевает подшаг, получает на этот кадр большую
    // инерцию (LinkageStretch.hpp); margin — запас. Ответ — нашлось ли такое: тогда толчок надо решить снова.
    // Скорости до толчка velocities меняются так, чтобы момент импульса звена остался прежним: иначе вместе с инерцией
    // выросла бы и энергия.
    bool steadyJoints(Real margin, StepArray<ConeSolver::Twist>& velocities);
    bool hasJoints() const { return m_piece.jointEnd > m_piece.jointBegin; }

    const Piece& piece() const { return m_piece; }
    // У какого-то тела есть гироскопический момент.
    bool hasGyroscopicTorque() const { return m_hasGyroscopicTorque; }
    // У касаний куска или у мостов есть точки вне задачи.
    bool hasOutsidePoints() const { return m_hasOutsidePoints; }
    // Кусок держат только неподвижные опоры.
    bool isHeldByFixedBodies() const { return !m_origins.empty() && m_supports.empty(); }

    // Точки прошли path, м, по скоростям решателя.
    void addTravel(Real path) {
        m_travelSinceRefresh += path;
        m_travelSinceSearch += path;
    }
    // Подшаг прошёл: движущиеся опоры сдвинулись своей дорогой, а точки — своей.
    void finishSubstep();
    // Точки ушли от поз тел так далеко, что пора сверяться (refreshFromPoses).
    bool hasDrifted() const;
    // Зазоры и плечи всех площадок — по позам тел.
    void refreshFromPoses();
    // Звенья ушли от поз, в которых найдены их касания; findContactsAgain ищет касания по нынешним позам.
    bool areContactsOutdated() const;
    void findContactsAgain();

private:
    // Площадка решателя в начале кадра: откуда взялась каждая её точка и где точки тогда были.
    struct PatchOrigin {
        int a = 0, b = 0;           // тела площадки
        PatchSupports supports;     // её движущиеся опоры
        int link[4]{}, point[4]{};  // откуда точка: касание в острове и её номер в нём
        Lanes slideShareB{};        // доля скольжения пары, которую берёт плечо тела B
        Lanes3 armA, armB;          // плечи в осях мира
        Lanes separation{}, live{}; // зазоры; единица — полоса занята точкой
        Lanes3 shiftAtSearch;       // м: сдвиг точек B относительно A с начала кадра до поиска, который их нашёл
        Lanes middleY{}, middleZ{}; // центр касания вдоль его касательных
        int joint = -1;             // строка сочленения; −1 — площадка касания
        Lanes3 gap;                 // расхождение точек сочленения
        int line = -1;              // место в m_lines, если сочленение решается по прямым; его полосы — с firstLane
        int firstLane = 0;
    };
    struct StartInertia {
        Lanes own[3], inverse[3]; // инерция тела и обратная к ней в осях мира, по строкам
    };
    struct FrictionTotal {
        Vector3 tangent; // Н·с: сумма трения точек касания
        Real twist = 0;  // Н·м·с: сумма его моментов вокруг нормали
    };

    size_t bodyCount() const { return m_piece.bodyCount(); }
    size_t bodyAt(size_t i) const { return size_t(m_island.members[m_island.memberOf(m_piece, i)].body); }
    Contact& contactOf(int link) { return m_frame.list.contacts[m_island.edges[link].contact]; }
    const BodyState& stateOf(int body, int support) const {
        return support < 0 ? m_frame.states[size_t(body)] : m_supports[support];
    }

    // PieceProblem.cpp
    bool hasLoops() const;
    void addBody(size_t body);
    void addPull(const PatchOrigin& origin, const ConePatch& patch, StepArray<Vector3>& least) const;
    void addPoints(int link, unsigned points, bool isFresh);
    void addPatch(const IslandEdge& link);
    void addJoint(const IslandJoint& link);
    void addLines(const IslandJoint& link);
    size_t jointPatchCount() const;
    void placeBetween(int bodyA, int memberA, int bodyB, int memberB);
    void clearDisplacements();
    void lengthenSubstep();
    void assemble();

    // PieceProblemPoses.cpp
    void restartDriftCount();
    bool refreshPatch(const PatchOrigin& origin, ConePatch& patch);
    bool refreshJoint(const PatchOrigin& origin, ConePatch& patch);
    void refreshLines(const PatchOrigin& origin, ConePatch& patch);
    void rotateInertia();

    // PieceContacts.cpp
    void findAgain(int link);
    void keepShiftAtSearch(int link, const PairTravel& travel);

    const ConeFrame& m_frame;
    IslandGraph& m_island;
    ConeSolver& m_solver;
    Piece m_piece;
    DrivenSupports m_supports;
    StepArray<StartInertia> m_startInertia;    // по телам куска: в начале кадра
    StepArray<BodySolverData> m_linkedBodies;  // по телам куска с сочленениями: инерция, поднятая натяжением
    StepArray<PatchOrigin> m_origins;          // по площадкам решателя
    StepArray<LineJoint> m_lines;              // ползуны и шарниры с приводом
    StepArray<FrictionTotal> m_frictionTotals; // по касаниям куска
    Real m_travelSinceSearch = 0;              // м: её же путь с последнего поиска касаний
    Real m_travelSinceRefresh = 0;             // м: путь самой быстрой точки с последней сверки по позам
    Real m_smallestArm = 0;                    // м: наименьшее из наибольших плеч тел куска
    bool m_hasGyroscopicTorque = false;
    bool m_hasOutsidePoints = false;
    bool m_isLooped = false; // связи замкнуты в кольцо
};

} // namespace kp
