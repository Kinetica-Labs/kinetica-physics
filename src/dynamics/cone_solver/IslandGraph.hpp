#pragma once
// Остров, каким его видит точный решатель: тела — узлы, касания — рёбра. В задачу входят не все точки касаний.
// Точка с зазором импульса не несёт, пока тела не сойдутся на весь зазор, поэтому ответ задачи без далёких точек
// равен ответу полной, если за кадр ни одна из них не сошлась. Проверить это в десятки раз дешевле, чем решать
// полную задачу.
//
// Касание, у которого в задаче нет ни одной точки, тел не связывает. Остров поэтому распадается на куски — тела,
// связанные точками в задаче, — и каждый решается отдельно. Касания между кусками — мосты: они сверяются со
// сдвигами решённых кусков, и сошедшийся мост заставляет решить куски по его концам заново, вместе.

#include "body/BodyState.hpp"
#include "collision/narrowphase/Contact.hpp"
#include "dynamics/linkage/PointLockRow.hpp"
#include "dynamics/sequential_impulse/ContactList.hpp"
#include "dynamics/sequential_impulse/SubstepSettings.hpp"
#include "memory/StepMemory.hpp"

#include <vector>

namespace kp {

// Кадр, как его видит кусок острова: касания, тела и длина подшага. У островов подшаг в substepRatio раз длиннее
// подшага кадра: опора и трение решаются точно, и частые толчки им не нужны. У столбиков, которые идут вместе с
// проходами, substepRatio равно единице.
struct ConeFrame {
    ContactList& list;
    const std::vector<Body>& bodies;
    StepArray<BodyState>& states;
    const SubstepSettings& step;
    float maxSpin;     // рад/с
    int substeps;      // подшагов острова за кадр
    Real substepRatio; // во сколько раз подшаг острова длиннее подшага кадра
    Real h;            // с: подшаг острова
    // Сочленения мира и их строки в кадре: нужны островам, у столбиков сочленений нет.
    const JointSet* joints = nullptr;
    StepArray<PointLockRow>* jointRows = nullptr;

    Real duration() const { return h * substeps; } // с: длительность кадра

    // Этапы кадра, на которых сдвиги тел сверяются с точками вне задачи: каждый подшаг, затем раздвигание
    // глубины и взгляд на подшаг дальше кадра.
    size_t pushOutStage() const { return size_t(substeps); }
    size_t lookAheadStage() const { return size_t(substeps) + 1; }
    size_t stageCount() const { return size_t(substeps) + 2; }
};

// Четыре числа в одном регистре: либо вектор {x, y, z, 0}, либо по числу на каждую из четырёх точек касания.
using Float4 = float __attribute__((vector_size(16)));

// Сдвиг и поворот тела за этап кадра: м и рад, оси мира.
struct Displacement {
    Float4 linear{}, angular{};
};

// Тело острова: его кусок и состояние в начале кадра.
struct IslandMember {
    int body = 0;
    int piece = 0, indexInPiece = 0; // кусок тела и место в нём
    bool wasSupported = false;       // в прошлом кадре его что-то держало
    bool solved = false;             // кусок тела решён, и с тех пор ни один мост не сошёлся
    bool still = false;              // тело за кадр не сдвинулось
    BodyState start;                 // состояние в начале кадра
};

// Касание острова: четыре точки сразу. Наборы точек — битовые маски, бит k — точка k.
struct IslandEdge {
    Float4 separation{}, shiftedSeparation{}; // зазоры точек, м; они же после проверяемого сдвига
    Float4 normal{};                          // нормаль от A к B
    // r × n точек, оси мира: [x, y, z] — компонента вектора, в Float4 — по числу на точку.
    Float4 armCrossNormalA[3]{}, armCrossNormalB[3]{};
    int contact = 0, a = -1, b = -1;            // касание кадра; его тела в members, −1 — тело без массы
    unsigned allPoints = 0, includedPoints = 0; // точки касания и те из них, что в задаче
    unsigned joiningPoints = 0;                 // точки вне задачи, сошедшиеся при последней проверке

    unsigned excludedPoints() const { return allPoints & ~includedPoints; }
    bool hasBothBodies() const { return a >= 0 && b >= 0; }
    void includeAll(int pointCount) { allPoints = includedPoints = (1u << pointCount) - 1; }
    void resetSeparations(const Contact& from); // зазоры — снова как в начале кадра
    void readGeometry(const Contact& from);     // нормаль, плечи и зазоры точек
    // На сколько сдвиги тел меняют зазоры точек, м.
    Float4 separationChange(const Displacement& moveA, const Displacement& moveB) const;
    // Точки, у которых зазор меньше margin, м.
    static unsigned pointsBelow(const Float4& separation, float margin);
};

// Сочленение острова: его номер среди сочленений кадра и тела в members, −1 — тело без массы.
struct IslandJoint {
    int row = 0, a = -1, b = -1;
};

// Кусок острова: его тела — membersByPiece[bodyBegin, bodyEnd), касания — edges[edgeBegin, edgeEnd), сочленения —
// joints[jointBegin, jointEnd).
struct Piece {
    size_t bodyBegin = 0, bodyEnd = 0, edgeBegin = 0, edgeEnd = 0, jointBegin = 0, jointEnd = 0;

    size_t bodyCount() const { return bodyEnd - bodyBegin; }
};

class IslandGraph {
public:
    StepArray<IslandMember> members; // тела острова с массой, в порядке первой встречи в касаниях
    StepArray<IslandEdge> edges;     // по кускам; мосты — последними
    StepArray<IslandJoint> joints;   // по кускам: сочленение всегда связывает
    StepArray<int> membersByPiece;   // номера тел в members, по кускам
    StepArray<Piece> pieces;

    void clear() {
        members.clear();
        edges.clear();
        joints.clear();
        m_startContacts.clear();
        m_startOf.clear();
    }
    // Номер в members у i-го тела куска.
    int memberOf(const Piece& piece, size_t i) const { return membersByPiece[piece.bodyBegin + i]; }
    // Сдвиги тел по этапам кадра; тело −1 — без массы, оно на месте.
    void allocateDisplacements(size_t stages) {
        m_row = members.size() + 1;
        m_displacements.assign(m_row * stages, Displacement{});
    }
    Displacement& displacement(size_t stage, int member) { return m_displacements[stage * m_row + size_t(member + 1)]; }

    // Точки вне задачи, что к концу этапа сойдутся ближе margin, м, — в joiningPoints; ответ — есть ли такие.
    bool findJoiningPoints(const Piece& piece, size_t stage, float margin);
    // Проверенный сдвиг принят: зазоры точек вне задачи — те, что после него.
    void acceptCheckedShift(const Piece& piece);
    // Доля сдвига этапа, при которой ни одна точка вне задачи не доходит до касания.
    float safeFraction(const Piece& piece, size_t stage);
    // В задачу — касания, до которых ближе margin дойдут тела, летящие следом: дошедшее до лежащего встанет, а
    // идущие за ним встанут о него (shock propagation, Guendelman и др. 2003). Так столбик, падающий с зазорами,
    // за кадр садится на несколько кубов. Сдвиги — этапа stage.
    void includeContactsOfFollowers(size_t stage, float margin);

    // Касание link посреди кадра найдут заново: запись начала кадра хранится, пока остров не решён. returnToStart
    // ставит её обратно, если кусок начинает кадр заново.
    void keepStart(const IslandEdge& link, const Contact& contact);
    void returnToStart(IslandEdge& link, Contact& contact);

    // Куски — по точкам в задаче; порядок тел и касаний в каждом — прежний.
    void splitIntoPieces();
    size_t firstBridge() const { return pieces.back().edgeEnd; }
    bool hasBridges() const { return firstBridge() < edges.size(); }

private:
    bool propagateStop(IslandEdge& edge, StepArray<float>& stops, size_t stage, float margin);
    size_t labelPieces(); // кусок каждого тела; ответ — сколько их

    StepArray<Displacement> m_displacements;
    RawArray<Contact> m_startContacts; // касания, найденные заново, какими они были в начале кадра
    StepArray<int> m_startOf;          // их номера в кадре
    size_t m_row = 0; // мест в одном этапе: по числу тел и ещё одно, первое, — у тела без массы
};

} // namespace kp
