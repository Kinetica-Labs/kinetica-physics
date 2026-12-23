#pragma once
// Кусок острова — тела, связанные точками в задаче, — от начала до конца кадра: опора и трение решаются вместе и точно (ConeSolver).

#include "ContactConstraint.h"
#include "IslandGraph.h"
#include <dynamics/time_stepping/ConeSolver.h>

namespace kp::boxstep {

// Кадр для островов. Подшаг у них свой: h, с, substeps за кадр — в longer раз длиннее подшага кадра.
struct ConeFrame {
    PairList& list;
    const std::vector<Body>& bodies;
    StepArray<BodyState>& states;
    const Step& step;
    float maxSpin;
    int substeps;
    Real longer, h;

    Real time() const { return h * substeps; }
    // Этапы, на которых сверяются далёкие точки: каждый подшаг, раздвигание глубины и взгляд на подшаг дальше кадра.
    size_t parting() const { return size_t(substeps); }
    size_t ahead() const { return size_t(substeps) + 1; }
    size_t stages() const { return size_t(substeps) + 2; }
};

class ConePiece {
public:
    ConePiece(const ConeFrame& frame, IslandGraph& island) : m_frame(frame), m_island(island) {}
    // Состояния тел — в states кадра, импульсы — в касаниях, сдвиги по этапам — в острове. Ответ — стоял ли кусок: тогда скорости его тел —
    // точный ноль, позы прежние.
    bool run(const Piece& piece);

    // Кусок среди тел, которые решают и проходы: силы и сдвиг у них общие, подшаг — подшаг кадра. За подшаг — lend, проходы, settle.
    void open(const Piece& piece);
    void lend();   // импульсы прошлого подшага — скоростям тел
    void settle(); // касания куска — точно, при скоростях, которые дали проходы
    void close();  // импульсы — в касания

private:
    using Twist = ConeSolver::Twist;
    // Точки одной записи решателя на кадр: плечи — в осях мира — и зазоры его начала.
    struct Place {
        int a = 0, b = 0;                 // тела
        int carrierA = -1, carrierB = -1; // движущееся тело без массы — место среди carriers
        int link[4]{}, point[4]{};        // откуда точка: касание острова и её место в нём
        Lanes share{};                    // доля проскальзывания пары, на которую точка уходит по телу B
        Lanes3 armA, armB;
        Lanes gap{}, live{};
        Lanes middleY{}, middleZ{};       // центр касания вдоль его касательных
    };
    struct Inertia {
        Lanes own[3], inverse[3];
    };
    struct Rub {
        Vector3 force;
        Real twist = 0;
    };

    size_t count() const { return m_piece.bodyEnd - m_piece.body; }
    int memberAt(size_t i) const { return m_island.order[m_piece.body + i]; }
    size_t bodyAt(size_t i) const { return size_t(m_island.members[size_t(memberAt(i))].body); }
    Contact& contactOf(int link) { return m_frame.list.contacts[size_t(m_island.links[size_t(link)].contact)]; }
    const BodyState& stateOf(int body, int carrier) const { return carrier < 0 ? m_frame.states[size_t(body)] : m_carriers[size_t(carrier)]; }

    int stepsFor(int kicks) const;
    void build();
    void lengthen();
    void assemble();
    void addBody(size_t body);
    void addPoints(int link, unsigned points, bool fresh);
    void addRecord(const Link& link);
    int carrierOf(int body);
    void carry(const Place& place, const Lanes3& armA, const Lanes3& armB, ConePatch& to) const;

    void remember();
    template<class MoveOf> void record(size_t stage, const MoveOf& moveOf);
    template<class MoveOf> bool joined(size_t stage, bool stays, const MoveOf& moveOf);
    void follow();
    void turnInertia();
    void precess(Real time);
    void limitSpeeds();
    void glide(Real share);
    void move();
    void drive(); // подшаг прошёл: ведомые опоры ушли, точки прошли свой путь
    void pushOut(int most);
    Real weightRate();
    void finish(bool still);
    void storeLoads();

    const ConeFrame& m_frame;
    IslandGraph& m_island;
    Piece m_piece;
    ConeSolver m_solver;
    StepArray<Inertia> m_inertia;    // по телам: в начале кадра
    StepArray<Place> m_places;       // по записям решателя
    StepArray<BodyState> m_carriers; // движущиеся тела без массы: их сдвиг за подшаг кусок считает сам
    StepArray<Twist> m_before;       // по телам: скорости до толчка
    StepArray<Rub> m_rubs;           // по касаниям
    Real m_path = 0, m_size = 0;     // м: путь самой быстрой точки с последней сверки; плечо самого малого тела
    int m_cancelled = 0;             // толчков, отменённых за кадр
    bool m_gyro = false;
    bool m_watched = false;          // есть точки вне задачи — свои или на мостах, — и сдвиги тел сверяются с ними
};

} // namespace kp::boxstep
