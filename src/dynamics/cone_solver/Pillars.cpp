// Столбики кадра: у каждого свой остров из одного куска и свой ConePiece.
//
// Столбик — касания, которым planPillars назвал одно нижнее тело. Подвижное тело стоит не больше чем в одном
// столбике, поэтому столбики решаются независимо, заданием на столбик. Задачи собираются в первом подшаге.

#include "Pillars.hpp"
#include "ConePiece.hpp"

#include <deque>

namespace kp {
namespace {

struct Pillar {
    IslandGraph island;
    ConePiece piece;

    explicit Pillar(const ConeFrame& frame) : piece(frame, island) { island.pieces.resize(1); }

    // Касание contact списка list — в столбик. memberOfBody — по телам: место тела в столбике или −1.
    void add(const ContactList& list, int contact, StepArray<int>& memberOfBody) {
        const ContactEdge& edge = list.edges[contact];
        IslandEdge& link = island.edges.emplace_back();
        link.contact = contact;
        link.a = memberOf(edge.a, edge.isActiveA, memberOfBody);
        link.b = memberOf(edge.b, edge.isActiveB, memberOfBody);
        link.allPoints = link.includedPoints = (1u << edge.pointCount) - 1;
        island.pieces[0].bodyEnd = island.members.size();
        island.pieces[0].edgeEnd = island.edges.size();
    }

    // Место тела в столбике; занимается при первой встрече. У тела без массы места нет.
    int memberOf(int body, bool isActive, StepArray<int>& memberOfBody) {
        if (!isActive) return -1;
        int& member = memberOfBody[body];
        if (member < 0) {
            member = int(island.members.size());
            island.membersByPiece.push_back(member);
            IslandMember& added = island.members.emplace_back();
            added.body = body;
            added.indexInPiece = member;
        }
        return member;
    }
};

class PillarBlocks final : public Pillars {
public:
    PillarBlocks(ContactList& list, const StepArray<int>& pillarOf, const std::vector<Body>& bodies,
                 StepArray<BodyState>& states, const SubstepSettings& step, float maxSpin, int substeps)
        : m_frame{list, bodies, states, step, maxSpin, substeps, 1, Real(step.h)} {
        StepArray<int> pillarOfFoot(bodies.size(), -1); // по телам: столбик, который стоит на теле
        StepArray<int> memberOfBody(bodies.size(), -1);
        for (size_t contact = 0; contact < pillarOf.size(); ++contact) {
            const int foot = pillarOf[contact];
            if (foot < 0) continue;
            int& pillar = pillarOfFoot[foot];
            if (pillar < 0) {
                pillar = int(m_pillars.size());
                m_pillars.emplace_back(m_frame);
            }
            m_pillars[pillar].add(list, int(contact), memberOfBody);
        }
    }

    void applyWarmStart(const StageRunner& runner) override {
        each(runner, [&](Pillar& pillar) {
            if (!m_isBegun) pillar.piece.beginFrame(pillar.island.pieces[0]);
            pillar.piece.applyWarmStart();
        });
        m_isBegun = true;
    }

    void solveContacts(const StageRunner& runner) override {
        each(runner, [](Pillar& pillar) { pillar.piece.solveContacts(); });
    }

    void finishFrame(const StageRunner& runner) override {
        each(runner, [](Pillar& pillar) { pillar.piece.finishFrame(); });
    }

private:
    // Столбик — одно задание планировщика. У малой сцены планировщика нет (RealtimeStep::run), и задания идут
    // в вызывающем потоке.
    template<class Act> void each(const StageRunner& runner, const Act& act) {
        runner.run(FrameStage::Pillars, m_pillars.size(), 1, 1, [&](size_t begin, size_t end) {
            for (size_t k = begin; k < end; ++k) act(m_pillars[k]);
        });
    }

    ConeFrame m_frame;
    std::deque<Pillar, StepAllocator<Pillar>> m_pillars; // адреса не меняются
    bool m_isBegun = false;                              // задачи столбиков собраны
};

} // namespace

std::unique_ptr<Pillars> makePillars(ContactList& list, const StepArray<int>& pillarOf, const std::vector<Body>& bodies,
                                     StepArray<BodyState>& states, const SubstepSettings& step, float maxSpin,
                                     int substeps) {
    return std::make_unique<PillarBlocks>(list, pillarOf, bodies, states, step, maxSpin, substeps);
}

} // namespace kp
