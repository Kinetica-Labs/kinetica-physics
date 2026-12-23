#include "Pillars.h"
#include "ConePiece.h"

#include <deque>

namespace kp::boxstep {
namespace {

struct Pillar {
    IslandGraph graph;
    ConePiece piece;

    explicit Pillar(const ConeFrame& frame) : piece(frame, graph) { graph.pieces.resize(1); }

    // seat — по телам: место в столбике; подвижное тело — не больше чем в одном.
    void add(const PairList& list, int c, StepArray<int>& seat)
    {
        const ContactEdge& edge = list.edges[size_t(c)];
        const auto seatOf = [&](int body, bool dynamic) {
            if (!dynamic) return -1;
            if (int& at = seat[size_t(body)]; at < 0) {
                at = int(graph.members.size()), graph.order.push_back(at);
                Member& added = graph.members.emplace_back();
                added.body = body, added.place = at;
            }
            return seat[size_t(body)];
        };
        Link& link = graph.links.emplace_back();
        link.contact = c, link.a = seatOf(edge.a, edge.dynamicA), link.b = seatOf(edge.b, edge.dynamicB);
        link.whole = link.taken = (1u << edge.points) - 1;
        graph.pieces[0].bodyEnd = graph.members.size(), graph.pieces[0].linkEnd = graph.links.size();
    }
};

class PillarBlocks final : public Pillars {
public:
    PillarBlocks(PairList& list, const StepArray<int>& keys, const std::vector<Body>& bodies, StepArray<BodyState>& states, const Step& step, float maxSpin, int n)
        : m_frame{list, bodies, states, step, maxSpin, n, 1, Real(step.h)}
    {
        StepArray<int> place(bodies.size(), -1), seat(bodies.size(), -1);
        for (size_t c = 0; c < keys.size(); ++c) {
            if (keys[c] < 0) continue;
            int& at = place[size_t(keys[c])];
            if (at < 0) at = int(m_pillars.size()), m_pillars.emplace_back(m_frame);
            m_pillars[size_t(at)].add(list, int(c), seat);
        }
    }

    void warm(const ColorPass& round) override
    {
        each(round, [&](Pillar& pillar) {
            if (!m_open) pillar.piece.open(pillar.graph.pieces[0]);
            pillar.piece.lend();
        });
        m_open = true;
    }
    void settle(const ColorPass& round) override
    {
        each(round, [](Pillar& pillar) { pillar.piece.settle(); });
    }
    void finish(const ColorPass& round) override
    {
        each(round, [](Pillar& pillar) { pillar.piece.close(); });
    }

private:
    // Малую сцену решает один поток: будить пул дважды за подшаг дороже, чем решить её столбики.
    template<class Act> void each(const ColorPass& round, const Act& act)
    {
        round.run(FrameStage::pillars, m_pillars.size(), 1, 1, [&](size_t begin, size_t end) {
            for (size_t k = begin; k < end; ++k) act(m_pillars[k]);
        });
    }

    ConeFrame m_frame;
    std::deque<Pillar, StepAllocator<Pillar>> m_pillars; // адреса не меняются
    bool m_open = false;
};

} // namespace

std::unique_ptr<Pillars> makePillars(PairList& list, const StepArray<int>& keys, const std::vector<Body>& bodies, StepArray<BodyState>& states, const Step& step, float maxSpin, int n)
{
    return std::make_unique<PillarBlocks>(list, keys, bodies, states, step, maxSpin, n);
}

} // namespace kp::boxstep
