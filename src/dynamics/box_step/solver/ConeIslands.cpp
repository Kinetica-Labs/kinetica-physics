#include "ConeIslands.h"
#include "ConePiece.h"

#include <algorithm>
#include <utility>

namespace kp::boxstep {
namespace {

constexpr int kMerge = 4;      // подшагов кадра в одном подшаге острова: его ответ точен и так
constexpr size_t kLarge = 64;  // тел: остров больше решать снова дороже, чем сразу со всеми точками
constexpr float kNear = 1e-3f; // м: точка, которой по скоростям начала кадра до касания останется столько, — в задаче сразу

// Один остров; память — на все острова задания.
class IslandSolver {
public:
    IslandSolver(const ConeFrame& frame, StepArray<int>& seat, RestingIslands& resting) : m_frame(frame), m_seat(seat), m_resting(resting), m_piece(m_frame, m_island) {}

    void run(const int* contacts, size_t count)
    {
        gather(contacts, count);
        if (mostlyClosed())
            for (Link& link : m_island.links) link.taken = link.whole;
        if (std::any_of(m_island.links.begin(), m_island.links.end(), [](const Link& link) { return link.open() != 0; })) foresee();
        m_island.divide();
        bool whole = m_island.members.size() > kLarge;
        do {
            for (const Piece& piece : m_island.pieces)
                if (!memberOf(piece).solved) solve(piece);
        } while (m_island.bridged() && rejoined(std::exchange(whole, true)));
        for (const Member& member : m_island.members) {
            m_seat[size_t(member.body)] = -1;
            if (member.still) m_resting.settle(member.body, m_frame.bodies[size_t(member.body)]);
        }
    }

private:
    const Contact& contactOf(const Link& link) const { return m_frame.list.contacts[size_t(link.contact)]; }
    const Member& memberOf(const Piece& piece) const { return m_island.members[size_t(m_island.order[piece.body])]; }

    int seatOf(int body)
    {
        if (!(m_frame.list.data[size_t(body)].invMass > 0)) return -1;
        int& seat = m_seat[size_t(body)];
        if (seat < 0) {
            seat = int(m_island.members.size());
            Member& added = m_island.members.emplace_back();
            added.body = body, added.start = m_frame.states[size_t(body)];
        }
        return seat;
    }

    // Точка, которая не давила, ждёт вне задачи; у тела, движимого извне, — сразу в ней.
    void gather(const int* contacts, size_t count)
    {
        m_island.clear(), m_island.links.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            Link& link = m_island.links.emplace_back();
            link.contact = contacts[i];
            const Contact& contact = contactOf(link);
            link.a = seatOf(contact.a()), link.b = seatOf(contact.b()), link.whole = (1u << contact.count) - 1;
            for (int k = 0; k < contact.count; ++k) link.taken |= unsigned(contact.load.normal[size_t(k)] > 0) << k;
            for (const int seat : {link.a, link.b})
                if (link.taken && seat >= 0) m_island.members[size_t(seat)].lies = true;
            if (isDriven(m_frame.bodies[size_t(contact.a())]) || isDriven(m_frame.bodies[size_t(contact.b())])) link.taken = link.whole;
            if (link.open()) link.measure(contact);
        }
    }

    // В большом сомкнутом острове сходятся то одни точки, то другие: все сразу дешевле, чем собирать его на каждую встречу. Столбику, который ещё
    // падает с зазорами, далёкие точки ни к чему.
    bool mostlyClosed() const
    {
        if (m_island.members.size() <= kLarge) return false;
        size_t closed = 0;
        for (const Link& link : m_island.links) closed += link.taken || (Link::below(link.gap, kNear) & link.whole);
        return 2 * closed >= m_island.links.size();
    }

    // Точки, которые за кадр сойдутся, — в задаче сразу: иначе каждая — ещё одна сборка. Видны они по свободному ходу тел, а те, кто сядет на
    // севших, — по остановкам; где касания замкнуты в кольца, как в куче, такие посадки редки, а угаданные зря дороже.
    void foresee()
    {
        auto& links = m_island.links;
        const auto& members = m_island.members;
        const size_t stage = m_frame.ahead();
        m_island.layOut(m_frame.stages());
        const auto glide = [&](float time) {
            const float gains = float(m_frame.longer * m_frame.substeps);
            const auto quad = [](F3 v) { return Quad{v.x, v.y, v.z, 0}; };
            for (size_t i = 0; i < members.size(); ++i) {
                const BodyState& state = members[i].start;
                const BodySolverData& data = m_frame.list.data[size_t(members[i].body)];
                m_island.move(stage, int(i)) = {quad(time * (state.v + gains * data.dv)), quad(time * (state.w + gains * data.dw))};
            }
        };
        glide(float(m_frame.time()));
        if (m_island.meet({0, members.size(), 0, links.size()}, stage, kNear))
            for (Link& link : links) link.taken |= link.late;
        if (links.size() > members.size() || std::all_of(members.begin(), members.end(), [](const Member& member) { return member.lies; })) return;
        glide(float(m_frame.time() + m_frame.h)); // последний толчок смотрит на подшаг дальше кадра
        for (Link& link : links)
            if (!link.open()) link.measure(contactOf(link));
        m_island.takeFollowing(stage, kNear);
    }

    void solve(const Piece& piece)
    {
        const bool still = m_piece.run(piece);
        for (size_t i = piece.body; i < piece.bodyEnd; ++i) {
            Member& member = m_island.members[size_t(m_island.order[i])];
            member.solved = true, member.still = still;
        }
    }

    // Мосты сверяются с путём решённых кусков. Сошлась за кадр хоть одна точка — она в задаче, а куски по концам моста решаются снова, вместе и с
    // начала кадра: ответ — тот же, что у острова целиком. whole — в задачу идут сразу все точки: ломающийся столбик собирался бы по одному телу и
    // каждый раз решался заново весь.
    bool rejoined(bool whole)
    {
        StepArray<char> again(m_island.pieces.size(), 0);
        bool any = false;
        for (size_t i = m_island.bridges(); i < m_island.links.size(); ++i) {
            Link& link = m_island.links[i];
            Quad gap = link.gap;
            for (size_t stage = 0; stage < m_frame.stages(); ++stage) gap += link.change(m_island.move(stage, link.a), m_island.move(stage, link.b)), link.taken |= Link::below(gap, 0) & link.whole;
            if (!link.taken) continue;
            any = again[size_t(m_island.members[size_t(link.a)].piece)] = again[size_t(m_island.members[size_t(link.b)].piece)] = true;
        }
        if (!any) return false;
        if (whole) {
            for (Link& link : m_island.links) link.taken = link.whole;
            std::fill(again.begin(), again.end(), char(1));
        }
        for (size_t k = 0; k < again.size(); ++k)
            for (size_t i = m_island.pieces[k].link; again[k] && i < m_island.pieces[k].linkEnd; ++i) m_island.links[i].reopen(contactOf(m_island.links[i]));
        for (Member& member : m_island.members)
            if (again[size_t(member.piece)]) member.solved = member.still = false, m_frame.states[size_t(member.body)] = member.start;
        m_island.divide();
        return true;
    }

    ConeFrame m_frame;
    StepArray<int>& m_seat; // место тела в острове; подвижное тело — ровно в одном острове
    RestingIslands& m_resting;
    IslandGraph m_island;
    ConePiece m_piece;
};

class Cones final : public ConeIslands {
public:
    // Острова — по меньшему телу; касания острова — по порядку списка; задания — подряд, не меньше kLeast касаний и доли потока.
    Cones(const PairList& list, const StepArray<int>& keys, size_t threads) : m_seat(list.data.size(), -1)
    {
        const size_t bodies = list.data.size();
        StepArray<size_t> end(bodies + 1, 0);
        for (const int key : keys)
            if (key >= 0) ++end[size_t(key) + 1];
        for (size_t body = 0; body < bodies; ++body)
            if (end[body + 1]) m_begin.push_back(m_total), m_total += end[body + 1], end[body + 1] = m_total - end[body + 1];
        m_begin.push_back(m_total), m_contacts.resize(m_total);
        for (size_t c = 0; c < keys.size(); ++c)
            if (keys[c] >= 0) m_contacts[end[size_t(keys[c]) + 1]++] = int(c);
        constexpr size_t kLeast = 8, kJobsPerThread = 4;
        const size_t fill = threads > 1 ? std::max(kLeast, m_total / (kJobsPerThread * threads) + 1) : m_total;
        for (size_t k = 0, from = 0; k + 1 < m_begin.size(); ++k)
            if (m_begin[k + 1] - from >= fill || k + 2 == m_begin.size()) m_jobEnd.push_back(k + 1), from = m_begin[k + 1];
    }

    size_t jobs() const override { return m_jobEnd.size(); }

    void solve(size_t job, PairList& list, const std::vector<Body>& bodies, StepArray<BodyState>& states, const Step& step, float maxSpin, int n,
               RestingIslands& resting) override
    {
        const int substeps = std::max(1, n / kMerge);
        const Real longer = Real(n) / substeps;
        IslandSolver solver({list, bodies, states, step, maxSpin, substeps, longer, longer * Real(step.h)}, m_seat, resting);
        for (size_t k = job ? m_jobEnd[job - 1] : 0; k < m_jobEnd[job]; ++k) solver.run(&m_contacts[m_begin[k]], m_begin[k + 1] - m_begin[k]);
    }

private:
    size_t m_total = 0;
    StepArray<size_t> m_begin;  // касания острова k — m_contacts[m_begin[k], m_begin[k + 1])
    StepArray<int> m_contacts;
    StepArray<size_t> m_jobEnd; // острова задания — [m_jobEnd[job − 1], m_jobEnd[job])
    StepArray<int> m_seat;
};

} // namespace

std::unique_ptr<ConeIslands> makeCones(const PairList& list, const StepArray<int>& keys, size_t threads)
{
    return std::make_unique<Cones>(list, keys, threads);
}

} // namespace kp::boxstep
