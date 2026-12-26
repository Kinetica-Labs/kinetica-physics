// Острова точного решателя: каждый решается целиком, одним потоком, сразу на все подшаги кадра. В задачу входят
// точки, что давили в прошлом кадре или сойдутся за этот (foresee); куски острова решает ConePiece, а мосты между
// ними сверяются по сдвигам решённых кусков (rejoined). Острова, не сдвинувшиеся за кадр, отмечаются покоящимися.

#include "ConeIslands.hpp"
#include "ConePiece.hpp"

#include <algorithm>
#include <utility>

namespace kp {
namespace {

// Подшагов кадра в одном подшаге острова: решение острова точно и при крупном подшаге.
constexpr int kSubstepsMerged = 4;
// Тел: большой остров решать заново после каждого сошедшегося моста дороже, чем один раз со всеми точками.
constexpr size_t kLargeIsland = 64;
// м: точка, которой по скоростям начала кадра до касания останется меньше этого, входит в задачу сразу.
constexpr float kJoinMargin = 1e-3f;

Float4 toFloat4(Float3 v) { return Float4{v.x, v.y, v.z, 0}; }

// Решает острова один за другим; память одна на все острова задания.
class IslandSolver {
public:
    IslandSolver(const ConeFrame& frame, StepArray<int>& memberIndexByBody, RestingIslands& resting)
        : m_frame(frame), m_memberIndex(memberIndexByBody), m_resting(resting), m_pieceSolver(m_frame, m_island) {}

    // Решает остров, касания которого — contacts[0, count) — номера в списке кадра.
    void run(const int* contacts, size_t count, const int* joints, size_t jointCount) {
        chooseSubstep(jointCount > 0);
        m_island.clear();
        m_island.edges.reserve(count);
        for (size_t i = 0; i < count; ++i) addEdge(contacts[i]);
        for (size_t i = 0; i < jointCount; ++i) addJoint(joints[i]);

        if (isMostlyClosed()) includeAllPoints();
        const auto hasExcluded = [](const IslandEdge& edge) { return edge.excludedPoints() != 0; };
        if (std::any_of(m_island.edges.begin(), m_island.edges.end(), hasExcluded)) foresee();

        m_island.splitIntoPieces();
        solvePieces();
        for (const IslandMember& member : m_island.members) {
            m_memberIndex[member.body] = -1;
            if (member.still) m_resting.markResting(member.body, m_frame.bodies[member.body]);
        }
    }

private:
    // Сочленённые тела ходят по дугам, и крупный подшаг теряет на них энергию: у них подшаг кадра.
    void chooseSubstep(bool hasJoints) {
        const int frameSubsteps = int(m_frame.substepRatio * m_frame.substeps + Real(0.5));
        m_frame.substeps = hasJoints ? frameSubsteps : std::max(1, frameSubsteps / kSubstepsMerged);
        m_frame.substepRatio = Real(frameSubsteps) / m_frame.substeps;
        m_frame.h = m_frame.substepRatio * Real(m_frame.step.h);
    }

    void addJoint(int row) {
        const PointLockRow& joint = (*m_frame.jointRows)[row];
        const int a = memberIndexOf(joint.a);
        const int b = memberIndexOf(joint.b);
        m_island.joints.push_back({row, a, b});
    }

    const Contact& contactOf(const IslandEdge& edge) const { return m_frame.list.contacts[edge.contact]; }
    const IslandMember& firstMemberOf(const Piece& piece) const {
        return m_island.members[m_island.membersByPiece[piece.bodyBegin]];
    }

    // Место тела среди тел острова; −1 — у тела без массы. Первая встреча заводит запись о теле.
    int memberIndexOf(int body) {
        if (!(m_frame.list.bodyData[body].inverseMass > 0)) return -1;
        int& index = m_memberIndex[body];
        if (index < 0) {
            index = int(m_island.members.size());
            IslandMember& added = m_island.members.emplace_back();
            added.body = body;
            added.start = m_frame.states[body];
        }
        return index;
    }

    // В задачу идут точки, что давили в прошлом кадре; остальные ждут вне её, пока не сойдутся. У касания с телом,
    // движимым извне, в задаче все точки: такое тело не уступит.
    void addEdge(int contactIndex) {
        IslandEdge& edge = m_island.edges.emplace_back();
        edge.contact = contactIndex;
        const Contact& contact = contactOf(edge);
        edge.a = memberIndexOf(contact.a());
        edge.b = memberIndexOf(contact.b());
        edge.allPoints = (1u << contact.pointCount) - 1;
        for (int k = 0; k < contact.pointCount; ++k)
            edge.includedPoints |= unsigned(contact.impulse.normal[k] > 0) << k;
        for (const int index : {edge.a, edge.b})
            if (edge.includedPoints && index >= 0) m_island.members[index].wasSupported = true;
        if (isDriven(m_frame.bodies[contact.a()]) || isDriven(m_frame.bodies[contact.b()]))
            edge.includedPoints = edge.allPoints;
        if (edge.excludedPoints()) edge.readGeometry(contact);
    }

    void includeAllPoints() {
        for (IslandEdge& edge : m_island.edges) edge.includedPoints = edge.allPoints;
    }

    // В большом острове сомкнуты точки у половины касаний: сходятся то одни, то другие, и собирать задачу на
    // каждую встречу дороже, чем взять все сразу. Падающему с зазорами столбику далёкие точки ни к чему.
    bool isMostlyClosed() const {
        if (m_island.members.size() <= kLargeIsland) return false;
        size_t closed = 0;
        for (const IslandEdge& edge : m_island.edges)
            closed += edge.includedPoints || (IslandEdge::pointsBelow(edge.separation, kJoinMargin) & edge.allPoints);
        return 2 * closed >= m_island.edges.size();
    }

    // Точки, что сойдутся за кадр, входят в задачу сразу: иначе каждая — ещё одна сборка. Те, что сойдутся в
    // свободном полёте тел, видны по их сдвигам; те, что сойдутся из-за посадки тела на севшее, — по остановкам.
    void foresee() {
        auto& edges = m_island.edges;
        const auto& members = m_island.members;
        const size_t stage = m_frame.lookAheadStage();
        m_island.allocateDisplacements(m_frame.stageCount());

        predictFreeFlight(stage, float(m_frame.duration()));
        const Piece wholeIsland{0, members.size(), 0, edges.size()};
        if (m_island.findJoiningPoints(wholeIsland, stage, kJoinMargin))
            for (IslandEdge& edge : edges) edge.includedPoints |= edge.joiningPoints;

        // Дальше — посадки на севшие: в куче (касаний больше тел) они редки; если держало всех, садиться некому.
        const auto wasSupported = [](const IslandMember& member) { return member.wasSupported; };
        if (edges.size() > members.size() || std::all_of(members.begin(), members.end(), wasSupported)) return;

        predictFreeFlight(stage,
                          float(m_frame.duration() + m_frame.h)); // последний толчок смотрит на подшаг дальше кадра
        for (IslandEdge& edge : edges)
            if (!edge.excludedPoints()) edge.readGeometry(contactOf(edge));
        m_island.includeContactsOfFollowers(stage, kJoinMargin);
    }

    // Сдвиг тела за time: time · (скорость начала кадра + прибавка от сил за весь кадр); путь вниз взят с запасом.
    void predictFreeFlight(size_t stage, float time) {
        const float frameSubsteps = float(m_frame.substepRatio * m_frame.substeps);
        for (size_t i = 0; i < m_island.members.size(); ++i) {
            const IslandMember& member = m_island.members[i];
            const BodySolverData& data = m_frame.list.bodyData[member.body];
            const Float3 linear = time * (member.start.linearVelocity + frameSubsteps * data.linearGain);
            const Float3 angular = time * (member.start.angularVelocity + frameSubsteps * data.angularGain);
            m_island.displacement(stage, int(i)) = {toFloat4(linear), toFloat4(angular)};
        }
    }

    // Куски решаются по очереди; пока какой-нибудь мост сходится, куски по его концам решаются заново. В большом
    // острове, а после первой сошедшейся встречи и в любом, в задачу сразу берутся все точки.
    void solvePieces() {
        bool includeAll = m_island.members.size() > kLargeIsland;
        do {
            for (const Piece& piece : m_island.pieces) {
                if (firstMemberOf(piece).solved) continue;
                const bool still = m_pieceSolver.solveFrame(piece);
                for (size_t i = piece.bodyBegin; i < piece.bodyEnd; ++i) {
                    IslandMember& member = m_island.members[m_island.membersByPiece[i]];
                    member.solved = true;
                    member.still = still;
                }
            }
        } while (m_island.hasBridges() && rejoined(std::exchange(includeAll, true)));
    }

    // Сошлась за кадр хоть одна точка моста — она входит в задачу, а куски по его концам решаются заново, вместе
    // и с начала кадра: ответ тот же, что у острова целиком. includeAll — в задачу сразу все точки: ломающийся
    // столбик иначе собирался бы по одному телу, каждый раз заново. Ответ — сошёлся ли какой-нибудь мост.
    bool rejoined(bool includeAll) {
        StepArray<char> repeatPiece(m_island.pieces.size(), 0);
        if (!markMeetingBridges(repeatPiece)) return false;
        if (includeAll) {
            includeAllPoints();
            std::fill(repeatPiece.begin(), repeatPiece.end(), char(1));
        }
        for (size_t k = 0; k < repeatPiece.size(); ++k) {
            if (!repeatPiece[k]) continue;
            for (size_t i = m_island.pieces[k].edgeBegin; i < m_island.pieces[k].edgeEnd; ++i)
                m_island.returnToStart(m_island.edges[i], m_frame.list.contacts[m_island.edges[i].contact]);
        }
        for (IslandMember& member : m_island.members) {
            if (!repeatPiece[member.piece]) continue;
            member.solved = false;
            member.still = false;
            m_frame.states[member.body] = member.start; // кусок начинает кадр заново
        }
        m_island.splitIntoPieces();
        return true;
    }

    // Мост сошёлся, если по сдвигам этапов зазор его точки стал меньше нуля; куски по его концам — в repeatPiece.
    bool markMeetingBridges(StepArray<char>& repeatPiece) {
        bool anyMeets = false;
        for (size_t i = m_island.firstBridge(); i < m_island.edges.size(); ++i) {
            IslandEdge& edge = m_island.edges[i];
            Float4 gap = edge.separation;
            for (size_t stage = 0; stage < m_frame.stageCount(); ++stage) {
                gap += edge.separationChange(m_island.displacement(stage, edge.a),
                                             m_island.displacement(stage, edge.b));
                edge.includedPoints |= IslandEdge::pointsBelow(gap, 0) & edge.allPoints;
            }
            if (!edge.includedPoints) continue;
            repeatPiece[m_island.members[edge.a].piece] = true;
            repeatPiece[m_island.members[edge.b].piece] = true;
            anyMeets = true;
        }
        return anyMeets;
    }

    ConeFrame m_frame;
    StepArray<int>& m_memberIndex; // по телам: место в острове, −1 — пока нет; подвижное тело — ровно в одном острове
    RestingIslands& m_resting;
    IslandGraph m_island;
    ConePiece m_pieceSolver;
};

// Острова кадра, разбитые на задания. Задание — острова подряд; решает его один поток.
class ConeIslandSet final : public ConeIslands {
public:
    ConeIslandSet(const ContactList& list, const StepArray<int>& islandOf, const StepArray<PointLockRow>& jointRows,
                  size_t threads)
        : m_memberIndex(list.bodyData.size(), -1) {
        const StepArray<size_t> islandOfKey = groupContactsByIsland(islandOf, jointRows, list.bodyData.size());
        groupJointsByIsland(jointRows, islandOfKey);
        splitIntoJobs(threads);
    }

    size_t jobs() const override { return m_jobEnd.size(); }

    void solve(size_t job, ContactList& list, const std::vector<Body>& bodies, StepArray<BodyState>& states,
               const SubstepSettings& step, float maxSpin, int frameSubsteps, const JointSet& joints,
               StepArray<PointLockRow>& jointRows, RestingIslands& resting) override {
        const ConeFrame frame{list, bodies, states, step, maxSpin, frameSubsteps, 1, Real(step.h), &joints, &jointRows};
        IslandSolver solver(frame, m_memberIndex, resting);
        for (size_t island = job ? m_jobEnd[job - 1] : 0; island < m_jobEnd[job]; ++island)
            solver.run(m_contacts.data() + m_begin[island], m_begin[island + 1] - m_begin[island],
                       m_joints.data() + m_jointBegin[island], m_jointBegin[island + 1] - m_jointBegin[island]);
    }

private:
    // Остров — касания и сочленения с одним ключом. Острова идут по возрастанию ключа, касания острова — в порядке
    // списка. Ответ — место острова по его ключу.
    StepArray<size_t> groupContactsByIsland(const StepArray<int>& islandOf, const StepArray<PointLockRow>& jointRows,
                                            size_t bodyCount) {
        StepArray<char> hasJoints(bodyCount, 0);
        for (const PointLockRow& row : jointRows)
            if (row.coneIsland >= 0) hasJoints[row.coneIsland] = 1;
        StepArray<size_t> next(bodyCount, 0); // по ключам: сколько касаний у острова, затем — куда лечь следующему
        for (const int key : islandOf)
            if (key >= 0) ++next[key];
        StepArray<size_t> islandOfKey(bodyCount, 0);
        size_t total = 0;
        for (size_t key = 0; key < bodyCount; ++key) {
            if (!next[key] && !hasJoints[key]) continue;
            islandOfKey[key] = m_begin.size();
            m_begin.push_back(total);
            const size_t count = next[key];
            next[key] = total;
            total += count;
        }
        m_begin.push_back(total);

        m_contacts.resize(total);
        for (size_t c = 0; c < islandOf.size(); ++c)
            if (islandOf[c] >= 0) m_contacts[next[islandOf[c]]++] = int(c);
        return islandOfKey;
    }

    // Сочленения острова — в порядке строк.
    void groupJointsByIsland(const StepArray<PointLockRow>& rows, const StepArray<size_t>& islandOfKey) {
        m_jointBegin.assign(m_begin.size(), 0);
        for (const PointLockRow& row : rows)
            if (row.coneIsland >= 0) ++m_jointBegin[islandOfKey[row.coneIsland] + 1];
        for (size_t i = 1; i < m_jointBegin.size(); ++i) m_jointBegin[i] += m_jointBegin[i - 1];
        m_joints.resize(m_jointBegin.back());
        StepArray<size_t> next = m_jointBegin;
        for (size_t r = 0; r < rows.size(); ++r)
            if (rows[r].coneIsland >= 0) m_joints[next[islandOfKey[rows[r].coneIsland]]++] = int(r);
    }

    // Задание берёт острова подряд, пока в нём не наберётся касаний на долю одного потока.
    void splitIntoJobs(size_t threads) {
        constexpr size_t kLeastContacts = 8; // меньше — задание не окупает передачи потоку
        constexpr size_t kJobsPerThread = 4; // заданий на поток: кончившие раньше потоки берут ещё
        const size_t total = m_begin.back();
        const size_t perJob = threads > 1 ? std::max(kLeastContacts, total / (kJobsPerThread * threads) + 1) : total;
        for (size_t island = 0, jobBegin = 0; island + 1 < m_begin.size(); ++island) {
            if (m_begin[island + 1] - jobBegin < perJob && island + 2 != m_begin.size()) continue;
            m_jobEnd.push_back(island + 1);
            jobBegin = m_begin[island + 1];
        }
    }

    StepArray<size_t> m_begin; // касания острова k — m_contacts[m_begin[k], m_begin[k + 1])
    StepArray<int> m_contacts;
    StepArray<size_t> m_jointBegin; // сочленения острова k — m_joints[m_jointBegin[k], m_jointBegin[k + 1])
    StepArray<int> m_joints;
    StepArray<size_t> m_jobEnd; // острова задания job — [m_jobEnd[job − 1], m_jobEnd[job])
    StepArray<int> m_memberIndex;
};

} // namespace

std::unique_ptr<ConeIslands> makeConeIslands(const ContactList& list, const StepArray<int>& islandOf,
                                             const StepArray<PointLockRow>& jointRows, size_t threads) {
    return std::make_unique<ConeIslandSet>(list, islandOf, jointRows, threads);
}

} // namespace kp
