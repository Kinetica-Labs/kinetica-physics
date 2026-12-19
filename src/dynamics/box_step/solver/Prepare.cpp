// Подготовка касаний к подшагам, как b3PrepareContactsTask у Box3D (contact_solver.c): по площадке пары — нормаль и
// касательные, трение и упругость, мягкость, плечи точек и тёплый старт из памяти прошлого кадра.

#include "ContactConstraint.h"
#include "../contact/Recycle.h"
#include "../collision/ReducePatch.h"
#include "../threads/ColorPass.h"

#include <algorithm>

namespace kp::boxstep {
namespace {

const ContactMemory kNoMemory{};

Symmetric<float> upperTriangle(const Matrix3x3& m)
{
    return {float(m.rows[0].x), float(m.rows[0].y), float(m.rows[0].z),
            float(m.rows[1].y), float(m.rows[1].z), float(m.rows[2].z)};
}

struct ContactSoftness {
    float biasRate, massScale, impulseScale;
};

// b3MakeSoft (Box3D, solver.h): ω = 2π·hz, a = 2ζ + hω, b = hω·a. Частота не выше 1/8 частоты подшагов;
// касание со статикой вдвое жёстче и вдвое меньше затухает, как contactSoftness и staticSoftness у Box3D.
ContactSoftness makeContactSoftness(const Step& step, bool staticContact)
{
    const float hz = std::min(step.contactHz, 0.125f * step.invH) * (staticContact ? 2.0f : 1.0f);
    const float omega = 2.0f * float(kPi) * hz, zeta = step.damping * (staticContact ? 0.5f : 1.0f);
    const float a = 2.0f * zeta + step.h * omega, b = step.h * omega * a;
    const float impulseScale = hz > 0 ? 1.0f / (1.0f + b) : 0.0f;
    const float massScale = b * impulseScale;
    return {a > 0 ? massScale * omega / a : 0.0f, massScale, impulseScale};
}

// Масса качения — обратная к сумме обратных инерций тел, Н·м·с на рад/с.
void prepareRolling(PatchMaterial<float>& patch, const Symmetric<float>& inverseInertiaA, const Symmetric<float>& inverseInertiaB)
{
    const F3 x = inverseInertiaA.apply({1, 0, 0}) + inverseInertiaB.apply({1, 0, 0});
    const F3 y = inverseInertiaA.apply({0, 1, 0}) + inverseInertiaB.apply({0, 1, 0});
    const F3 z = inverseInertiaA.apply({0, 0, 1}) + inverseInertiaB.apply({0, 0, 1});
    const auto inverseInertia = Matrix3x3::fromColumns(real(x), real(y), real(z));
    if (inverseInertia.determinant() > 0) patch.rollingMass = upperTriangle(inverseInertia.inverse());
}

// Скорость сближения точки до решения — для упругого отскока; нормальный импульс прошлого кадра той же точки
// (по номеру черты фигуры) — для тёплого старта.
void preparePoint(ContactConstraint& contact, int point, const ContactMemory& next, const ContactMemory& last,
                  const StepArray<BodyState>& states, float warm)
{
    if (contact.patch.restitution > 0) {
        const BodyState& a = states[contact.a];
        const BodyState& b = states[contact.b];
        const F3 armA = contact.armA(point), armB = contact.armB(point);
        contact.approach[point] = ((b.v + b.w.cross(armB)) - (a.v + a.w.cross(armA))).dot(contact.patch.normal);
    }
    for (int j = 0; j < last.count; ++j) {
        if (next.features[point] == last.features[j]) {
            contact.load.normal[point] = warm * last.normal[j];
            break;
        }
    }
}

// Поворот тела с опорной позы площадки; меньше angle — плечо остаётся, как у Box3D.
Rotation<float> turnSince(Quaternion now, Quaternion reference, float angle)
{
    const Quaternion q = now * reference.conjugate();
    const Real half = Real(0.5f * angle);
    if (q.x * q.x + q.y * q.y + q.z * q.z < half * half) return {{}, 1};
    return narrow(q);
}

// Площадка перенесена с прошлого кадра без поиска точек: плечи прежние, зазоры — заново (RecycledContactGaps).
void takeRecycledPoints(ContactConstraint& contact, ContactMemory& next, const ContactMemory& last, const ContactPair& pair,
                        const std::vector<Body>& bodies, const StepArray<BodyState>& states, const RecycledContactGaps& gaps,
                        float warm, float turn)
{
    contact.count = next.count = last.count;
    if (&next != &last) {
        next.anchors = last.anchors;
        next.features = last.features;
    }
    const ManifoldAnchors& anchors = next.anchors;
    if (anchors.pinnedA) contact.turnA = turnSince(bodies[contact.a].orientation, anchors.reference.turnA, turn);
    if (anchors.pinnedB) contact.turnB = turnSince(bodies[contact.b].orientation, anchors.reference.turnB, turn);
    contact.turned = contact.turnA.w < 1 || contact.turnB.w < 1;
    contact.gaps = &gaps.at(size_t(pair.recycledIndex));
    for (int i = 0; i < contact.count; ++i) preparePoint(contact, i, next, last, states, warm);
}

// Глубже четверти толщины тонкой детали касание жёсткое: иначе мягкое выталкивание (17 1/с при 60 Гц) не успевает,
// и разделяющая ось переворачивается сквозь стенку. Толстые тела так глубоко не входят и остаются мягкими. Зажатые
// стержень и кусок составного тела жёсткость раскачивает (ноги лошадки в чаше) — они мягкие; стенка (поперёк нормали
// шире kWallShare толщин) и цельное выпуклое тело (куб в столбике) — жёсткие.
constexpr float kFirmShare = 0.25f, kFirmBeta = 0.2f; // доля толщины; поправка жёсткого касания, доля 1/h
constexpr Real kWallShare = 4, kHalfRoot2 = Real(0.70710678118654752);

// Ширина детали вдоль единичного направления d мира: support(d) − support(−d), м.
Real partWidth(const Body& body, int part, const Vector3& d)
{
    const ConvexShape* shape = body.parts ? (*body.parts)[size_t(part)].shape.get() : body.shape.get();
    if (!shape) return Real(1e30);
    const Vector3 local = body.partPose(part).orientation.rotateInverse(d);
    return (shape->support(local) - shape->support(-local)).dot(local) + 2 * shape->radius;
}

// Толщина более тонкой детали пары вдоль нормали, м; 0 — касание всегда мягкое: деталь не стенка, а стержень (вдоль
// одного направления поперёк нормали длиннее kWallShare толщин) или кусок составного тела.
float firmWidth(const ContactPair& pair, const std::vector<Body>& bodies)
{
    const Vector3 n = pair.manifold.normal;
    const Real widthA = partWidth(bodies[size_t(pair.a)], pair.partA, n), widthB = partWidth(bodies[size_t(pair.b)], pair.partB, n);
    const bool thinA = widthA <= widthB;
    const Body& body = bodies[size_t(thinA ? pair.a : pair.b)];
    const int part = thinA ? pair.partA : pair.partB;
    const Real thin = std::min(widthA, widthB);
    if (thin > Real(1e29)) return float(thin);
    const Vector3 raw = (n.x < -0.5 || n.x > 0.5) ? Vector3{n.y, -n.x, 0} : Vector3{0, n.z, -n.y};
    const Vector3 t1 = (1 / raw.length()) * raw, t2 = n.cross(t1);
    Real across = partWidth(body, part, t1), along = across;
    for (const Vector3& d : {t2, kHalfRoot2 * (t1 + t2), kHalfRoot2 * (t1 - t2)}) {
        const Real width = partWidth(body, part, d);
        across = std::min(across, width), along = std::max(along, width);
    }
    const bool wall = across >= kWallShare * thin, rod = along >= kWallShare * thin;
    return wall || !(rod || body.parts) ? float(thin) : 0.0f;
}

// Новая площадка: до четырёх точек (ReducePatch), плечо — от центра тела к середине между точками фигур.
void takeNewPoints(ContactConstraint& contact, ContactMemory& next, const ContactMemory& last, const ContactPair& pair,
                   const std::vector<Body>& bodies, const StepArray<BodyState>& states, float warm)
{
    const auto selected = vertices(pair, bodies);
    contact.count = next.count = selected.count;
    RecycledContacts::remember(next.anchors, bodies[contact.a], bodies[contact.b], pair);
    next.anchors.width = firmWidth(pair, bodies);
    for (int i = 0; i < contact.count; ++i) {
        const ContactPoint& point = pair.manifold.points[selected.ids[i]];
        const Vector3 middle = 0.5 * (point.onA + point.onB);
        next.anchors.a[i] = middle - bodies[contact.a].position;
        next.anchors.b[i] = middle - bodies[contact.b].position;
        next.anchors.gap[i] = float(point.separation);
        next.features[i] = point.id;
        preparePoint(contact, i, next, last, states, warm);
    }
}

void takePoints(ContactConstraint& contact, ContactMemory& next, const ContactMemory& last, const ContactPair& pair,
                const std::vector<Body>& bodies, const StepArray<BodyState>& states, const RecycledContactGaps& gaps,
                float warm, float turn)
{
    contact.anchors = &next.anchors;
    contact.turnA = contact.turnB = {{}, 1};
    contact.turned = false;
    if (pair.recycledIndex >= 0) takeRecycledPoints(contact, next, last, pair, bodies, states, gaps, warm, turn);
    else takeNewPoints(contact, next, last, pair, bodies, states, warm);
    contact.patch.firm = kFirmShare * next.anchors.width;
}

// Нормаль и касательные площадки, трение — среднее геометрическое, упругость — большая из двух, как у Box3D.
void setMaterial(ContactConstraint& contact, const ContactPair& pair, const std::vector<Body>& bodies,
                 const StepArray<BodySolverData>& data, const Step& step, const std::array<ContactSoftness, 2>& softness)
{
    PatchMaterial<float>& patch = contact.patch;
    contact.a = pair.a, contact.b = pair.b;
    const BodySolverData& a = data[contact.a];
    const BodySolverData& b = data[contact.b];
    patch.normal = narrow(pair.manifold.normal);
    const F3 n = patch.normal;
    patch.t1 = unit((n.x < -0.5f || n.x > 0.5f) ? F3{n.y, -n.x, 0} : F3{0, n.z, -n.y});
    patch.t2 = patch.t1.cross(n);
    patch.friction = rootOf(float(bodies[contact.a].friction) * float(bodies[contact.b].friction));
    patch.restitution = float(std::max(bodies[contact.a].restitution, bodies[contact.b].restitution));
    patch.rolling = step.rolling;
    const ContactSoftness& chosen = softness[!a.moving || !b.moving];
    patch.bias = chosen.biasRate, patch.massScale = chosen.massScale, patch.impulseScale = chosen.impulseScale;
    patch.firmBias = kFirmBeta * step.invH;
}

// Касательный импульс хранится вектором в мире: новые касательные площадки берут его проекции.
void warmFriction(ContactConstraint& contact, const ContactMemory& last, float warm)
{
    contact.load.tangent1 = warm * contact.patch.t1.dot(narrow(last.tangent));
    contact.load.tangent2 = warm * contact.patch.t2.dot(narrow(last.tangent));
    contact.load.twist = warm * last.twist, contact.load.rolling = warm * narrow(last.rolling);
}

unsigned char bodyRoles(const BodySolverData& a, const BodySolverData& b)
{
    return a.dynamic | (b.dynamic << 1) | ((a.invMass > 0) << 2) | ((b.invMass > 0) << 3);
}

// Заранее нумеруем выходы. При переносе всех площадок по тем же номерам
// каждая задача может обновить свою старую запись на месте.
struct Slots {
    StepArray<const ContactPair*> active;
    bool retained = true;

    Slots(const std::vector<ContactPair>& pairs, size_t previous, bool parallel)
    {
        if (parallel) active.reserve(pairs.size());
        size_t slot = 0;
        for (const ContactPair& pair : pairs) {
            if (!pair.manifold.count && pair.recycledIndex < 0) continue;
            retained &= pair.recycledIndex >= 0 && size_t(pair.recycledIndex) == slot;
            ++slot;
            if (parallel) active.push_back(&pair);
            else if (!retained) return;
        }
        retained &= slot == previous;
    }
};

struct Prepared {
    bool sameTopology = true, bounce = false, dropped = false;
};

struct Preparation {
    const Slots& slots;
    const std::vector<ContactPair>& pairs;
    const std::vector<Body>& bodies;
    const StepArray<BodySolverData>& data;
    const StepArray<BodyState>& states;
    const std::vector<ContactMemory>& memories;
    const Step& step;
    const RecycledContactGaps& gaps;
    float warm;
    std::array<ContactSoftness, 2> softness;

    // Память пары с прошлого кадра или nullptr. Записи отсортированы по ключу, курсор идёт вперёд вместе с парами.
    const ContactMemory* findLast(const ContactPair& pair, const PairFinder::Key& key, size_t slot, size_t& cursor) const
    {
        const auto before = [](const ContactMemory& memory, const EntryKey& k) { return memory.key < k; };
        if (slots.retained) cursor = slot;
        else if (cursor == kNoPlace) seekEntry(memories, key, &cursor, before);
        else while (cursor < memories.size() && memories[cursor].key < key) ++cursor;
        const bool found = cursor < memories.size() && memories[cursor].key == key &&
            (pair.recycledIndex >= 0 || RecycledContacts::sameShapes(memories[cursor].anchors, bodies[pair.a], bodies[pair.b], key));
        return found ? &memories[cursor] : nullptr;
    }

    template<bool parallel>
    Prepared fill(size_t begin, size_t end, RawArray<ContactConstraint>& contacts, std::vector<ContactMemory>& destination) const
    {
        Prepared result;
        size_t cursor = begin ? kNoPlace : 0;
        for (size_t i = begin; i < end; ++i) {
            const ContactPair& pair = parallel ? *slots.active[i] : pairs[i];
            if (!parallel && !pair.manifold.count && pair.recycledIndex < 0) continue;
            const size_t slot = parallel ? i : contacts.size();
            const PairFinder::Key key{pair.a, pair.b, pair.partA, pair.partB};
            const ContactMemory* found = findLast(pair, key, slot, cursor);
            const ContactMemory& last = found ? *found : kNoMemory;
            ContactMemory& entry = destination[slot];
            if (!slots.retained) {
                entry.key = key;
                entry.color = last.color;
            }
            ContactConstraint& contact = parallel ? contacts.make(slot) : contacts.emplace_back();
            contact.memorySlot = int(slot);
            setMaterial(contact, pair, bodies, data, step, softness);
            takePoints(contact, entry, last, pair, bodies, states, gaps, warm, step.anchorTurn);
            if (!contact.count) {
                if (parallel) result.dropped = true;
                else contacts.pop_back();
                continue;
            }
            const unsigned char roles = bodyRoles(data[contact.a], data[contact.b]);
            result.sameTopology &= found && cursor == slot && roles == last.bodyRoles;
            entry.bodyRoles = roles;
            if (contact.patch.rolling > 0) prepareRolling(contact.patch, data[contact.a].inverseInertia, data[contact.b].inverseInertia);
            warmFriction(contact, last, warm);
            result.bounce |= contact.patch.restitution > 0;
        }
        return result;
    }
};

// После редукции многоугольника за полосой 20 мм может не остаться точек.
// При уплотнении одновременно переносим запись памяти и указатель на плечи.
void compact(PairList& out, std::vector<ContactMemory>& entries)
{
    size_t to = 0;
    for (size_t from = 0; from < out.contacts.size(); ++from) {
        if (!out.contacts[from].count) continue;
        if (to != from) {
            entries[to] = entries[from];
            ContactConstraint& contact = out.contacts[to];
            contact = out.contacts[from];
            contact.memorySlot = int(to);
            contact.anchors = &entries[to].anchors;
        }
        ++to;
    }
    out.contacts.resize(to);
    entries.resize(to);
    out.sameTopology = false;
}

// Куски составного тела (не стенка и не цельное тело: firm = 0), касающиеся одного тела, держат пару вместе, как M пружин
// параллельно: пара жёстче одной площадки в M раз, частота — в √M, и звенья цепи торов раскачивались (study-stage-energy).
// Частота каждой такой площадки — contactHz / √M, у пары в целом — contactHz. Площадки пары идут подряд: список упорядочен по ключу.
void softenCompoundPairs(PairList& out, const StepArray<BodySolverData>& data, const Step& step)
{
    const auto loose = [&](size_t i) { return out.contacts[i].patch.firm == 0; };
    for (size_t begin = 0, end = 0; begin < out.contacts.size(); begin = end) {
        const ContactConstraint& first = out.contacts[begin];
        int shared = 0;
        for (end = begin; end < out.contacts.size() && out.contacts[end].a == first.a && out.contacts[end].b == first.b; ++end) shared += loose(end);
        if (shared < 2) continue;
        Step softer = step;
        softer.contactHz = std::min(step.contactHz, 0.125f * step.invH) / std::sqrt(float(shared));
        const ContactSoftness soft = makeContactSoftness(softer, !data[first.a].moving || !data[first.b].moving);
        for (size_t i = begin; i < end; ++i)
            if (loose(i)) out.contacts[i].patch.bias = soft.biasRate, out.contacts[i].patch.massScale = soft.massScale, out.contacts[i].patch.impulseScale = soft.impulseScale;
    }
}

} // namespace

void prepare(PairList& out, const std::vector<ContactPair>& pairs, const std::vector<Body>& bodies,
             const StepArray<BodySolverData>& data, const StepArray<BodyState>& states, std::vector<ContactMemory>& memories,
             std::vector<ContactMemory>& next, const Step& step, const RecycledContactGaps& gaps, float warmScale)
{
    const bool parallel = out.task && pairs.size() >= kParallelContacts;
    const Slots slots(pairs, memories.size(), parallel);
    const size_t count = parallel ? slots.active.size() : pairs.size();
    std::vector<ContactMemory>& destination = slots.retained ? memories : next;
    if (!slots.retained) destination.resize(count);
    out.bodies = data.data();
    const Preparation plan{slots, pairs, bodies, data, states, memories, step, gaps, warmScale,
                           {makeContactSoftness(step, false), makeContactSoftness(step, true)}};
    if (!parallel) {
        out.contacts.reserve(count);
        const Prepared result = plan.fill<false>(0, count, out.contacts, destination);
        out.sameTopology = result.sameTopology && out.contacts.size() == memories.size();
        out.bounce = result.bounce;
        if (!slots.retained) next.resize(out.contacts.size()), memories.swap(next);
        softenCompoundPairs(out, data, step);
        return;
    }
    out.contacts.resize(count);
    constexpr size_t grain = 32;
    StepArray<Prepared> results((count + grain - 1) / grain);
    if (count) {
        ColorPass{out.task}.run(FrameStage::prepare, count, kParallelContacts, grain, [&](size_t begin, size_t end) {
            results[begin / grain] = plan.fill<true>(begin, end, out.contacts, destination);
        });
    }
    bool dropped = false;
    for (const Prepared& result : results) {
        out.sameTopology &= result.sameTopology;
        out.bounce |= result.bounce;
        dropped |= result.dropped;
    }
    if (dropped) compact(out, destination);
    out.sameTopology &= out.contacts.size() == memories.size();
    if (!slots.retained) memories.swap(next);
    softenCompoundPairs(out, data, step);
}

// Импульсы кадра — в память касаний, как b3StoreImpulses у Box3D; касательный — вектором в мире.
void store(const PairList& list, std::vector<ContactMemory>& memories)
{
    ColorPass{list.task}.run(FrameStage::store, list.contacts.size(), kParallelContacts, 32, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; ++i) {
            const ContactConstraint& contact = list.contacts[i];
            ContactMemory& entry = memories[size_t(contact.memorySlot)];
            const WarmLoad<float>& load = contact.scalar < 0 ? contact.load
                                                             : static_cast<const WarmLoad<float>&>(list.scalar[size_t(contact.scalar)].load);
            entry.normal = load.normal;
            entry.tangent = real(load.tangent1 * contact.patch.t1 + load.tangent2 * contact.patch.t2);
            entry.rolling = real(load.rolling), entry.twist = load.twist;
        }
    });
}

} // namespace kp::boxstep
