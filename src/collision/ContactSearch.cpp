// Поиск касаний основного шага (RealtimeStep), как b3Collide у Box3D, но каждый кадр заново: допуска, при
// котором прежние точки «ещё годятся», нет. Соседей даёт дерево (Neighbours) по возрастанию ключей, касания
// прошлого кадра лежат в том же порядке, и запись прежнего касания находится рядом: от неё берутся импульсы и
// выбор точек. Участки по 64 соседа считаются параллельно и склеиваются по порядку, поэтому ответ не зависит
// от числа потоков. Не путать с PairFinder: он ищет пары для точного шага

#include "InheritImpulses.hpp"
#include "ContactFromManifold.hpp"
#include "collision/contact_patch/BoxPatch.hpp"
#include "collision/contact_patch/FacetPatch.hpp"
#include "collision/narrowphase/ClosestPoints.hpp"
#include "threads/FrameScheduler.hpp"
#include "ContactSearch.hpp"

#include <algorithm>
#include <cstring>
#ifdef __SSE2__
#include <emmintrin.h>
#endif

namespace kp {
namespace {

constexpr size_t kRangePairs = 64;   // соседей в одном участке: участок — задание для потока
constexpr size_t kGrowthDivisor = 8; // запас памяти под новые касания: восьмая часть прежнего числа
constexpr std::uint64_t kHashFactor = 0x9E3779B97F4A7C15ull; // 2⁶⁴ / золотое сечение: множитель хэша

// Четыре числа в регистре: первый отсев считает сразу три оси мира, четвёртое число нужно только у half.
using Float4 = float __attribute__((vector_size(16)));

inline Float4 quad(const float (&from)[4]) {
    Float4 to;
    std::memcpy(&to, from, sizeof to);
    return to;
}

inline bool anyLane(decltype(Float4{} < Float4{}) mask) {
#ifdef __SSE2__
    return _mm_movemask_ps(_mm_castsi128_ps(__m128i(mask))) != 0;
#else
    return (mask[0] | mask[1] | mask[2] | mask[3]) != 0;
#endif
}

// Рамки двух частей разошлись на весь кадр: вдоль какой-то оси мира зазор между ними больше половины суммы
// сближения пары вдоль оси и длины её сдвига за кадр — так PairMotion::needed при kTurned = ½ решает, нужно ли
// паре касание (теорема о разделяющей оси); в коде зазор удвоен, чтобы не делить. Корень из суммы квадратов
// считается редко: зазор больше суммы составляющих сдвига доказывает разделение без него, а зазор, не
// положительный ни на одной оси, — что рамки сошлись.
bool boxesApart(const CoarseBox& a, const CoarseBox& b) {
    const Float4 between = quad(b.centre) - quad(a.centre);
    const Float4 move = quad(b.shift) - quad(a.shift);
    const Float4 zero{};
    const auto isBehind = between < zero;
    const Float4 gap = 2 * ((isBehind ? -between : between) - (quad(a.half) + quad(b.half))) -
                       (isBehind ? move : -move);

    const Float4 size = move < zero ? -move : move;
    const float sumOfComponents = size[0] + size[1] + size[2];
    if (anyLane(gap > Float4{sumOfComponents, sumOfComponents, sumOfComponents, sumOfComponents})) return true;
    if (!anyLane(gap > zero)) return false;

    const float square = size[0] * size[0] + size[1] * size[1] + size[2] * size[2];
    const float pathLength = rootOf(square);
    return anyLane(gap > Float4{pathLength, pathLength, pathLength, pathLength});
}

// Пары тел, которым сочленение запрещает касаться, по возрастанию номеров.
std::vector<std::pair<int, int>> jointedPairs(const JointSet& joints) {
    std::vector<std::pair<int, int>> pairs;
    for (const Joint& joint : joints)
        if (!joint.collides()) pairs.emplace_back(std::min(joint.a, joint.b), std::max(joint.a, joint.b));
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

// Перемешанный ключ пары: проход решателя расставляет касания по нему (ContactSchedule), а не по порядку
// самих ключей. Тот идёт по кругу стенок составного тела, и проход с одной итерацией копил бы перекос:
// вложенное ведро проваливалось.
std::uint32_t hashPairKey(const EntryKey& key) {
    std::uint64_t hash = 0;
    for (int part : key) {
        hash = (hash ^ std::uint32_t(part)) * kHashFactor;
        hash ^= hash >> 29;
    }
    return std::uint32_t(hash >> 32);
}

// Ребро графа касаний; lastEdge — ребро этой пары в прошлом кадре или nullptr.
ContactEdge edgeOf(const Contact& contact, const ContactEdge* lastEdge, bool isUnchanged) {
    ContactEdge edge;
    edge.a = contact.a();
    edge.b = contact.b();
    edge.keyHash = hashPairKey(contact.key);
    edge.pointCount = contact.pointCount;
    edge.isActiveA = contact.isDynamicA;
    edge.isActiveB = contact.isDynamicB;
    edge.isUnchanged = isUnchanged;
    edge.solvedByPasses = lastEdge && lastEdge->solvedByPasses;
    const std::array<float, 4>& impulses = contact.impulse.normal;
    edge.hadImpulse = impulses[0] + impulses[1] + impulses[2] + impulses[3] > 0;
    edge.hasRestitution = contact.restitution > 0;
    return edge;
}

} // namespace

// Один кадр поиска: соседи из дерева → касания → импульсы прошлого кадра → рёбра графа.
struct ContactSearch::FrameSearch {
    ContactSearch& search;
    const std::vector<Body>& bodies;
    const FrameContacts& last;
    const Rules& rules;
    StageRunner runner;
    PartPlacement& placement = search.m_placement;

    using Neighbour = Neighbours::Pair;

    // Касания одного участка соседей.
    struct Block {
        RawArray<Contact> contacts;
        StepArray<ContactEdge> edges;
        size_t cursor = kNoPlace; // место среди касаний прошлого кадра, до которого дошёл обход
        size_t begin = 0;         // место первого касания участка среди касаний этого кадра
        size_t lastBegin = 0;     // и среди касаний прошлого
        bool sameAsLast = true;   // каждое касание — прежнее, на прежнем месте относительно первого
        bool hasRestitution = false;
        bool isInPlace() const { return sameAsLast && lastBegin == begin; }
    };

    // Малая сцена идёт одним участком, большая — участками в потоках. Заодно перестраивается дерево: касания
    // его не читают, а расписанию кадра нужны его области (ContactSchedule).
    Summary run(FrameContacts& now) const {
        const bool inParallel = runner.scheduler && shouldRunParallel(search.m_neighbours.size(), kParallelPairs);
        Summary found = inParallel ? runParallel(now) : runSerial(now);
        found.sameTopology &= now.edges.size() == last.edges.size();
        return found;
    }

    Summary runSerial(FrameContacts& now) const {
        placement.tree.rebuild();
        now.contacts.clear();
        now.contacts.reserve(last.contacts.size() + last.contacts.size() / kGrowthDivisor);
        now.edges.clear();

        Block block;
        block.cursor = 0; // участок один и идёт от начала касаний прошлого кадра
        for (const Neighbours::Range& range : search.m_neighbours.ranges(kNoPlace))
            scan(range, now.contacts, now.edges, block);

        Summary found;
        found.sameTopology = now.edges.empty() || block.isInPlace();
        found.hasRestitution = block.hasRestitution;
        return found;
    }

    // Перестройка дерева — одно из заданий, наравне с участками.
    Summary runParallel(FrameContacts& now) const {
        const StepArray<Neighbours::Range> ranges = search.m_neighbours.ranges(kRangePairs);
        StepArray<Block> blocks(ranges.size());
        const size_t rebuildJobs = placement.tree.needsRebuild();
        runner.runJobs(FrameStage::Search, rebuildJobs + blocks.size(), [&](size_t job) {
            if (job < rebuildJobs) {
                placement.tree.rebuild();
                return;
            }
            const size_t i = job - rebuildJobs;
            blocks[i].contacts.reserve(ranges[i].size());
            blocks[i].edges.reserve(ranges[i].size());
            scan(ranges[i], blocks[i].contacts, blocks[i].edges, blocks[i]);
        });
        return merge(blocks, now);
    }

    // Склеивает касания участков по порядку участков.
    Summary merge(StepArray<Block>& blocks, FrameContacts& now) const {
        Summary found;
        size_t total = 0;
        for (Block& block : blocks) {
            block.begin = total;
            total += block.contacts.size();
            found.hasRestitution |= block.hasRestitution;
            found.sameTopology &= block.contacts.empty() || block.isInPlace();
        }
        now.contacts.resize(total);
        now.edges.resize(total);

        const auto copyBlock = [&](size_t i) {
            const Block& block = blocks[i];
            if (block.edges.empty()) return;
            std::memcpy(static_cast<void*>(now.contacts.begin() + block.begin), block.contacts.begin(),
                        block.contacts.size() * sizeof(Contact));
            std::copy(block.edges.begin(), block.edges.end(), now.edges.begin() + std::ptrdiff_t(block.begin));
        };
        if (total >= kParallelContacts)
            runner.runJobs(FrameStage::Merge, blocks.size(), copyBlock);
        else
            for (size_t i = 0; i < blocks.size(); ++i) copyBlock(i);
        return found;
    }

    // Касания соседей одного участка; block помнит, как они стоят относительно прошлого кадра.
    template<class Contacts, class Edges>
    void scan(Neighbours::Range pairs, Contacts& contacts, Edges& edges, Block& block) const {
        const bool sameRules = search.m_jointed == search.m_wereJointed;
        for (const size_t i : meetingIndices(pairs)) {
            Neighbour& pair = pairs.begin[i];
            if (!allowed(pair)) continue;

            addTouch(pair, sameRules, contacts, edges, block);
            addMeeting(pair, contacts, edges, block);
        }
    }

    // Касание пары по формам; ничего не добавляет, если касания нет.
    template<class Contacts, class Edges>
    void addTouch(Neighbour& pair, bool sameRules, Contacts& contacts, Edges& edges, Block& block) const {
        const Contact* previous = lastContact(pair.key, block.cursor);
        // Вход расчёта прежний до бита — прежним будет и ответ.
        const bool isUnchanged = sameRules && placement.isInputUnchanged[pair.key[0]] &&
                                 placement.isInputUnchanged[pair.key[1]];
        if (isUnchanged && !previous) return;

        const size_t index = contacts.size();
        const Contact* contact = addContact(pair, previous, isUnchanged, contacts);
        if (!contact) return;

        block.hasRestitution |= contact->restitution > 0;
        const ContactEdge* lastEdge = previous ? &last.edges[previous - last.contacts.begin()] : nullptr;
        edges.push_back(edgeOf(*contact, lastEdge, isUnchanged));
        updateSameAsLast(edges.back(), lastEdge, index, block);
    }

    // Номера соседей участка, чьи рамки сойдутся за кадр. Написано без ветвлений: исход у соседних пар не угадать.
    StepArray<size_t> meetingIndices(Neighbours::Range pairs) const {
        StepArray<size_t> closePairs(pairs.size());
        size_t count = 0;
        for (size_t i = 0; i < pairs.size(); ++i) {
            const Neighbour& pair = pairs.begin[i];
            closePairs[count] = i;
            count += !boxesApart(placement.coarseBoxes[pair.partA], placement.coarseBoxes[pair.partB]) &&
                     !slackLasts(pair);
        }
        closePairs.resize(count);
        return closePairs;
    }

    // Пара, которую расчёт уже находил врозь, остаётся врозь, пока хватает запаса pair.slack: зазора сверх
    // запаса касания плюс пути поворотов на тот момент (remember). Поверхности сблизились не больше, чем на
    // сумму трёх величин: сдвиг центров с того момента (moved), движение пары в этом кадре (move) и повороты
    // (turned). Пока сумма меньше запаса, касания нет.
    bool slackLasts(const Neighbour& pair) const {
        const CoarseBox& boxA = placement.coarseBoxes[pair.partA];
        const CoarseBox& boxB = placement.coarseBoxes[pair.partB];
        const Real turned = placement.rotationPath[pair.partA] + placement.rotationPath[pair.partB] +
                            (boxA.half[3] + boxB.half[3]);
        if (!(turned < pair.slack)) return false;

        const Float4 moved = quad(boxB.centre) - quad(boxA.centre) -
                             Float4{pair.between[0], pair.between[1], pair.between[2], 0};
        const Float4 move = quad(boxB.shift) - quad(boxA.shift);
        const auto lengthOf = [](Float4 v) { return rootOf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
        return lengthOf(moved) + lengthOf(move) + turned < pair.slack;
    }

    // Запоминает пару, которую расчёт нашёл врозь на gap, м: где были центры и сколько запаса у неё осталось.
    void remember(Neighbour& pair, Real gap) const {
        const CoarseBox& boxA = placement.coarseBoxes[pair.partA];
        const CoarseBox& boxB = placement.coarseBoxes[pair.partB];
        for (int k = 0; k < 3; ++k) pair.between[k] = boxB.centre[k] - boxA.centre[k];
        pair.slack = gap - (kSpeculativeDistance + kContactDistance) + placement.rotationPath[pair.partA] +
                     placement.rotationPath[pair.partB];
    }

    // Могут ли части касаться: хоть у одной есть масса, фильтры пропускают, сочленение не запрещает.
    bool allowed(const Neighbour& pair) const {
        const ContactProperties& a = placement.contactProperties[pair.partA];
        const ContactProperties& b = placement.contactProperties[pair.partB];
        if ((a.isStatic && b.isStatic) || !touches(a.filter, b.filter)) return false;
        const auto& jointed = search.m_jointed;
        return jointed.empty() ||
               !std::binary_search(jointed.begin(), jointed.end(), std::make_pair(pair.key[0], pair.key[1]));
    }

    // Касание этой пары в прошлом кадре или nullptr. Пары идут по возрастанию ключей, и cursor идёт по
    // касаниям прошлого кадра вместе с ними. У пары с другой формой касание другое.
    const Contact* lastContact(const EntryKey& key, size_t& cursor) const {
        const ContactArray& contacts = last.contacts;
        if (cursor == kNoPlace) {
            seekEntry(contacts, key, &cursor,
                      [](const Contact& contact, const EntryKey& wanted) { return earlierKey(contact.key, wanted); });
        } else {
            while (cursor < contacts.size() && earlierKey(contacts[cursor].key, key)) ++cursor;
        }
        if (cursor >= contacts.size() || !sameKey(contacts[cursor].key, key)) return nullptr;
        const bool isReshaped = placement.isReshaped[key[0]] || placement.isReshaped[key[1]];
        return isReshaped ? nullptr : &contacts[cursor];
    }

    // Добавляет касание пары в contacts; nullptr — касания нет. При прежнем входе берётся прежнее без
    // расчёта.
    template<class Contacts>
    Contact* addContact(Neighbour& pair, const Contact* previous, bool isUnchanged, Contacts& contacts) const {
        Contact& contact = contacts.emplace_back();
        if (isUnchanged) {
            contact = *previous;
        } else if (!touch(pair, previous, contact)) {
            contacts.pop_back();
            return nullptr;
        }
        setMaterial(pair, contact);
        if (previous && !isUnchanged) inherit(*previous, contact);
        return &contact;
    }

    // Держит ли сочленение тело, которому принадлежит часть part.
    bool isLinked(int part) const {
        return !search.m_isLinked.empty() && search.m_isLinked[size_t(placement.owners[size_t(part)].first)];
    }

    // Точки касания пары в этом кадре; false — касания нет, и пара запоминается как разошедшаяся. Касание
    // нужно, если зазор меньше kSpeculativeDistance плюс сближение пары за кадр: иначе быстрое тело входило
    // бы в опору, не получив площадки. Исключение — быстрое тело против неподвижного: его останавливает
    // проверка пути (sweepFraction), а площадка издали дала бы удар в воздухе. Против подвижного проверки
    // пути нет: в падающем столбике куб иначе входил в остановленный под ним куб. И у быстрого тела на
    // сочленении проверки пути нет: конец кадра остановил бы его одного, а сосед по сочленению шёл бы дальше — два
    // бруска, упавшие на пол на 3,7 м/с, расходились на 25 мм. Сочленение самой опоры не в счёт: за неё держится
    // нить мыши в окне, и тогда без проверки пути остались бы все тела над полом.
    bool touch(Neighbour& pair, const Contact* previous, Contact& contact) const {
        const PlacedPart& a = placement.parts[pair.partA];
        const PlacedPart& b = placement.parts[pair.partB];
        const PairMotion motion{b.shift - a.shift, a.rotationShift + b.rotationShift, kSpeculativeDistance};
        const bool isPathChecked = (a.isFast && b.isFixed && !isLinked(pair.partA)) ||
                                   (b.isFast && a.isFixed && !isLinked(pair.partB));
        const Real band = kSpeculativeDistance +
                          (isPathChecked ? Real(0) : motion.shift.length() + motion.rotationShift);
        Real separationBound = 0; // м: на столько тела разошлись, если касания нет
        // Звено цепи за кадр успевает развернуться, и по скоростям начала кадра о сближении звеньев не судят.
        const bool mayTurnBack = !search.m_isLinked.empty() && search.m_isLinked[size_t(pair.key[0])] &&
                                 search.m_isLinked[size_t(pair.key[1])];
        const Within within{band + kContactDistance, isPathChecked || mayTurnBack ? nullptr : &motion, separationBound,
                            mayTurnBack};

        contact.key = pair.key;
        if (!collide(pair, within, previous, contact)) {
            remember(pair, separationBound);
            return false;
        }
        return mayTurnBack || !wouldStrike(contact, motion) || !passesBy(pair, motion);
    }

    // Решатель останавливает тела у плоскости касания и на подшаг вперёд, поэтому путь смотрят немного дальше кадра.
    static constexpr Real kPathAhead = Real(1.25); // кадров

    // Тела ещё врозь, но плоскость касания остановит их уже в этом кадре.
    static bool wouldStrike(const Contact& contact, const PairMotion& motion) {
        Real gap = std::numeric_limits<Real>::infinity();
        for (size_t k = 0; k < contact.pointCount; ++k) gap = std::min(gap, Real(contact.points[k].separation));
        return gap > kContactDistance && kPathAhead * -toReal(contact.normal).dot(motion.shift) > gap;
    }

    // Разминутся ли части. Плоскость касания взята в начале кадра: мяч, летящий над самым кубом, видит у его угла
    // плоскость, стоящую наискось поперёк пути, и отскочил бы от воздуха.
    //
    // Часть b проходит свой путь относительно a. Между ближайшими точками стоит плоскость, разделяющая части: пока не
    // пройден зазор вдоль её нормали, встречи нет, и на столько можно продвинуться (TimeOfImpact.hpp). Если вдоль неё
    // части больше не сближаются, они уже не сойдутся. Поворот в путь не входит: части, которые прошли бы ближе
    // rotationShift, разминувшимися не считаются.
    bool passesBy(const Neighbour& pair, const PairMotion& motion) const {
        constexpr int kMaxAdvances = 25;
        const Body& a = placement.proxies[pair.partA];
        const Body& b = placement.proxies[pair.partB];
        const Real nearest = kContactDistance + motion.rotationShift; // м: ближе — встреча
        Transform pose = b.shapePose();
        Real passed = 0; // кадров
        for (int i = 0; i < kMaxAdvances && passed < kPathAhead; ++i) {
            pose.position = b.shapePose().position + passed * motion.shift;
            const ClosestPoints gap = closestPoints(*a.shape, a.shapePose(), *b.shape, pose);
            if (gap.coresOverlap || gap.distance <= Real(1.5) * nearest) return false;
            const Real closing = -gap.normal.dot(motion.shift);
            if (!(closing > 0)) return true;
            passed += (gap.distance - nearest) / closing;
        }
        return passed >= kPathAhead;
    }

    // Идея Bullet (btDiscreteDynamicsWorld::createPredictiveContactsInternal): вписанные шары двух частей не
    // пересекаются ни при каком повороте, и их встреча за кадр — законное ограничение, даже когда грани и рёбра
    // площадки ещё далеко. Нормаль n идёт вдоль линии центров в миг встречи, плечи обеих точек — вдоль неё же,
    // момента нет. Одна точка, зазор — в начале кадра вдоль n. Лежит рядом с настоящим касанием пары, под тем же
    // ключом, без трения; упругость пары остаётся.
    template<class Contacts, class Edges>
    void addMeeting(const Neighbour& pair, Contacts& contacts, Edges& edges, Block& block) const {
        const PlacedPart& a = placement.parts[pair.partA];
        const PlacedPart& b = placement.parts[pair.partB];
        if (!(a.isFast || b.isFast) || placement.contactProperties[pair.partA].isStatic ||
            placement.contactProperties[pair.partB].isStatic)
            return;

        // Насквозь за кадр проходит лишь пара, чей относительный сдвиг больше толщины тоньше из двух частей: падающий
        // столбик и стопка в ограничении шара не нуждаются, и оно только удваивало бы их касания.
        const Real radiusA = placement.shapes[pair.partA].inscribedRadius;
        const Real radiusB = placement.shapes[pair.partB].inscribedRadius;
        const Vector3 closing = b.shift - a.shift;
        Vector3 normal;
        if (closing.length() <= 2 * std::min(radiusA, radiusB) ||
            !ballsMeet(b.centre - a.centre, closing, radiusA + radiusB, normal))
            return;

        Contact& contact = contacts.emplace_back();
        contact.key = pair.key;
        contact.normal = toFloat(normal);
        contact.pointCount = 1;
        contact.points[0] = {toFloat(radiusA * normal + a.arm), toFloat(-radiusB * normal + b.arm),
                             float((b.centre - a.centre).dot(normal) - radiusA - radiusB), 0};
        contact.pinnedA = true;
        contact.pinnedB = true;
        setMaterial(pair, contact);
        contact.friction = 0;
        block.hasRestitution |= contact.restitution > 0;
        edges.push_back(edgeOf(contact, nullptr, false));
        updateSameAsLast(edges.back(), nullptr, contacts.size() - 1, block);
    }

    // Встретятся ли шары радиусов, сумма которых reach, если центры идут по прямой: расстояние между ними
    // d + t s, t от 0 до 1, и |d + t s| = reach — квадратное уравнение по t. normal — единичная линия центров от a к b
    // в миг встречи; уже пересекающиеся шары встречаются в начале кадра.
    static bool ballsMeet(Vector3 apart, Vector3 closing, Real reach, Vector3& normal) {
        const Real outside = apart.lengthSquare() - reach * reach;
        Real time = 0;
        if (outside > 0) {
            const Real along = apart.dot(closing);
            const Real speed = closing.lengthSquare();
            const Real discriminant = along * along - speed * outside;
            if (!(along < 0) || discriminant < 0) return false;
            time = (-along - rootOf(discriminant)) / speed;
            if (time > 1) return false;
        }
        const Vector3 atMeeting = apart + time * closing;
        const Real distance = atMeeting.length();
        if (!(distance > kEpsilon)) return false;
        normal = (1 / distance) * atMeeting;
        return true;
    }

    // Расчёт касания по виду форм: бруски и круглые тела — короткими путями, прочее — общим поиском.
    bool collide(Neighbour& pair, const Within& within, const Contact* previous, Contact& contact) const {
        const PlacedPart& a = placement.parts[pair.partA];
        const PlacedPart& b = placement.parts[pair.partB];
        if (a.isBox() && b.isBox()) {
            if (!collideBoxes(a, b, within, previous, contact)) return false;
            contact.pinnedA = true;
            contact.pinnedB = true;
            return true;
        }

        const ShapedPart shapeA{a, placement.shapes[pair.partA].core};
        const ShapedPart shapeB{b, placement.shapes[pair.partB].core};
        const bool isOnFacet = shapeA.core.facet || shapeB.core.facet;
        const TouchResult result = isOnFacet ? collideOnFacet(shapeA, shapeB, within, rules.boundary, previous,
                                                              pair.simplexCache, contact)
                                             : collideRound(shapeA, shapeB, within, previous, pair.simplexCache, contact);
        if (result == TouchResult::Apart) return false;
        return result == TouchResult::Touching || collideGeneral(pair, within, previous, contact);
    }

    // Общий поиск по самим формам (examineIncidentPair), когда короткие пути ответа не дали.
    bool collideGeneral(Neighbour& pair, const Within& within, const Contact* previous, Contact& contact) const {
        const Body& a = placement.proxies[pair.partA];
        const Body& b = placement.proxies[pair.partB];
        if (const Real distance = sphereGap(a, b); distance > within.maxSeparation) {
            within.separationBound = distance;
            return false;
        }

        const Real reach = within.maxSeparation - kContactDistance;
        Real provenGap = 0;
        auto found = examineIncidentPair(a, b, reach, rules.boundary, &provenGap,
                                         {&pair.axisCache, &pair.simplexCache, within.motion});
        if (!found) {
            within.separationBound = provenGap;
            return false;
        }
        found->a = pair.key[0];
        found->b = pair.key[1];
        found->partA = pair.key[2];
        found->partB = pair.key[3];
        fillFromManifold(contact, *found, bodies[size_t(pair.key[0])], bodies[size_t(pair.key[1])], previous);
        return contact.pointCount > 0;
    }

    // Переносит в касание импульсы прошлого кадра: тела за кадр повернулись, и точки могли смениться.
    void inherit(const Contact& previous, Contact& contact) const {
        const int a = contact.a();
        const int b = contact.b();
        inheritImpulses(contact, previous,
                        {placement.rotationSinceLastFrame[a], placement.rotationSinceLastFrame[b],
                         placement.startPosition(b) - placement.startPosition(a)});
    }

    // Трение — среднее геометрическое, упругость — большая из двух.
    void setMaterial(const Neighbour& pair, Contact& contact) const {
        const ContactProperties& a = placement.contactProperties[pair.partA];
        const ContactProperties& b = placement.contactProperties[pair.partB];
        contact.friction = rootOf(a.friction * b.friction);
        contact.restitution = std::max(a.restitution, b.restitution);
        contact.isDynamicA = !a.isStatic;
        contact.isDynamicB = !b.isStatic;
    }

    // Следит, что касание стоит среди прочих там же, где в прошлом кадре, и те же тела в нём подвижны.
    void updateSameAsLast(const ContactEdge& edge, const ContactEdge* lastEdge, size_t index, Block& block) const {
        const size_t offset = lastEdge ? size_t(lastEdge - last.edges.data()) - index : 0;
        if (index == 0) block.lastBegin = offset;
        block.sameAsLast &= lastEdge && offset == block.lastBegin && edge.isActiveA == lastEdge->isActiveA &&
                            edge.isActiveB == lastEdge->isActiveB;
    }
};

ContactSearch::Summary ContactSearch::findContacts(const std::vector<Body>& bodies, const BodyStates& states,
                                                   const JointSet& joints, const Rules& rules,
                                                   const FrameContacts& last, FrameContacts& now,
                                                   FrameScheduler* task) {
    if (m_placement.place(bodies, states, rules.dt, task)) m_neighbours.clear();
    m_neighbours.update(m_placement.tree, {m_placement.owners, m_placement.firstPart, m_placement.hasCompound}, task);
    m_wereJointed.swap(m_jointed);
    m_jointed = jointedPairs(joints);
    m_isLinked.assign(joints.size() > 0 ? bodies.size() : 0, 0);
    for (const Joint& joint : joints) m_isLinked[size_t(joint.a)] = m_isLinked[size_t(joint.b)] = 1;
    return FrameSearch{*this, bodies, last, rules, {task}}.run(now);
}

bool ContactSearch::parallelSearch() const {
    return shouldRunParallel(m_neighbours.size(), kParallelPairs) ||
           shouldRunParallel(m_placement.proxies.size(), kParallelBodies);
}

} // namespace kp
