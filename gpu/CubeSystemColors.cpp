// Шаг 3 кадра массового режима — раскраска: пары с точками подряд, группы пар одной пары тел, цвета, места пар по цветам. Ядра —
// kernels/CubeColors.cu.

#include "CubeSystemMemory.h"

#include "CubeSleep.h"

#include <numeric>
#include <vector>

namespace kp::gpu {

// Память шага — по местам пар; заявки и маски цветов — по подвижным телам. Тождество — номера мест (головы групп, когда группа —
// пара); что пара сделала бы одна — только у составных тел, иначе одно место: ядру нужен адрес.
CubeSystem::Buffers::Colors::Colors(const Device& d, int dynamic, int capacity, int pairBytes, int extraBytes, bool compoundBodies)
    : list(d, size_t(capacity)), total(d, 1), colored(d, size_t(capacity) * size_t(pairBytes)), coloredExtra(d, size_t(capacity) * size_t(extraBytes)),
      slotOf{{d, size_t(capacity)}, {d, size_t(capacity)}}, pairColor{{d, size_t(capacity)}, {d, size_t(capacity)}}, color(d, size_t(capacity)),
      chosen(d, size_t(capacity)), overflowRank(d, size_t(capacity)), uncolored(d, 1), colorCount(d, 2 * kColorSlots), colorStart(d, 2 * kColorSlots),
      colorFill(d, 2 * kColorSlots), groupFlag(d, size_t(capacity)), groupRank(d, size_t(capacity)), groupHead(d, size_t(capacity)),
      groupLeader(d, size_t(capacity)), groupTotal(d, 1), groupSlots(d, 2 * size_t(capacity)), identity(d, size_t(capacity)),
      pairOfSlot(d, size_t(capacity)), chain(d, size_t(capacity)), change(d, kChangeFloats * (compoundBodies ? size_t(capacity) : 1)),
      claim(d, size_t(dynamic)), used(d, size_t(dynamic)), pairSize(size_t(pairBytes)), extraSize(size_t(extraBytes)), compound(compoundBodies) {
    std::vector<int> iota(static_cast<size_t>(capacity));
    std::iota(iota.begin(), iota.end(), 0), identity.upload(iota);
}

// Новые места тождества — их номера, как при создании.
void CubeSystem::Buffers::Colors::grow(size_t capacity) {
    const size_t was = identity.bytes() / sizeof(int);
    colored.grow(capacity * pairSize), coloredExtra.grow(capacity * extraSize), groupSlots.grow(2 * capacity);
    for (int k = 0; k < 2; ++k) slotOf[k].grow(capacity), pairColor[k].grow(capacity);
    for (DeviceArray<int>* one : {&list, &color, &chosen, &overflowRank, &groupFlag, &groupRank, &groupHead, &groupLeader, &identity, &pairOfSlot, &chain})
        one->grow(capacity);
    if (compound) change.grow(kChangeFloats * capacity);
    std::vector<int> tail(capacity - was);
    std::iota(tail.begin(), tail.end(), int(was)), identity.upload(tail.data(), was, tail.size());
}

// Пары с точками — подряд; ответ — их число.
int CubeSystem::compact() {
    Buffers& b = *m_buffers;
    scan(b.contacts.active.argument(), b.contacts.activeStart.argument(), m_capacity);
    void* args[] = {b.contacts.active.argument(), b.contacts.activeStart.argument(), &m_capacity, b.colors.list.argument(), b.colors.total.argument()};
    m_device.launch(m_kernels->compact, m_capacity, args);
    std::vector<int> total;
    b.colors.total.download(total);
    return total[0];
}

// Группы пар — пары одной пары тел, подряд в list: начала (cubeGroupStarts), их места (cubeCompact) и первые пары. Без составных
// тел группа — пара: головы — тождество, первые пары — сам список. Ответ — число групп.
int CubeSystem::group(int active) {
    Buffers& b = *m_buffers;
    if (m_pieces == m_count) return b.colors.head = &b.colors.identity, b.colors.leader = &b.colors.list, active;
    void* starts[] = {b.colors.list.argument(), &active, b.contacts.found.argument(), b.colors.groupFlag.argument()};
    m_device.launch(m_kernels->groupStarts, active, starts), scan(b.colors.groupFlag.argument(), b.colors.groupRank.argument(), active);
    void* heads[] = {b.colors.groupFlag.argument(), b.colors.groupRank.argument(), &active, b.colors.groupHead.argument(), b.colors.groupTotal.argument()};
    m_device.launch(m_kernels->compact, active, heads);
    std::vector<int> total;
    b.colors.groupTotal.download(total);
    void* leaders[] = {b.colors.list.argument(), b.colors.groupHead.argument(), &total[0], b.colors.groupLeader.argument()};
    m_device.launch(m_kernels->groupLeaders, total[0], leaders);
    b.colors.head = &b.colors.groupHead, b.colors.leader = &b.colors.groupLeader;
    return total[0];
}

// Раскраска групп пар (по их первым парам): прошлые цвета касавшихся (cubeInheritColors), новые — раундами (colorRounds); затем
// места пар по цветам и острова.
void CubeSystem::color(int active) {
    Buffers& b = *m_buffers;
    // Кадр без пар с точками островов не строит, и номера островов тел остались бы прошлыми: тело прошлого малого острова не шло
    // бы ни островом, ни по карте — куб, слетевший с уступа, замирал в воздухе.
    const bool slept = active == 0 && m_sleep && m_sleep->wakeAll();
    void* bodies[] = {&b.rigid};
    if (slept) m_device.launch(m_kernels->frameStart, m_count, bodies); // проснувшимся — масса в записи решателя
    if (active == 0 && (m_islands > 0 || slept)) b.islands.islandOf.upload(std::vector<int>(size_t(m_dynamic), -1));
    m_colorCount.clear(), m_bigCount.clear(), m_islands = 0;
    if (active == 0) return;
    int groups = group(active);
    void* clear[] = {b.colors.claim.argument(), b.colors.used.argument(), &m_dynamic};
    m_device.launch(m_kernels->clearClaims, m_dynamic, clear);
    int keep = m_pieces == m_count ? 1 : 0; // у составных тел — заново каждый кадр, длинные цепочки первыми (cubeInheritColors, claimKey)
    void* inherit[] = {b.colors.leader->argument(), &groups, b.contacts.inherited.argument(), b.contacts.found.argument(), &m_massive, &keep,
                       b.colors.color.argument(), b.colors.used.argument()};
    m_device.launch(m_kernels->inherit, groups, inherit);
    colorRounds(groups, active);
    groupByColor(active, groups);
    if (m_settings.islandPairs <= 0) m_bigCount = m_colorCount;
    else uniteIslands(active), listIslands(active);
}

// Новые группы — раундами (cubeClaim, cubeTakeColor) пачками по kRoundBatch, пока не окрашены все.
void CubeSystem::colorRounds(int groups, int active) {
    Buffers& b = *m_buffers;
    int rounds = 0;
    void* claim[] = {b.colors.leader->argument(), &groups, b.colors.color.argument(), b.contacts.found.argument(), &m_massive, &rounds,
                     b.colors.head->argument(), &active, b.colors.claim.argument(), b.colors.used.argument(), b.colors.chosen.argument()};
    void* take[] = {b.colors.leader->argument(), &groups, b.colors.color.argument(), b.contacts.found.argument(), &m_massive, &rounds, b.colors.head->argument(),
                    &active, b.colors.claim.argument(), b.colors.used.argument(), b.colors.chosen.argument(), b.colors.uncolored.argument()};
    for (int remaining = groups; remaining > 0;) {
        // Раунды кончились: тела вдавлены друг в друга, у тела сотни пар, а красит оно одну за раунд. Остаток — в переполнение
        // (cubeTakeColor): кадр дороже, но шаг идёт (рой из 100 000 кубов, сходящийся к центру, раньше обрывался исключением).
        if (rounds + kRoundBatch > kMaxRounds) {
            rounds = kMaxRounds;
            m_device.launch(m_kernels->takeColor, groups, take);
            break;
        }
        for (int r = 0; r < kRoundBatch; ++r, ++rounds) {
            if (r == kRoundBatch - 1) b.colors.uncolored.upload({0});
            m_device.launch(m_kernels->claim, groups, claim);
            m_device.launch(m_kernels->takeColor, groups, take);
        }
        std::vector<int> left;
        b.colors.uncolored.download(left);
        remaining = left[0];
    }
}

// Группы по цветам подряд: пар и групп каждого цвета читается процессором — по ним запускается решение цвета (нить на группу).
void CubeSystem::groupByColor(int active, int groups) {
    Buffers& b = *m_buffers;
    b.colors.colorCount.upload(std::vector<int>(2 * kColorSlots, 0)), b.colors.colorFill.upload(std::vector<int>(2 * kColorSlots, 0));
    void* count[] = {&groups, &active, b.colors.head->argument(), b.colors.color.argument(), b.colors.colorCount.argument()};
    m_device.launch(m_kernels->colorCount, groups, count);
    std::vector<int> counts;
    b.colors.colorCount.download(counts);
    m_colorCount.assign(counts.begin(), counts.begin() + kColorSlots), m_groupCount.assign(counts.begin() + kColorSlots, counts.end());
    while (!m_colorCount.empty() && m_colorCount.back() == 0) m_colorCount.pop_back();
    m_groupCount.resize(m_colorCount.size());
    m_colorStart.assign(size_t(kColorSlots), 0), m_groupStart.assign(size_t(kColorSlots), 0);
    for (size_t c = 1; c < m_colorCount.size(); ++c) m_colorStart[c] = m_colorStart[c - 1] + m_colorCount[c - 1], m_groupStart[c] = m_groupStart[c - 1] + m_groupCount[c - 1];
    std::vector<int> starts = m_colorStart;
    starts.insert(starts.end(), m_groupStart.begin(), m_groupStart.end());
    b.colors.colorStart.upload(starts);
    if (m_colorCount.size() > size_t(kOverflow)) { // места пар переполнения — по порядку номеров
        void* flags[] = {&groups, &active, b.colors.head->argument(), b.colors.color.argument(), b.colors.chosen.argument()};
        m_device.launch(m_kernels->overflowFlags, groups, flags), scan(b.colors.chosen.argument(), b.colors.overflowRank.argument(), groups);
    }
    void* scatter[] = {b.colors.list.argument(), &groups, &active, b.colors.head->argument(), b.colors.color.argument(), b.colors.colorStart.argument(),
                       b.colors.colorFill.argument(), b.colors.overflowRank.argument(), b.colors.slotOf[b.current].argument(),
                       b.colors.pairColor[b.current].argument(), b.colors.groupSlots.argument(), b.colors.pairOfSlot.argument(), b.colors.chain.argument()};
    m_device.launch(m_kernels->colorScatter, groups, scatter);
    int words = m_pairWords, extraWords = m_extraWords;
    void* copy[] = {b.colors.list.argument(), &active, b.colors.slotOf[b.current].argument(), b.contacts.found.argument(), b.colors.colored.argument(), &words};
    m_device.launch(m_kernels->copyPairs, active * words, copy, 256);
    void* copyExtra[] = {b.colors.list.argument(), &active, b.colors.slotOf[b.current].argument(), b.contacts.foundExtra.argument(),
                         b.colors.coloredExtra.argument(), &extraWords};
    m_device.launch(m_kernels->copyPairs, active * extraWords, copyExtra, 256);
}

} // namespace kp::gpu
