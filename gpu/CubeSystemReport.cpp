// Отчёт массового режима (CubeSystem::Report): пары, цвета, острова, глубина и нечисла последнего кадра и счётчики с прошлого
// отчёта — для приборов; кадр его не читает.

#include "CubeSystemMemory.h"

#include "CubeSleep.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <vector>

namespace kp::gpu {
namespace {

// Площадок без поиска с прошлого отчёта: общее число (кадры без пересчёта) и полосы.
int reusedOf(const std::vector<int>& counters) {
    int total = counters[0];
    for (int stripe = 1; stripe <= kStripes; ++stripe) total += counters[size_t(kStripe * stripe)];
    return total;
}

// Острова — тела, связанные парами с точками (неподвижное тело острова не связывает): объединение множеств с укорочением
// путей. Пары — номера кусков, bodyOf — их тела. Ответ — пар с точками в каждом острове.
std::vector<int> islandsOf(const std::vector<int>& pieces, const std::vector<int>& bodyOf, const std::vector<int>& active, int total, int dynamic) {
    std::vector<int> pairs(pieces.size());
    for (size_t k = 0; k < 2 * size_t(total); ++k) pairs[k] = bodyOf[size_t(pieces[k])]; // дальше total — не записано
    std::vector<int> parent(static_cast<size_t>(dynamic)), pairsIn(static_cast<size_t>(dynamic), 0), sizes;
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](int x) {
        while (parent[size_t(x)] != x) x = parent[size_t(x)] = parent[size_t(parent[size_t(x)])];
        return x;
    };
    for (int at = 0; at < total; ++at)
        if (active[size_t(at)] && pairs[size_t(2 * at + 1)] < dynamic) {
            const int a = root(pairs[size_t(2 * at)]), b = root(pairs[size_t(2 * at + 1)]);
            parent[size_t(std::max(a, b))] = std::min(a, b);
        }
    for (int at = 0; at < total; ++at)
        if (active[size_t(at)]) ++pairsIn[size_t(root(pairs[size_t(2 * at)]))];
    for (int n : pairsIn)
        if (n > 0) sizes.push_back(n);
    return sizes;
}

// Пар с точками у самого занятого подвижного тела. Пары одного тела не решаются разом — это наибольшая степень вершины в графе
// «тела — пары», нижняя граница числа цветов рёберной раскраски (верхняя у мультиграфа — ⌊3Δ/2⌋: Shannon, 1949): очередь прохода не короче.
int busiestOf(const std::vector<int>& pieces, const std::vector<int>& bodyOf, const std::vector<int>& active, int total, int dynamic) {
    std::vector<int> pairsAt(static_cast<size_t>(dynamic), 0);
    for (int at = 0; at < total; ++at)
        for (int side = 0; side < 2 && active[size_t(at)]; ++side)
            if (const int body = bodyOf[size_t(pieces[size_t(2 * at + side)])]; body < dynamic) ++pairsAt[size_t(body)];
    return *std::max_element(pairsAt.begin(), pairsAt.end());
}

} // namespace

// Кадры, повторившие прошлый (step), — в счёт отчёта, как если бы их пересчитали.
void CubeSystem::countRepeats() {
    Buffers& b = *m_buffers;
    void* repeats[] = {b.colors.colored.argument(), &m_touching, &m_repeated, b.contacts.deepest.argument(), b.contacts.reused.argument()};
    if (m_repeated > 0) m_device.launch(m_kernels->repeatDepths, m_touching, repeats);
    m_repeated = 0;
}

CubeSystem::Report CubeSystem::report() {
    Buffers& b = *m_buffers;
    countRepeats();
    b.broken.upload({0});
    void* args[] = {&b.rigid, b.broken.argument()};
    m_device.launch(m_kernels->broken, m_dynamic, args);
    std::vector<unsigned> bits;
    std::vector<int> broken, starts, counts, reused;
    std::vector<float> state;
    b.contacts.deepest.download(bits), b.contacts.reused.download(reused), b.broken.download(broken);
    b.broad.pairStart.download(starts), b.broad.pairsOf.download(counts), b.scene.state.download(state);
    b.contacts.deepest.upload({0u, 0u}), b.contacts.reused.upload(std::vector<int>(kReusedInts, 0));
    Report report{};
    std::memcpy(&report.deepest, bits.data(), sizeof(float));
    report.deepPoints = int(bits[1]);
    report.pairs = starts.back() + counts.back(), report.touching = m_touching, report.colors = std::min(int(m_colorCount.size()), kMaxColors), report.capacity = m_capacity;
    report.overflowPairs = m_colorCount.size() > size_t(kOverflow) ? m_colorCount[size_t(kOverflow)] : 0;
    report.broken = broken[0], report.reused = reusedOf(reused), report.colorSizes = m_colorCount;
    std::vector<int> pairs, active;
    b.broad.pairs.download(pairs), b.contacts.active.download(active);
    report.islandPairs = islandsOf(pairs, m_bodyOf, active, std::min(report.pairs, m_capacity), m_dynamic), report.smallIslands = m_islands;
    report.asleep = m_sleep ? m_sleep->sleepers() : 0;
    report.busiest = busiestOf(pairs, m_bodyOf, active, std::min(report.pairs, m_capacity), m_dynamic);
    std::vector<int> slots; // начало и число пар каждой группы, по цветам; пары переполнения — одна цепочка
    const size_t colors = m_colorCount.size();
    if (colors > 0) b.colors.groupSlots.download(slots, 2 * size_t(m_groupStart[colors - 1] + m_groupCount[colors - 1]));
    for (size_t c = 0; c < colors; ++c) {
        int longest = c == size_t(kOverflow) ? m_colorCount[c] : 0;
        for (int g = m_groupStart[c]; c != size_t(kOverflow) && g < m_groupStart[c] + m_groupCount[c]; ++g) longest = std::max(longest, slots[size_t(2 * g + 1)]);
        report.chain += longest;
    }
    double speed = 0;
    for (int i = 0; i < m_dynamic; ++i) {
        const float* v = &state[size_t(kStateFloats * i)]; // скорость — первые три числа записи
        speed += std::sqrt(double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2]);
    }
    report.meanSpeed = float(speed / m_dynamic);
    return report;
}

} // namespace kp::gpu
