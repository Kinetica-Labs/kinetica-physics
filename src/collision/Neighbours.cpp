// Обновляет список соседей, как b3UpdateBroadPhasePairs у Box3D: дерево находит пары сдвинувшихся частей, и
// они вливаются в прежний список слиянием по ключам.
//
// Поиск идёт потоками в два прохода. Сначала каждое задание обходит свои участки дерева и раскладывает
// найденные пары по корзинам; потом каждую корзину собирают из находок всех заданий, сортируют по ключам и
// вливают в её прежние пары.

#include "Neighbours.hpp"
#include "threads/FrameScheduler.hpp"

#include <algorithm>

namespace kp {
namespace {

constexpr size_t kMaxBuckets = 64; // корзин не больше; номер тела сдвигается вправо, пока их не станет столько
constexpr size_t kMaxJobs = 48;    // заданий поиска не больше
constexpr int kChunkLeaves = 32;   // листьев в участке поиска, когда участки раздаются потокам

// Найденная пара частей лежит в одном числе (ShapeTree::MovedParts::findPairs).
int firstPartOf(std::uint64_t pair) { return int(pair >> 32); }
int secondPartOf(std::uint64_t pair) { return int(std::uint32_t(pair)); }

// Ключ найденной пары частей: оба тела и номера частей в них.
EntryKey keyOf(std::uint64_t pair, const Neighbours::Parts& parts) {
    const auto [bodyA, partInA] = parts.owners[firstPartOf(pair)];
    const auto [bodyB, partInB] = parts.owners[secondPartOf(pair)];
    return EntryKey{bodyA, bodyB, partInA, partInB};
}

// На сколько сдвигать номер тела, чтобы корзин было не больше kMaxBuckets.
int bucketShift(size_t bodies) {
    int shift = 0;
    while (((bodies - 1) >> shift) >= kMaxBuckets) ++shift;
    return shift;
}

// Каждое тело — одна часть: пары раскладываются подсчётом по первой части. У части единицы соседей, поэтому
// внутри группы остаётся отсортировать совсем немного.
void sortByFirstPart(StepArray<std::uint64_t>& found, int firstPart, int endPart) {
    StepArray<size_t> begin(size_t(endPart - firstPart) + 1, 0);
    for (const std::uint64_t pair : found) ++begin[firstPartOf(pair) - firstPart];
    size_t total = 0;
    for (size_t& place : begin) {
        total += place;
        place = total;
    }

    StepArray<std::uint64_t> sorted(found.size());
    for (const std::uint64_t pair : found) sorted[--begin[firstPartOf(pair) - firstPart]] = pair;
    for (size_t k = 0; k + 1 < begin.size(); ++k)
        if (begin[k + 1] - begin[k] > 1)
            std::sort(sorted.begin() + std::ptrdiff_t(begin[k]), sorted.begin() + std::ptrdiff_t(begin[k + 1]));
    found.swap(sorted);
}

// Есть тела из нескольких частей: пары идут по номерам обоих тел, а пары одних и тех же тел — по номерам частей.
void sortCompound(StepArray<std::uint64_t>& found, const Neighbours::Parts& parts) {
    const auto bodyOf = [&](int part) { return std::uint64_t(parts.owners[part].first); };
    StepArray<std::pair<std::uint64_t, std::uint64_t>> keyed;
    keyed.reserve(found.size());
    for (const std::uint64_t pair : found)
        keyed.push_back({bodyOf(firstPartOf(pair)) << 32 | bodyOf(secondPartOf(pair)), pair});
    std::sort(keyed.begin(), keyed.end());
    for (size_t i = 0; i < found.size(); ++i) found[i] = keyed[i].second;
}

// Конец подряд идущих пар тех же двух тел, что у пары first.
template<class Iterator> Iterator endOfBodyPair(Iterator first, Iterator end) {
    return std::find_if(first, end, [&](const Neighbours::Pair& pair) {
        return pair.key[0] != first->key[0] || pair.key[1] != first->key[1];
    });
}

} // namespace

// Находки одного задания, разложенные по корзинам: пары корзины k — pairs[end[k − 1], end[k]).
struct Neighbours::Findings {
    StepArray<std::uint64_t> pairs;
    StepArray<size_t> end;

    // Сортировка подсчётом: порядок пар внутри корзины прежний.
    template<class BucketOf> void sortByBucket(size_t buckets, const BucketOf& bucketOf) {
        end.assign(buckets, 0);
        for (const std::uint64_t pair : pairs) ++end[bucketOf(pair)];
        for (size_t k = 1; k < buckets; ++k) end[k] += end[k - 1];

        StepArray<std::uint64_t> sorted(pairs.size());
        for (size_t i = pairs.size(); i-- > 0;) sorted[--end[bucketOf(pairs[i])]] = pairs[i];
        // Сейчас end[k] — начало корзины k, а конец корзины — начало следующей.
        for (size_t k = 0; k + 1 < buckets; ++k) end[k] = end[k + 1];
        end.back() = pairs.size();
        pairs.swap(sorted);
    }

    // Приписывает пары корзины к found.
    void appendBucket(size_t bucket, StepArray<std::uint64_t>& found) const {
        const auto begin = pairs.begin() + std::ptrdiff_t(bucket ? end[bucket - 1] : 0);
        found.insert(found.end(), begin, pairs.begin() + std::ptrdiff_t(end[bucket]));
    }
};

// Находки корзины — по возрастанию ключей, как лежат пары в списке.
void Neighbours::sortBucket(StepArray<std::uint64_t>& found, int firstPart, int endPart, const Parts& parts) {
    if (parts.compound)
        sortCompound(found, parts);
    else
        sortByFirstPart(found, firstPart, endPart);
}

// Вливает находки в пары корзины. Прежняя пара остаётся, если обе её части на месте или её нашли снова. Пары
// двух тел лежат подряд, и если ни одно из тел не двигалось, все они переходят разом: новых между ними нет.
void Neighbours::merge(Bucket& bucket, const StepArray<std::uint64_t>& found, const ShapeTree::MovedParts& moved,
                       const Parts& parts) {
    const auto neitherBodyMoved = [&](const Pair& pair) {
        return !moved.includesBody(pair.key[0]) && !moved.includesBody(pair.key[1]);
    };
    if (found.empty() && std::all_of(bucket.pairs.begin(), bucket.pairs.end(), neitherBodyMoved)) return;

    std::vector<Pair>& pairs = bucket.pairs;
    std::vector<Pair>& previous = bucket.previous;
    previous.swap(pairs);
    pairs.clear();
    pairs.reserve(previous.size() + found.size());

    size_t next = 0; // следующая находка
    const auto addFound = [&] {
        pairs.push_back({keyOf(found[next], parts), firstPartOf(found[next]), secondPartOf(found[next])});
        ++next;
    };
    for (auto old = previous.begin(); old != previous.end();) {
        // Находки с ключом раньше прежней пары — новые.
        while (next < found.size() && earlierKey(keyOf(found[next], parts), old->key)) addFound();

        if (neitherBodyMoved(*old)) {
            const auto runEnd = endOfBodyPair(old, previous.end());
            pairs.insert(pairs.end(), old, runEnd);
            old = runEnd;
            continue;
        }

        // Пара сдвинутых частей остаётся, только если нашлась снова; пара частей на месте — всегда.
        const bool foundAgain = next < found.size() && firstPartOf(found[next]) == old->partA &&
                                secondPartOf(found[next]) == old->partB;
        if (foundAgain || (!moved.includes(old->partA) && !moved.includes(old->partB))) {
            pairs.push_back(*old);
            next += foundAgain;
        }
        ++old;
    }
    while (next < found.size()) addFound();
}

void Neighbours::update(ShapeTree& tree, const Parts& parts, FrameScheduler* task) {
    if (!tree.refit()) return;

    const ShapeTree::MovedParts moved(tree);
    const size_t bodies = parts.firstPartOfBody.size() - 1;
    const int shift = bucketShift(bodies);
    m_buckets.resize(((bodies - 1) >> shift) + 1);
    const auto bucketOf = [&](std::uint64_t pair) { return size_t(parts.owners[firstPartOf(pair)].first) >> shift; };

    const auto chunks = moved.split(task ? kChunkLeaves : int(parts.owners.size()));
    const size_t jobs = std::min(chunks.size(), kMaxJobs);
    StepArray<Findings> findings(jobs);

    // Задание обходит свои участки подряд и раскладывает найденное по корзинам.
    const auto search = [&](size_t job) {
        for (size_t i = job * chunks.size() / jobs; i < (job + 1) * chunks.size() / jobs; ++i)
            moved.findPairs(chunks[i], findings[job].pairs);
        findings[job].sortByBucket(m_buckets.size(), bucketOf);
    };
    // Корзина собирается из находок всех заданий, сортируется и вливается в прежние пары.
    const auto fillBucket = [&](size_t bucket) {
        StepArray<std::uint64_t> found;
        for (const Findings& job : findings) job.appendBucket(bucket, found);
        if (found.size() > 1)
            sortBucket(found, parts.firstPartOfBody[bucket << shift],
                       parts.firstPartOfBody[std::min((bucket + 1) << shift, bodies)], parts);
        merge(m_buckets[bucket], found, moved, parts);
    };
    if (task) {
        const StageRunner runner{task};
        runner.runJobs(FrameStage::Pairs, jobs, search);
        runner.runJobs(FrameStage::Candidates, m_buckets.size(), fillBucket);
    } else {
        for (size_t job = 0; job < jobs; ++job) search(job);
        for (size_t bucket = 0; bucket < m_buckets.size(); ++bucket) fillBucket(bucket);
    }

    m_count = 0;
    for (const Bucket& bucket : m_buckets) m_count += bucket.pairs.size();
}

StepArray<Neighbours::Range> Neighbours::ranges(size_t longest) {
    StepArray<Range> all;
    for (Bucket& bucket : m_buckets)
        for (size_t begin = 0; begin < bucket.pairs.size(); begin += longest)
            all.push_back(
                {bucket.pairs.data() + begin, bucket.pairs.data() + std::min(begin + longest, bucket.pairs.size())});
    return all;
}

} // namespace kp
