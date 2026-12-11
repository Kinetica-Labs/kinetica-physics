#pragma once
// Поиск всех пар тел, которые за время h могут сблизиться до касания.

#include <math/StepMemory.h>
#include <collision/ContactPair.h>
#include <collision/CandidateMemory.h>
#include <collision/ManifoldMemory.h>
#include <collision/broadphase/DynamicTree.h>
#include <joints/JointSet.h>

#include <algorithm>
#include <array>
#include <limits>
#include <optional>
#include <vector>

namespace kp {

class PairFinder {
public:
    PairFinder(const std::vector<Body>& bodies, Vector3 gravity) : bodies_(bodies), gravity_(gravity) {}
    // Вершина грани, лежащая на границе другой грани с такой точностью, считается оставшейся
    // внутри. У кубов в стопке рёбра совпадают, и без запаса шире дрожи тел вершина то остаётся,
    // то заменяется точкой пересечения почти параллельных рёбер — а та прыгает вдоль ребра.
    Real boundary = kOnBoundary;
    // Полоса точек контакта, м (SoftStep::speculativeDistance): examinePairWithin, band. Ноль — по пути сближения.
    Real band = 0;
    Real minimumReach = 0; // м: минимальный зазор, охватываемый деревом и узкой фазой
    // Доля интервала поиска до следующего сдвига. Расширение списка на весь
    // интервал и подготовка площадки к одному сдвигу имеют разные горизонты.
    Real substepFraction = 1;
    Real witnessTime = 0; // с до следующего поиска, если раздельной паре достаточно строки ближайших точек
    // Память площадок (ManifoldMemory): пара простых тел, чья запись ещё годится, получает площадку
    // из неё, без поиска; записи обновляются каждым вызовом pairs. Без памяти ищется каждая пара.
    ManifoldMemory* memory = nullptr;
    // Пары, которые вызывающему уже известны: {a, b, partA, partB} по возрастанию. Такие пары не
    // проверяются и в ответ не попадают — доиску пар посреди шага (PairReach) нужны только новые, а
    // проверка геометрии пары стоит дороже всего остального поиска. nullptr — искать все. Вместе с
    // памятью площадок не применяется: пропущенная пара выпала бы из неё.
    using Key = std::array<int, 4>;
    const StepArray<Key>* known = nullptr;
    struct Recycling {
        virtual ~Recycling() = default;
        virtual bool recover(const Key& key, const Body& a, const Body& b, ContactPair& pair) const = 0;
    };
    const Recycling* recycling = nullptr; // внешний запас поз и якорей, только для чтения в поиске пар
    // Память кандидатов (CandidateMemory): пока тела не вышли из своих брусков, дерево заново не строится.
    CandidateMemory* remembered = nullptr;
    // Тела, хотя бы одно из которых обязано быть в паре (не ноль — отмечено); nullptr — все пары. Будить спящих
    // (IslandSleep::wakeTouched) может только пара со спящим телом, а пары бодрствующих были почти половиной поиска в кадре.
    const std::vector<char>* involving = nullptr;
    // Дерево брусков всех тел; брусок охватывает всё, чего тело может достичь за время h.
    DynamicTree tree(Real h) const;
    // Пары по возрастанию номеров тел. Дерево отбирает кандидатов — тела с пересекающимися
    // брусками; каждого кандидата проверяет examinePair. Ответ тот же, что дал бы перебор всех
    // пар. У составных тел пара — это пара частей: на два тела их может прийтись несколько.
    std::vector<ContactPair> pairs(Real h) const;
    // То же, кроме тел, сочленённых друг с другом. Привязь столкновений не отменяет: она
    // стягивает тела, которые друг друга не касаются, и тело, привязанное к полу, обязано на
    // нём лежать.
    std::vector<ContactPair> pairs(Real h, const JointSet& joints) const;
    // То же в массив вызывающего: у шага с постоянной ценой кадра список пар живёт между обновлениями, и
    // память под него (у тысячи тел — мегабайты) не берётся у кучи заново на каждый поиск.
    void collect(Real h, const JointSet& joints, std::vector<ContactPair>& pairs) const;

private:
    // Что поиск узнал о далёких парах частей пары тел (память разделённых и тихих пар): ведётся только пока в мире есть составные тела, поэтому
    // лежит отдельным массивом на кандидатов, а не в Found — у простых тел Found мал.
    struct Far {
        StepArray<const SeparationMemory::Entry*> apart; // записи следующего поиска (SeparationMemory): прежние в памяти или в fresh
        StepArray<SeparationMemory::Entry> fresh;        // новые записи; зарезервированы по числу пар частей: указатели в apart не сдвигаются
        size_t apartAt = kNoPlace;                       // место поиска в памяти (seekEntry): пары частей идут по возрастанию ключей
        // Для QuietPairs: наименьший запас далёких пар частей над reach + kContactDistance, наименьший их путь сближения и нашлась ли живая пара
        // (перенесённая или с точками).
        Real slack = std::numeric_limits<Real>::infinity(), reachLeast = std::numeric_limits<Real>::infinity();
        bool live = false;
        const QuietPairs::Entry* quietHeld = nullptr; // прежняя запись тихой пары, которая держит
        StepArray<QuietPairs::Entry> quiet;           // или новая — одна или ни одной
        StepArray<QuietPairs::Part> quietOwn;         // перечень пар частей новой записи
        const QuietPairs::Part* quietParts = nullptr;
        size_t quietCount = 0;
    };
    // Пары частей двух тел и записи памяти площадок для следующего обновления.
    struct Found {
        struct Pair {
            ContactPair pair;
            const ManifoldMemory::Entry* carried; // прежняя запись памяти, по которой пара перенесена
            std::ptrdiff_t fresh;                 // или номер новой записи в fresh; −1 — записи нет
        };
        StepArray<Pair> pairs;
        StepArray<ManifoldMemory::Entry> fresh;
        size_t manifoldAt = kNoPlace;                     // место поиска в памяти площадок (seekEntry)
        bool manifolds = true; // есть ли у пары тел записи площадок: без них valid пуст у каждой пары частей и не зовётся
        Far* far = nullptr;    // далёкие пары частей; nullptr — память далёких пар не ведётся
        void farness(Real margin) {
            if (far) far->slack = std::min(far->slack, margin);
        }
    };
    // Пара частей: площадка из памяти, если запись ещё годится, иначе поиск; найденное — в found.
    void part(const Body& a, const Body& b, const Key& key, Real reach, Found& found) const;
    // Далёкая по памяти разделённых пара: её запись остаётся в found, поиск пары не нужен.
    bool keptApart(const Body& a, const Body& b, const Key& key, Real reach, Found& found) const;
    // Записи далёких пар всех кандидатов — в память разделённых (кандидаты по возрастанию, внутри — тоже, поэтому записи упорядочены).
    void rememberApart(const StepArray<Far>& far) const;
    // Тихая пара тел (QuietPairs): держит ли её запись при нынешних позах; если да, found получает запись и записи её далёких пар частей.
    bool quietHolds(int i, int j, const Body& a, const Body& b, const StepArray<QuietPairs::Part>& together, Real h, Found& found) const;
    // После перебора пар частей: пара тел без живых пар и с конечным положительным запасом становится тихой записью.
    void quietRemember(int i, int j, const Body& a, const Body& b, StepArray<QuietPairs::Part>& together, Found& found) const;
    void rememberQuiet(const StepArray<Far>& far) const;
    StepArray<std::pair<int, int>> candidates(Real h, const StepArray<Real>& fastest) const;
    Found between(int i, int j, Real h, Real reach, Far* far) const;
    bool listed(int i, int j, int partA, int partB) const;
    bool carryAll(Real h, const StepArray<Real>& fastest, const StepArray<std::pair<int, int>>& candidates, std::vector<ContactPair>& pairs) const;
    void collect(Real h, std::vector<ContactPair>& pairs) const;

    const std::vector<Body>& bodies_;
    Vector3 gravity_;
};

} // namespace kp
