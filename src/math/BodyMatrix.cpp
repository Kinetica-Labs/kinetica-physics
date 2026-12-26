#include "BodyMatrix.hpp"

#include <cstdint>
#include <algorithm>

namespace kp {

namespace {

using Twist = BodyMatrix::Twist;
using Block = BodyMatrix::Block;
constexpr size_t kSide = 6;

inline Twist& operator-=(Twist& a, const Twist& b) {
    a.linear -= b.linear;
    a.angular -= b.angular;
    return a;
}

// Строки матрицы 6 × 6, сложенные с весами f: fᵀ A. half — линейная или угловая половина столбцов: угловая нужна
// всегда, линейная — не всегда.
template<Lanes Twist::* half> inline Lanes weightedRows(const Lanes (&f)[kSide], const Block& a) {
    Lanes sum = f[0] * (a.rows[0].*half);
    for (size_t k = 1; k < kSide; ++k) sum += f[k] * (a.rows[k].*half);
    return sum;
}
inline Twist blend(const Block& a, const Twist& x) {
    const Lanes f[kSide] = {all(x.linear[0]),  all(x.linear[1]),  all(x.linear[2]),
                            all(x.angular[0]), all(x.angular[1]), all(x.angular[2])};
    return {weightedRows<&Twist::linear>(f, a), weightedRows<&Twist::angular>(f, a)};
}
// A x: произведения строк на столбец.
inline Twist applied(const Block& a, const Twist& x) {
    const auto row = [&](size_t i) { return a.rows[i].linear * x.linear + a.rows[i].angular * x.angular; };
    return {sums({row(0), row(1), row(2)}), sums({row(3), row(4), row(5)})};
}
// Число строки в столбце I.
template<size_t I> inline Real at(const Twist& row) {
    if constexpr (I < 3) return row.linear[I];
    else return row.angular[I - 3];
}
// act(0), act(1), … — номера известны при сборке: блок считается без циклов и без адресов в счёте.
template<size_t... Is, class Act> inline void eachOf(std::index_sequence<Is...>, const Act& act) {
    (act(std::integral_constant<size_t, Is>{}), ...);
}
template<class Act> inline void eachRow(const Act& act) { eachOf(std::make_index_sequence<kSide>{}, act); }

// Блок тела без перестановок: V A Vᵀ = D, V — нижняя треугольная с единицами на диагонали; в
// block — V, ответ — D⁻¹. Через определители блок не обращать: у звена цепи, упёртого одной
// точкой, жёсткости различаются в 10⁹ раз, и от определителя остаётся шум.
inline Twist unravel(Block& a) {
    constexpr Lanes x{1, 0, 0, 0};
    constexpr Lanes y{0, 1, 0, 0};
    constexpr Lanes z{0, 0, 1, 0};
    constexpr Lanes none{};
    Block v{{{x, none}, {y, none}, {z, none}, {none, x}, {none, y}, {none, z}}};
    Real inverse[kSide];
    eachRow([&](auto i) {
        const Twist row = a.rows[i];
        const Twist own = v.rows[i];
        const Real scale = inverse[i] = 1 / at<i>(row);
        eachRow([&](auto j) {
            if constexpr (j > i) {
                const Lanes share = all(scale * at<j>(row));
                if constexpr (j < 3) a.rows[j].linear -= share * row.linear;
                a.rows[j].angular -= share * row.angular;
                v.rows[j].linear -= share * own.linear;
                if constexpr (i >= 3) v.rows[j].angular -= share * own.angular;
            }
        });
    });
    a = v;
    return {Lanes{inverse[0], inverse[1], inverse[2], inverse[2]},
            Lanes{inverse[3], inverse[4], inverse[5], inverse[5]}};
}

// W = V A на месте — строка складывается из прежних строк выше неё, поэтому снизу вверх, — и S = D⁻¹ W.
inline void reduce(const Block& v, const Twist& pivots, Block& a, Block& scaled) {
    eachRow([&](auto up) {
        constexpr size_t i = kSide - 1 - up;
        Twist to = a.rows[i];
        eachRow([&](auto j) {
            if constexpr (j < i) {
                const Lanes share = all(at<j>(v.rows[i]));
                to.linear += share * a.rows[j].linear;
                to.angular += share * a.rows[j].angular;
            }
        });
        const Lanes scale = all(at<i>(pivots));
        a.rows[i] = to;
        scaled.rows[i] = {scale * to.linear, scale * to.angular};
    });
}

// to −= Aᵀ B; own — блок тела: его левая нижняя четверть не нужна.
template<bool own> inline void subtract(const Block& a, const Block& b, Block& to) {
    eachRow([&](auto i) {
        Lanes share[kSide];
        eachRow([&](auto k) { share[k] = all(at<i>(a.rows[k])); });
        if constexpr (!own || i < 3) to.rows[i].linear -= weightedRows<&Twist::linear>(share, b);
        to.rows[i].angular -= weightedRows<&Twist::angular>(share, b);
    });
}

// Оставшиеся тела и их соседи. Соседи тела — биты одной строки; тела с одним числом соседей — биты другой, поэтому
// тело с наименьшим числом соседей находится без обхода всех.
class NeighbourGraph {
public:
    explicit NeighbourGraph(size_t bodies)
        : m_words((bodies + 63) / 64),
          m_neighbours(bodies * m_words, 0),
          m_withDegree(bodies * m_words, 0),
          m_degree(bodies, 0),
          m_countWithDegree(bodies, 0) {}

    void connect(int a, int b) {
        setOf(a)[b / 64] |= bit(b);
        setOf(b)[a / 64] |= bit(a);
    }
    // Все пары связаны: дальше тела только убывают.
    void start() {
        for (int body = 0; body < int(m_degree.size()); ++body) enter(body);
    }
    // Тело с наименьшим числом соседей, при равенстве — с меньшим номером.
    int leastConnected() {
        while (!m_countWithDegree[m_least]) ++m_least;
        const std::uint64_t* candidates = &m_withDegree[m_least * m_words];
        size_t word = 0;
        while (!candidates[word]) ++word;
        return int(64 * word) + __builtin_ctzll(candidates[word]);
    }
    void appendNeighbours(int body, StepArray<int>& to) const {
        for (size_t word = 0; word < m_words; ++word)
            for (std::uint64_t rest = m_neighbours[size_t(body) * m_words + word]; rest; rest &= rest - 1)
                to.push_back(int(64 * word) + __builtin_ctzll(rest));
    }
    // Тело ушло: его соседи [first, last) теперь связаны друг с другом.
    void remove(int body, const int* first, const int* last) {
        leave(body);
        for (; first != last; ++first) {
            std::uint64_t* own = setOf(*first);
            for (size_t word = 0; word < m_words; ++word) own[word] |= setOf(body)[word];
            own[*first / 64] &= ~bit(*first);
            own[body / 64] &= ~bit(body);
            leave(*first);
            enter(*first);
            m_least = std::min(m_least, size_t(m_degree[*first]));
        }
    }

private:
    static std::uint64_t bit(int body) { return std::uint64_t(1) << (body & 63); }
    std::uint64_t* setOf(int body) { return &m_neighbours[size_t(body) * m_words]; }

    void enter(int body) {
        int degree = 0;
        for (size_t word = 0; word < m_words; ++word) degree += __builtin_popcountll(setOf(body)[word]);
        m_degree[body] = degree;
        m_withDegree[size_t(degree) * m_words + size_t(body) / 64] |= bit(body);
        ++m_countWithDegree[degree];
    }
    void leave(int body) {
        const int degree = m_degree[body];
        m_withDegree[size_t(degree) * m_words + size_t(body) / 64] &= ~bit(body);
        --m_countWithDegree[degree];
    }

    size_t m_words; // слов по 64 тела в одной строке
    StepArray<std::uint64_t> m_neighbours, m_withDegree;
    StepArray<int> m_degree, m_countWithDegree;
    size_t m_least = 0; // тел с меньшим числом соседей нет
};

} // namespace

void BodyMatrix::build(int bodies, const Pairs& links) {
    m_place.resize(size_t(bodies));
    m_diagonal.resize(size_t(bodies));
    m_pivots.resize(size_t(bodies));
    m_order.clear();
    m_rows.clear();
    m_columns.clear();
    m_links.clear();
    m_updates.clear();
    eliminate(bodies, links);
    for (Row& row : m_rows) {
        for (size_t p = row.begin; p < row.end; ++p) m_columns[p] = m_place[m_columns[p]];
        std::sort(m_columns.begin() + std::ptrdiff_t(row.begin), m_columns.begin() + std::ptrdiff_t(row.end));
    }
    m_blocks.resize(m_columns.size());
    m_scaled.resize(m_columns.size());
    for (const auto& [first, second] : links) {
        const int row = m_place[first];
        const int column = m_place[second];
        m_links.push_back({blockAt(std::min(row, column), std::max(row, column)), row > column});
    }
    for (Row& row : m_rows) {
        row.updates = m_updates.size();
        for (size_t p = row.begin; p < row.end; ++p)
            for (size_t q = p + 1; q < row.end; ++q) m_updates.push_back(blockAt(m_columns[p], m_columns[q]));
    }
}

// Порядок исключения: каждый раз — тело с наименьшим числом оставшихся соседей. Его соседи связываются друг с другом
// и становятся столбцами его строки.
void BodyMatrix::eliminate(int bodies, const Pairs& links) {
    NeighbourGraph graph{size_t(bodies)};
    for (const auto& [a, b] : links) graph.connect(a, b);
    graph.start();

    for (int place = 0; place < bodies; ++place) {
        const int body = graph.leastConnected();
        m_place[body] = place;
        m_order.push_back(body);

        Row row;
        row.begin = m_columns.size();
        graph.appendNeighbours(body, m_columns);
        row.end = m_columns.size();
        m_rows.push_back(row);
        graph.remove(body, m_columns.data() + row.begin, m_columns.data() + row.end);
    }
}

size_t BodyMatrix::blockAt(int row, int column) const {
    const Row& at = m_rows[row];
    const auto begin = m_columns.begin() + std::ptrdiff_t(at.begin);
    const auto end = m_columns.begin() + std::ptrdiff_t(at.end);
    return size_t(std::lower_bound(begin, end, column) - m_columns.begin());
}

void BodyMatrix::clear() { std::fill(m_blocks.begin(), m_blocks.end(), Block{}); }

// Строка k: W_kp = V_k A_kp и S_kp = D_k⁻¹ W_kp, затем A_pq −= W_kpᵀ S_kq.
void BodyMatrix::factor() {
    for (size_t k = 0; k < m_rows.size(); ++k) {
        const Row& row = m_rows[k];
        m_pivots[k] = unravel(m_diagonal[k]);
        for (size_t p = row.begin; p < row.end; ++p) reduce(m_diagonal[k], m_pivots[k], m_blocks[p], m_scaled[p]);
        size_t update = row.updates;
        for (size_t p = row.begin; p < row.end; ++p) {
            subtract<true>(m_blocks[p], m_scaled[p], m_diagonal[m_columns[p]]);
            for (size_t q = p + 1; q < row.end; ++q)
                subtract<false>(m_blocks[p], m_scaled[q], m_blocks[m_updates[update++]]);
        }
    }
}

void BodyMatrix::solve(StepArray<Twist>& x) const {
    for (size_t k = 0; k < m_rows.size(); ++k) {
        const Twist y = applied(m_diagonal[k], x[m_order[k]]);
        for (size_t p = m_rows[k].begin; p < m_rows[k].end; ++p) x[m_order[m_columns[p]]] -= blend(m_scaled[p], y);
        x[m_order[k]] = {m_pivots[k].linear * y.linear, m_pivots[k].angular * y.angular};
    }
    for (size_t k = m_rows.size(); k-- > 0;) {
        Twist own = x[m_order[k]];
        for (size_t p = m_rows[k].begin; p < m_rows[k].end; ++p) own -= applied(m_scaled[p], x[m_order[m_columns[p]]]);
        x[m_order[k]] = blend(m_diagonal[k], own);
    }
}

} // namespace kp
