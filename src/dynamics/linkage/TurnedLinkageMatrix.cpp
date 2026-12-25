#include "TurnedLinkageMatrix.h"

#include <cmath>
#include <utility>

namespace kp {
namespace {

LinkageBlock product(const LinkageBlock& a, const LinkageBlock& b) {
    LinkageBlock result{};
    for (int i = 0; i < 6; ++i)
        for (int k = 0; k < 6; ++k)
            for (int j = 0; j < 6; ++j) result[i][j] += a[i][k] * b[k][j];
    return result;
}

void subtract(LinkageBlock& from, const LinkageBlock& block) {
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) from[i][j] -= block[i][j];
}

// y ← y − a x.
void subtractProduct(LinkageRow& y, const LinkageBlock& a, const LinkageRow& x) {
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) y[i] -= a[i][j] * x[j];
}

// Обращение по Жордану. Добавка kSharedLoad — та же, что у LinkageMatrix: в замкнутом контуре уравнения повторяются.
LinkageBlock inverse(LinkageBlock a) {
    LinkageBlock result{};
    LinkageRow smallestPivots;
    for (int i = 0; i < 6; ++i) {
        result[i][i] = 1;
        smallestPivots[i] = kSharedLoad * std::abs(a[i][i]);
        a[i][i] += smallestPivots[i];
    }
    for (int column = 0; column < 6; ++column) {
        const Real pivot = std::abs(a[column][column]) > smallestPivots[column] ? a[column][column]
                                                                                : smallestPivots[column];
        for (int k = 0; k < 6; ++k) {
            a[column][k] /= pivot;
            result[column][k] /= pivot;
        }
        for (int i = 0; i < 6; ++i) {
            const Real factor = i == column ? 0 : a[i][column];
            for (int k = 0; k < 6; ++k) {
                a[i][k] -= factor * a[column][k];
                result[i][k] -= factor * result[column][k];
            }
        }
    }
    return result;
}

} // namespace

TurnedLinkageMatrix::TurnedLinkageMatrix(const LinkageMatrix& pattern)
    : m_pattern(pattern), m_diagonal(pattern.size()), m_below(pattern.rows().size()), m_above(pattern.rows().size()) {}

void TurnedLinkageMatrix::factorize() {
    for (size_t column = 0; column < m_diagonal.size(); ++column) {
        m_diagonal[column] = inverse(m_diagonal[column]);
        eliminate(column);
    }
}

void TurnedLinkageMatrix::eliminate(size_t column) {
    const auto [begin, end] = m_pattern.blocksOf(column);
    const StepArray<int>& rows = m_pattern.rows();
    for (size_t i = begin; i < end; ++i) m_below[i] = product(m_below[i], m_diagonal[column]);
    for (size_t i = begin; i < end; ++i) {
        subtract(m_diagonal[size_t(rows[i])], product(m_below[i], m_above[i]));
        for (size_t k = begin; k < i; ++k) {
            subtract(below(rows[i], rows[k]), product(m_below[i], m_above[k]));
            subtract(above(rows[i], rows[k]), product(m_below[k], m_above[i]));
        }
    }
}

void TurnedLinkageMatrix::solve(StepArray<LinkageRow>& values) const {
    const StepArray<int>& rows = m_pattern.rows();
    for (size_t column = 0; column < values.size(); ++column) {
        const auto [begin, end] = m_pattern.blocksOf(column);
        for (size_t i = begin; i < end; ++i) subtractProduct(values[size_t(rows[i])], m_below[i], values[column]);
    }
    for (size_t column = values.size(); column-- > 0;) {
        const auto [begin, end] = m_pattern.blocksOf(column);
        LinkageRow rest = values[column];
        for (size_t i = begin; i < end; ++i) subtractProduct(rest, m_above[i], values[size_t(rows[i])]);
        values[column] = {};
        for (int i = 0; i < 6; ++i)
            for (int k = 0; k < 6; ++k) values[column][i] += m_diagonal[column][i][k] * rest[k];
    }
}

} // namespace kp
