#include "LinkageMatrix.hpp"

#include <algorithm>

namespace kp {
namespace {

// a ← L, где L Lᵀ = a. Опорный элемент не меньше smallestPivots: у повторяющихся уравнений после вычитаний остаётся
// одно округление, и оно бывает отрицательным.
void factorizeBlock(LinkageBlock& a, const LinkageRow& smallestPivots) {
    for (int j = 0; j < 6; ++j) {
        Real pivot = a[j][j];
        for (int k = 0; k < j; ++k) pivot -= a[j][k] * a[j][k];
        a[j][j] = sqrt(std::max(pivot, smallestPivots[j]));
        for (int i = j + 1; i < 6; ++i) {
            Real value = a[i][j];
            for (int k = 0; k < j; ++k) value -= a[i][k] * a[j][k];
            a[i][j] = value / a[j][j];
        }
    }
}

// b ← b L⁻ᵀ.
void divideByTransposed(LinkageBlock& b, const LinkageBlock& lower) {
    for (LinkageRow& row : b)
        for (int j = 0; j < 6; ++j) {
            for (int k = 0; k < j; ++k) row[j] -= row[k] * lower[j][k];
            row[j] /= lower[j][j];
        }
}

// c ← c − a bᵀ.
void subtractProduct(LinkageBlock& c, const LinkageBlock& a, const LinkageBlock& b) {
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            for (int k = 0; k < 6; ++k) c[i][j] -= a[i][k] * b[j][k];
}

} // namespace

LinkageMatrix::LinkageMatrix(StepArray<StepArray<int>> neighbours) : m_diagonal(neighbours.size()) {
    for (size_t j = 0; j < neighbours.size(); ++j) {
        StepArray<int>& rows = neighbours[j];
        std::sort(rows.begin(), rows.end());
        rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
        rows.erase(rows.begin(), std::upper_bound(rows.begin(), rows.end(), int(j)));
    }
    addFill(neighbours);

    m_columnStart.push_back(0);
    for (const StepArray<int>& rows : neighbours) {
        m_rows.insert(m_rows.end(), rows.begin(), rows.end());
        m_columnStart.push_back(int(m_rows.size()));
    }
    m_below.resize(m_rows.size());
}

// Исключение столбца связывает между собой все его строки: достаточно передать их столбцу наименьшей из них.
void LinkageMatrix::addFill(StepArray<StepArray<int>>& rows) {
    for (const StepArray<int>& column : rows) {
        if (column.size() < 2) continue;
        StepArray<int>& next = rows[size_t(column.front())];
        StepArray<int> merged;
        std::set_union(next.begin(), next.end(), column.begin() + 1, column.end(), std::back_inserter(merged));
        next = std::move(merged);
    }
}

void LinkageMatrix::clear() {
    std::fill(m_diagonal.begin(), m_diagonal.end(), LinkageBlock{});
    std::fill(m_below.begin(), m_below.end(), LinkageBlock{});
}

size_t LinkageMatrix::blockIndex(int row, int column) const {
    const auto begin = m_rows.begin() + m_columnStart[size_t(column)];
    const auto end = m_rows.begin() + m_columnStart[size_t(column) + 1];
    return size_t(std::lower_bound(begin, end, row) - m_rows.begin());
}

void LinkageMatrix::factorize() {
    StepArray<LinkageRow> smallestPivots(m_diagonal.size());
    for (size_t j = 0; j < m_diagonal.size(); ++j)
        for (int i = 0; i < 6; ++i) {
            smallestPivots[j][i] = kSharedLoad * m_diagonal[j][i][i];
            m_diagonal[j][i][i] += smallestPivots[j][i];
        }
    for (size_t column = 0; column < m_diagonal.size(); ++column) {
        factorizeBlock(m_diagonal[column], smallestPivots[column]);
        const size_t begin = size_t(m_columnStart[column]);
        const size_t end = size_t(m_columnStart[column + 1]);
        for (size_t i = begin; i < end; ++i) divideByTransposed(m_below[i], m_diagonal[column]);
        for (size_t i = begin; i < end; ++i) {
            subtractProduct(m_diagonal[size_t(m_rows[i])], m_below[i], m_below[i]);
            for (size_t k = begin; k < i; ++k) subtractProduct(below(m_rows[i], m_rows[k]), m_below[i], m_below[k]);
        }
    }
}

void LinkageMatrix::solve(StepArray<LinkageRow>& values) const {
    for (size_t column = 0; column < values.size(); ++column) { // L y = b
        LinkageRow& x = values[column];
        const LinkageBlock& lower = m_diagonal[column];
        for (int i = 0; i < 6; ++i) {
            for (int k = 0; k < i; ++k) x[i] -= lower[i][k] * x[k];
            x[i] /= lower[i][i];
        }
        for (int b = m_columnStart[column]; b < m_columnStart[column + 1]; ++b)
            for (int i = 0; i < 6; ++i)
                for (int k = 0; k < 6; ++k) values[size_t(m_rows[size_t(b)])][i] -= m_below[size_t(b)][i][k] * x[k];
    }
    for (size_t column = values.size(); column-- > 0;) { // Lᵀ x = y
        LinkageRow& x = values[column];
        const LinkageBlock& lower = m_diagonal[column];
        for (int b = m_columnStart[column]; b < m_columnStart[column + 1]; ++b)
            for (int k = 0; k < 6; ++k)
                for (int i = 0; i < 6; ++i) x[k] -= m_below[size_t(b)][i][k] * values[size_t(m_rows[size_t(b)])][i];
        for (int i = 6; i-- > 0;) {
            for (int k = i + 1; k < 6; ++k) x[i] -= lower[k][i] * x[k];
            x[i] /= lower[i][i];
        }
    }
}

} // namespace kp
