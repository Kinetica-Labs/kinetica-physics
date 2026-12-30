#pragma once
// Решение линейной системы с симметричной положительно определённой матрицей разложением
// Холецкого: A = L Lᵀ, затем две подстановки. Только сложение, умножение, деление и корень.

#include "Tolerances.hpp"

#include "memory/StepMemory.hpp"
#include "math/math_functions.hpp"

#include <algorithm>

namespace kp {

// Симметричная матрица, хранимая по профилю: в строке i лежат элементы от столбца first[i] до
// диагонали. Левее профиля матрица нулевая, и множитель L разложения остаётся там нулевым,
// поэтому хранить и считать нужно только профиль. У задачи контакта, где неизвестные идут остров
// за островом и пара за парой вдоль стопки, профиль узкий: и память, и время растут как
// n · (ширина ленты)², а не как n² и n³.
struct ProfileMatrix {
    StepArray<int> first;    // первый хранимый столбец каждой строки
    StepArray<size_t> start; // где в values начинается строка
    StepArray<Real> values;

    int size() const { return int(first.size()); }
    // Добавляет следующую строку с профилем от столбца firstColumn; её элементы нулевые.
    void addRow(int firstColumn) {
        start.push_back(values.size());
        values.resize(values.size() + size_t(size() - firstColumn + 1), 0);
        first.push_back(firstColumn);
    }
    // Элемент строки i в столбце j, first[i] <= j <= i.
    Real& at(int i, int j) { return values[start[i] + size_t(j - first[i])]; }
    Real at(int i, int j) const { return values[start[i] + size_t(j - first[i])]; }
};

// Разложение на месте: в a остаётся нижний множитель L, в skipped — маска пропущенных строк.
//
// Матрица может быть вырожденной: строка, которая линейно выражается через предыдущие, даёт
// нулевой ведущий элемент. Такая строка пропускается, её неизвестная полагается равной нулю.
// Для задачи контакта это четвёртая точка на грани, которую уже держат три: силу между четырьмя
// точками можно распределить по-разному при тех же скоростях, и здесь выбирается распределение
// без лишней точки. Ведущий элемент считается нулевым, если он меньше dependent от исходного
// диагонального.
template<class Mask> void factorCholesky(ProfileMatrix& a, Mask& skipped, Real dependent = kDependentPivot) {
    const int n = a.size();
    skipped.assign(size_t(n), 0);
    for (int i = 0; i < n; ++i) { // строка i множителя L
        const int from = a.first[i];
        const Real original = a.at(i, i);
        for (int j = from; j < i; ++j) {
            if (skipped[j]) {
                a.at(i, j) = 0;
                continue;
            }
            Real value = a.at(i, j);
            for (int k = std::max(from, a.first[j]); k < j; ++k) value -= a.at(i, k) * a.at(j, k);
            a.at(i, j) = value / a.at(j, j);
        }
        Real diagonal = original;
        for (int k = from; k < i; ++k) diagonal -= a.at(i, k) * a.at(i, k);
        if (!(diagonal > dependent * original)) {
            // Пропущенная строка не должна влиять на остальные: её часть в L обнуляется.
            skipped[i] = 1;
            for (int k = from; k < i; ++k) a.at(i, k) = 0;
            a.at(i, i) = 1;
            continue;
        }
        a.at(i, i) = sqrt(diagonal);
    }
}

// Две подстановки для новой правой части b. Разложение остаётся неизменным.
template<class Mask, class Vector> void solveFactored(const ProfileMatrix& a, const Mask& skipped, Vector& b) {
    const int n = a.size();
    for (int i = 0; i < n; ++i) { // L y = b
        for (int k = a.first[i]; k < i; ++k) b[i] -= a.at(i, k) * b[k];
        b[i] = skipped[i] ? Real(0) : b[i] / a.at(i, i);
    }
    for (int i = n - 1; i >= 0; --i) { // Lᵀ x = y: найденное x[i] сразу вычитается из строк выше
        b[i] = skipped[i] ? Real(0) : b[i] / a.at(i, i);
        for (int k = a.first[i]; k < i; ++k) b[k] -= a.at(i, k) * b[i];
    }
}

// Однократное решение. При нескольких правых частях достаточно одного factorCholesky.
template<class Vector> void solveCholesky(ProfileMatrix& a, Vector& b, Real dependent = kDependentPivot) {
    const StepMemory::Scope scope; // первым: массив ниже берёт память уже из него
    StepArray<char> skipped;
    factorCholesky(a, skipped, dependent);
    solveFactored(a, skipped, b);
}

} // namespace kp
