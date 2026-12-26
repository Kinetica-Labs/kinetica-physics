#pragma once
// Вещественное число движка. Одно определение на весь код: точность меняется здесь.
//
// Двойная точность — основная и единственная, которая проходит приёмку. Допуски алгоритмов
// выражены через kEpsilon, чтобы сборка с float оставалась возможной, но для неё их нужно
// проверять заново.
//
// Правило детерминизма: движок пользуется только сложением, вычитанием, умножением, делением
// и квадратным корнем — по IEEE 754 они округляются одинаково на любой машине. Синус, косинус,
// арктангенс и прочие функции стандартной библиотеки дают разные биты на разных платформах,
// поэтому в ядре не вызываются; когда они понадобятся, они будут написаны здесь же из тех
// же пяти операций. Правило проверяется сборкой: tests/check_no_libm.sh.

#include <cmath>
#include <initializer_list>
#include <limits>

namespace kp {

using Real = double;

constexpr Real kEpsilon = std::numeric_limits<Real>::epsilon();
constexpr Real kPi = Real(3.14159265358979323846264338327950288);

// Встроенные функции компилятора, а не std::: корень по IEEE 754 округляется правильно везде, и
// вызова libm за ним нет.
// Шаблоном: ветка для другой точности не проверяется и не предупреждает.
template<class T> inline T rootOf(T x) {
    if constexpr (sizeof(T) == sizeof(float))
        return __builtin_sqrtf(x);
    else
        return __builtin_sqrt(x);
}
template<class T> inline T magnitudeOf(T x) {
    if constexpr (sizeof(T) == sizeof(float))
        return __builtin_fabsf(x);
    else
        return __builtin_fabs(x);
}
inline Real sqrt(Real x) { return rootOf(x); }
inline Real abs(Real x) { return magnitudeOf(x); }
inline bool isFinite(Real x) { return __builtin_isfinite(x); }

// Номер оси, 0–2, вдоль которой число along(k) больше всех по модулю; из равных — первая.
template<class Along> inline int longestAxis(const Along& along) {
    int longest = 0;
    for (int k = 1; k < 3; ++k)
        if (abs(along(k)) > abs(along(longest))) longest = k;
    return longest;
}

// Синус и косинус без библиотеки: только сложение, умножение и сравнение.
//
// Библиотечные sin и cos на разных машинах и компиляторах округляют по-разному, а сложение и
// умножение по стандарту IEEE 754 дают одни и те же биты везде (слияние умножения со сложением
// запрещено флагом сборки). Поэтому здесь результат повторяется побитово на любой платформе.
//
// Угол приводится к отрезку [−π/4, π/4] вычитанием целого числа четвертей оборота; на этом отрезке
// синус и косинус считаются отрезками своих рядов Тейлора, которых хватает до последнего знака:
// первый отброшенный член синуса — (π/4)¹⁷ / 17! ≈ 5·10⁻¹⁷, косинуса — (π/4)¹⁸ / 18! ≈ 2·10⁻¹⁸.

struct SinCos {
    Real sin, cos;
};

// Угол в радианах, по модулю меньше миллиона оборотов.
inline SinCos sinCos(Real angle) {
    // Число четвертей оборота — ближайшее целое к angle · 2/π. π/2 вычитается двумя частями:
    // старшая часть записана с запасом нулевых младших битов, поэтому её произведение на число
    // четвертей точно, а остаток не теряет знаков (Cody, Waite, «Software Manual for the Elementary
    // Functions», 1980).
    constexpr Real kTwoOverPi = Real(0.63661977236758134308);
    constexpr Real kHalfPiHigh = Real(1.57079632673412561417), kHalfPiLow = Real(6.07710050650619224932e-11);
    const long long quarters = static_cast<long long>(angle * kTwoOverPi + (angle < 0 ? Real(-0.5) : Real(0.5)));
    const Real r = (angle - Real(quarters) * kHalfPiHigh) - Real(quarters) * kHalfPiLow;

    const Real z = r * r;
    const Real sine = r + r * z *
                              (Real(-1) / 6 +
                               z * (Real(1) / 120 +
                                    z * (Real(-1) / 5040 +
                                         z * (Real(1) / 362880 +
                                              z * (Real(-1) / 39916800 +
                                                   z * (Real(1) / 6227020800.0 + z * (Real(-1) / 1307674368000.0)))))));
    const Real cosine = 1 + z * (Real(-1) / 2 +
                                 z * (Real(1) / 24 +
                                      z * (Real(-1) / 720 + z * (Real(1) / 40320 +
                                                                 z * (Real(-1) / 3628800 +
                                                                      z * (Real(1) / 479001600.0 +
                                                                           z * (Real(-1) / 87178291200.0 +
                                                                                z * (Real(1) / 20922789888000.0))))))));
    // Четверть оборота меняет синус и косинус местами со сменой знака.
    switch (quarters & 3) {
    case 0:
        return {sine, cosine};
    case 1:
        return {cosine, -sine};
    case 2:
        return {-sine, -cosine};
    default:
        return {-cosine, sine};
    }
}

// Угол k-й из count точек, расставленных по окружности поровну.
inline SinCos evenTurn(int k, int count) { return sinCos(2 * kPi * Real(k) / Real(count)); }

// Два угла φ, при которых a cos φ + b sin φ = c: места, где окружность пересекает прямую. visit получает SinCos угла и
// номер места, 0 или 1. Если прямая окружность не пересекает или только касается её, мест нет.
template<class Visit> inline void visitCircleCrossings(Real a, Real b, Real c, Visit&& visit) {
    const Real square = a * a + b * b;
    if (square <= c * c) return;
    const Real root = sqrt(square - c * c);
    for (int sign : {-1, 1}) {
        const SinCos angle{(b * c + sign * a * root) / square, (a * c - sign * b * root) / square};
        visit(angle, sign > 0);
    }
}

// Угол точки (x, y) на плоскости, от −π до π, как atan2 стандартной библиотеки: обратное к sinCos,
// тоже без библиотеки. Грубая оценка арктангенса уточняется по своему же синусу и косинусу: для
// единичного вектора (c, s) sin(θ − a) = s · cos a − c · sin a, и это почти сама поправка θ − a.
// Ошибка за проход падает как её куб, делённый на шесть: с 0,005 рад до округления — за два
// прохода; третий — запас. Вне пространства kp вызывать как kp::atan2: глобальный ::atan2 из
// <cmath> для double с ним неразличим.
inline Real atan2(Real y, Real x) {
    const Real norm = sqrt(y * y + x * x);
    if (norm == 0) return 0;
    const Real s = y / norm;
    const Real c = x / norm;
    const Real ax = c < 0 ? -c : c;
    const Real ay = s < 0 ? -s : s;
    const Real t = ax > ay ? ay / ax : ax / ay;
    Real angle = t / (1 + Real(0.28) * t * t);
    if (ay > ax) angle = Real(1.57079632679489661923) - angle;
    if (c < 0) angle = kPi - angle;
    if (s < 0) angle = -angle;
    for (int pass = 0; pass < 3; ++pass) {
        const SinCos now = sinCos(angle);
        angle += s * now.cos - c * now.sin;
    }
    return angle;
}

} // namespace kp
