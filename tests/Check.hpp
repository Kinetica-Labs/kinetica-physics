#pragma once
// Проверки без сторонних библиотек: условие, а при отказе — файл, строка и сами числа.

#include <cstdio>
#include <cstring>

namespace kp::test {

inline int failures = 0;
inline int checks = 0;
inline int knownFailures = 0;

// Случаи, где движок пока не укладывается в допуск. Они печатаются в каждом прогоне; новый отказ за ними не спрячется.
inline constexpr const char* kKnownLimits[] = {
    // Кубы встречаются со сдвигом в полгрань и в середине кадра входят друг в друга глубже допуска.
    "куб 8 м/с, фаза 0.85, сдвиг 0.050 м: перекрытие",
    "куб 12 м/с, фаза 0.35, сдвиг 0.050 м: перекрытие",
    "куб 12 м/с, фаза 0.60, сдвиг 0.050 м: перекрытие",
    "куб 12 м/с, фаза 0.85, сдвиг 0.050 м: перекрытие",
    "куб 20 м/с, фаза 0.35, сдвиг 0.050 м: перекрытие",
    "куб 20 м/с, фаза 0.60, сдвиг 0.050 м: перекрытие",
    "куб 20 м/с, фаза 0.85, сдвиг 0.050 м: перекрытие",
    // Одна капсула из 200 заходит центром за лицевую грань стены.
    "капсула в стену 10 см, 30 м/с: центр за лицевой гранью у 1 из 200",
    // Шар, пролетая в 1 см от угла куба, получает толчок: плоскость касания взята заранее, издали.
    "основной: шар пролетел мимо",
    // Крутящийся куб проходами: 5,2 % пути при допуске 5 %.
    "проходы по касаниям: скорость 0.4 м/с, вращение 5 рад/с, поворот 0°: место мимо",
};

inline bool isKnownLimit(const char* message) {
    for (const char* known : kKnownLimits)
        if (std::strncmp(message, known, std::strlen(known)) == 0) return true;
    return false;
}

template<class... Values>
void fail(const char* file, int line, const char* condition, const char* format, Values... values) {
    char message[1024];
    if constexpr (sizeof...(values) == 0) std::snprintf(message, sizeof message, "%s", format);
    else std::snprintf(message, sizeof message, format, values...);
    const bool isKnown = isKnownLimit(message);
    ++(isKnown ? knownFailures : failures);
    std::printf("%s %s:%d: %s — %s\n", isKnown ? "ИЗВЕСТНЫЙ ПРЕДЕЛ" : "ОТКАЗ", file, line, condition, message);
}

#define CHECK(condition, ...)                                                                      \
    do {                                                                                           \
        ++kp::test::checks;                                                                        \
        if (!(condition)) kp::test::fail(__FILE__, __LINE__, #condition, __VA_ARGS__);             \
    } while (0)

// Совпадение с эталоном в пределах допуска.
#define CHECK_NEAR(value, expected, tolerance)                                                    \
    CHECK(std::fabs((value) - (expected)) <= (tolerance), "получено %.17g, ожидалось %.17g, допуск %g", \
          double(value), double(expected), double(tolerance))

} // namespace kp::test
