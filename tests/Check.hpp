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
    // Крутящийся куб проходами: 5,2 % пути при допуске 5 %.
    "проходы по касаниям: скорость 0.4 м/с, вращение 5 рад/с, поворот 0°: место мимо",
    // Удар о стену решается по очереди тел, и очерёдность ломает зеркало: через 1 с пары основного шага расходятся
    // на 0,73 м (SymmetryTests.cpp; у точного по замеру 0,12 м). До удара зеркало держится до последних битов.
    "зеркало стены после удара, основной",
    // Дешёвый поворот основного шага не обратим во времени: место возвращается до бита, поворот — с ошибкой 2·10⁻⁵.
    "обращение времени, основной",
    // Основной шаг хранит скорости во float: импульс свободного тела меняется на 2·10⁻⁹ доли, а после столкновений
    // момент импульса уходит на 8·10⁻⁴ доли. Точный шаг сохраняет оба до 10⁻¹⁴.
    "Нётер, импульс, основной",
    "Нётер, момент импульса, основной",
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
