#pragma once
// Чем шагать миру: слово exact или realtime — из командной строки или из переменной KP_METHOD.

#include "world/World.hpp"

#include <cstdlib>
#include <stdexcept>
#include <string>

namespace kp {

inline StepMethod stepMethodOf(const std::string& word) {
    if (word == "exact") return StepMethod::Exact;
    if (word == "realtime") return StepMethod::Realtime;
    throw std::runtime_error("шаг — exact или realtime, а не " + word);
}

inline StepMethod stepMethodFromEnvironment(StepMethod fallback) {
    const char* word = std::getenv("KP_METHOD");
    return word ? stepMethodOf(word) : fallback;
}

inline const char* titleOf(StepMethod method) {
    switch (method) {
    case StepMethod::Exact: return "точный";
    case StepMethod::Realtime: return "в реальном времени";
    }
    return "";
}

} // namespace kp
