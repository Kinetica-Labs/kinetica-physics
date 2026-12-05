#pragma once

// Текущая частота кадров окна, как в игре: сколько кадров нарисовано за последние полсекунды, в пересчёте на секунду.
// Обновляется дважды в секунду: число, которое меняется с каждым кадром, не прочесть.
class FrameRate {
public:
    // Вызывается раз в кадр; now — часы окна, с. Возвращает кадров в секунду.
    double add(double now) {
        ++frames_;
        if (now - since_ >= 0.5) value_ = frames_ / (now - since_), frames_ = 0, since_ = now;
        return value_;
    }
private:
    double since_ = 0, value_ = 0;
    int frames_ = 0;
};
