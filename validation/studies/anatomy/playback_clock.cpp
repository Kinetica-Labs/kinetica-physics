// Replays wall-clock samples against the clock used by the interactive viewer.
#include "../../../viewer/PlaybackClock.h"
#include <cmath>
#include <cstdio>

namespace {

constexpr double step = 1.0 / 60;

struct Shown {
    int frames = 0, steps = 0;
};

// Окно на экране 60 Гц: шаг мира идёт physics, с, рисование — draw, с, готовый кадр ждёт срока экрана. Один долгий кадр, затем seconds секунд.
Shown afterStall(double physics, double draw, int seconds) {
    PlaybackClock clock(0, step, step);
    double now = 5 * step;
    Shown shown;
    for (const double end = now + seconds; now < end - 1e-9; ++shown.frames) {
        const int count = clock.steps(now, false, false, false, physics, draw);
        shown.steps += count;
        now += std::ceil((count * physics + draw) / step) * step;
    }
    return shown;
}

} // namespace

int main() {
    std::puts("display_hz,real_seconds,physics_frames,physics_seconds,pass");
    bool pass = true;
    for (const int hz : {30, 60, 120, 144, 165, 240}) {
        PlaybackClock clock(0, step, 1.0 / hz);
        int frames = 0;
        for (int i = 1; i <= 10 * hz; ++i)
            frames += clock.steps(double(i) / hz, false, false, false, 0, 0);
        const bool correct = frames <= 600 && frames >= 599;
        pass &= correct;
        std::printf("%d,10,%d,%.9g,%d\n", hz, frames, frames * step, int(correct));
    }
    PlaybackClock clock(0, step, step);
    const bool pause = clock.steps(5, true, false, false, 0, 0) == 0;
    const bool single = clock.steps(8, true, true, false, 0, 0) == 1;
    const bool resume = clock.steps(8.001, false, false, false, 0, 0) == 0;
    int caught = 0;
    for (int i = 0; i < 120; ++i) caught += clock.steps(12 + i / 120.0, false, false, false, 0, 0); // простой в четыре секунды
    const bool bounded = caught >= 60 && caught <= 64;
    const bool exportFrame = clock.steps(13.001, false, false, true, 0, 0) == 1;
    // Шаг с рисованием укладываются в срок экрана — после заминки снова 60 кадров; не укладываются — 30, но без отставания от часов.
    const Shown quick = afterStall(0.0055, 0.0072, 4), slow = afterStall(0.0115, 0.0072, 4);
    const bool smooth = quick.frames >= 236 && quick.steps >= 239, paced = slow.frames >= 118 && slow.steps >= 236;
    std::fprintf(stderr, "pause=%d single_step=%d resume=%d stall_limit=%d export_one=%d after_stall=%d (%d frames, %d steps) slow_step=%d (%d frames, %d steps)\n",
                 pause, single, resume, bounded, exportFrame, smooth, quick.frames, quick.steps, paced, slow.frames, slow.steps);
    return pass && pause && single && resume && bounded && exportFrame && smooth && paced ? 0 : 1;
}
