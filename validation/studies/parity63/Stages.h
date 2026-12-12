#pragma once
#include <iomanip>
#include <fstream>

// Только для однопоточной диагностики. Счётчики в копиях файлов, без изменений в SDK.
extern "C" {
int requests = 0, continuous = 0, fastBodies = 0, candidates = 0, recovered = 0;
}

struct Stages {
    std::ofstream out;
    int index = 0;
    Stages() {
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(std::getenv("PARITY_STAGES"));
        out << "frame,candidates,recovered,patches,rows,fast,discrete,continuous,search,prepare,integrate,solve,store\n"
            << std::setprecision(12);
    }
    void write(int patches, int rows, double search, double prepare, double integrate, double solve, double store) {
        out << index++ << ',' << candidates << ',' << recovered << ',' << patches << ',' << rows << ','
            << fastBodies << ',' << requests - continuous << ',' << continuous << ','
            << search << ',' << prepare << ',' << integrate << ',' << solve << ',' << store << '\n';
        requests = continuous = fastBodies = candidates = recovered = 0;
    }
};

#ifdef KP_EQUAL_MODE
struct Watch : kp::StepObserver {
    atomstudy::Clock::time_point last;
    double time[int(kp::StepStage::Memory)+1]{};
    void after(kp::StepStage stage, const kp::World&) override {
        const auto now = atomstudy::Clock::now();
        time[int(stage)] += std::chrono::duration<double,std::milli>(now-last).count();
        last = now;
    }
    void report(Stages& stages, const kp::World& world) {
        using Stage = kp::StepStage;
        const auto& step = boxStep(world);
        recovered += step.recycledEmpty();
        stages.write(step.solvedContacts(),step.solvedPoints(),time[int(Stage::Pairs)],time[int(Stage::Contacts)],
                     time[int(Stage::Forces)]+time[int(Stage::Motion)],
                     time[int(Stage::WarmStart)]+time[int(Stage::Normals)]+time[int(Stage::Friction)],
                     time[int(Stage::Memory)]);
        for (double& t : time) t = 0;
    }
};
#endif
