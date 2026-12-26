#pragma once
// Обход расписания касаний (ContactSchedule) потоками кадра (FrameScheduler): так проходы по касаниям идут по
// пачкам, не мешая друг другу.

#include "threads/FrameScheduler.hpp"
#include "ContactSchedule.hpp"

namespace kp {

// Идёт по уровням расписания. В уровне каждую область решает один поток, подряд; потоки ждут друг друга
// только между уровнями. range(begin, end) решает пачки [begin, end) подряд. Короткий уровень решается одним
// потоком: ожидание дороже работы.
template<class Range>
void forEachLevel(const StageRunner& runner, const ContactSchedule& schedule, const Range& range) {
    size_t nextRegion = 0;
    for (size_t level = 0; level < schedule.levelEnds.size(); ++level) {
        const size_t firstRegion = nextRegion;
        const size_t endRegion = schedule.levelEnds[level];
        const size_t regionCount = endRegion - firstRegion;
        const size_t batchCount = schedule.regionEnds[endRegion - 1] - schedule.firstBatch(firstRegion);
        const auto solveRegions = [&](size_t begin, size_t end) {
            range(schedule.firstBatch(firstRegion + begin), schedule.regionEnds[firstRegion + end - 1]);
        };
        if (!runner.scheduler || regionCount < 2 || batchCount < kMinBatchesForParallelLevel)
            solveRegions(0, regionCount);
        else
            runner.scheduler->run(FrameStage(int(FrameStage::Levels) + int(level)), regionCount, 1, solveRegions);
        nextRegion = endRegion;
    }
}

} // namespace kp
