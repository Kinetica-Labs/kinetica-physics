#pragma once
// Пул потоков для независимых заданий.
//
// run(count, job) вызывает job(0) … job(count − 1) — каждое ровно один раз, в неизвестном порядке и в
// разных потоках — и возвращается, когда все закончились. Задания разбираются по одному через общий
// счётчик: поток, которому досталось тяжёлое задание, не задерживает остальные, и нагрузка
// выравнивается сама. Ждать приходится только тех, кто успел взять задание: поток, проснувшийся
// после конца круга, в него не входит — иначе кадр стоял бы, пока система будит заснувшее ядро
// (замер study-frame-times: выбросы до 9 мс при шаге 1,6 мс). Ответ движка от числа потоков зависеть не должен, поэтому задание пишет только в
// своё место, а склеивает результаты вызывающий — в порядке номеров.

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace kp {

class WorkerPool {
public:
    // Общий пул процесса; потоков — по числу ядер, пока не задано иное.
    static WorkerPool& shared();
    explicit WorkerPool(int threads);
    ~WorkerPool();
    WorkerPool(const WorkerPool&) = delete;
    WorkerPool& operator=(const WorkerPool&) = delete;

    int threads() const { return int(workers_.size()) + 1; }
    // Число потоков вместе с вызывающим; один — задания идут в вызывающем потоке по порядку.
    void resize(int threads);
    void run(size_t count, const std::function<void(size_t)>& job);
    // Один вызов на участника. Вызывающий всегда имеет номер 0, остальные
    // получают номера 1…count−1. Занятый пул даёт вложенному вызову (0,1).
    using WorkerJob = std::function<void(int index, int count)>;
    void runWorkers(const WorkerJob& job);

private:
    void work(int index);
    void drain();
    void stop();

    std::vector<std::thread> workers_;
    std::mutex mutex_;
    std::condition_variable wake_, finished_;
    const std::function<void(size_t)>* job_ = nullptr;
    const WorkerJob* workerJob_ = nullptr;
    size_t count_ = 0, busy_ = 0, round_ = 0, started_ = 0; // busy_ — потоков, разбирающих задания круга; started_ — вошедших в работу
    std::atomic<size_t> next_{0};
    bool open_ = false, stopping_ = false;     // open_ — круг ещё принимает потоки
};

} // namespace kp
