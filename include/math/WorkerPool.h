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

    int threads() const { return int(m_workers.size()) + 1; }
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

    std::vector<std::thread> m_workers;
    std::mutex m_mutex;
    std::condition_variable m_wake, m_finished;
    const std::function<void(size_t)>* m_job = nullptr;
    const WorkerJob* m_workerJob = nullptr;
    size_t m_count = 0, m_busy = 0, m_round = 0, m_started = 0; // m_busy — потоков, разбирающих задания круга; m_started — вошедших в работу
    std::atomic<size_t> m_next{0};
    bool m_open = false, m_stopping = false;     // m_open — круг ещё принимает потоки
};

} // namespace kp
