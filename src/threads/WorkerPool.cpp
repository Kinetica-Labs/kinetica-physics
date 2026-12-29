#include "threads/WorkerPool.hpp"

#include "memory/StepMemory.hpp"

#include <algorithm>
#include <exception>

namespace kp {
namespace {

// Потоков у общего пула, не больше. Каждый новый поток надо разбудить и дождаться, а работы в кадре на всех не
// хватает: на процессоре с 24 потоками и пирамида, и высокий столбик считаются на восьми быстрее, чем на всех.
// Миру из многих тысяч тел число потоков поднимает resize.
constexpr unsigned kMostThreads = 8;

} // namespace

// На Windows общий пул не удаляется. Когда движок собран в DLL, система при выходе сначала обрывает все потоки и
// только потом удаляет статические объекты. Оборванный поток навсегда числится ждущим m_wake, и удаление m_wake
// у g++ (MinGW) ждёт его вечно: программа всё посчитала, но не закрывается.
WorkerPool& WorkerPool::shared() {
    const int threads = int(std::clamp(std::thread::hardware_concurrency(), 1u, kMostThreads));
#ifdef _WIN32
    static WorkerPool& pool = *new WorkerPool(threads);
#else
    static WorkerPool pool(threads);
#endif
    return pool;
}

WorkerPool::WorkerPool(int threads) { resize(threads); }

WorkerPool::~WorkerPool() { stop(); }

void WorkerPool::stop() {
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        m_stopping = true;
    }
    m_wake.notify_all();
    for (std::thread& worker : m_workers) worker.join();
    m_workers.clear();
    m_stopping = false;
    m_started = 0;
}

// Возвращается, когда каждый поток завёл свой запас памяти шага: остановка пула не должна
// застать поток на старте. У g++ MinGW 16.2 объект потока с деструктором портился, если
// одни потоки стартовали, пока другие выходили, — программа, менявшая размер пула первым
// делом, падала с ошибкой кучи (проверка poolStopsRightAfterStart).
void WorkerPool::resize(int threads) {
    stop();
    for (int k = 1; k < threads; ++k) m_workers.emplace_back([this, k] { work(k); });
    std::unique_lock<std::mutex> lock(m_mutex);
    m_finished.wait(lock, [&] { return m_started == m_workers.size(); });
}

// Поток ждёт нового круга заданий и входит в него, только если круг ещё открыт.
void WorkerPool::work(int index) {
    StepMemory::serve();
    {
        const std::lock_guard<std::mutex> lock(m_mutex);
        ++m_started;
    }
    m_finished.notify_one();
    size_t seen = 0;
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_wake.wait(lock, [&] { return m_stopping || m_round != seen; });
            if (m_stopping) return;
            seen = m_round;
            if (!m_open) continue;
            if (!m_workerJob) ++m_busy;
        }
        if (m_workerJob)
            (*m_workerJob)(index, threads());
        else
            drain();
        const std::lock_guard<std::mutex> lock(m_mutex);
        if (--m_busy == 0) m_finished.notify_one();
    }
}

void WorkerPool::drain() {
    for (size_t i = m_next.fetch_add(1); i < m_count; i = m_next.fetch_add(1)) (*m_job)(i);
}

// Будится не больше потоков, чем заданий сверх одного: одно берёт вызывающий.
void WorkerPool::run(size_t count, const std::function<void(size_t)>& job) {
    if (m_workers.empty() || count < 2) {
        for (size_t i = 0; i < count; ++i) job(i);
        return;
    }
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        // Другой мир ещё пользуется счётчиком и m_job. При вложенной
        // выдаче ждать нельзя — вызывающий может сам выполнять это задание.
        if (m_job || m_workerJob) {
            lock.unlock();
            for (size_t i = 0; i < count; ++i) job(i);
            return;
        }
        m_job = &job;
        m_count = count;
        m_next = 0;
        m_open = true;
        ++m_round;
    }
    if (count > m_workers.size())
        m_wake.notify_all();
    else
        for (size_t k = 1; k < count; ++k) m_wake.notify_one();
    drain();
    std::unique_lock<std::mutex> lock(m_mutex);
    m_open = false;
    m_finished.wait(lock, [&] { return m_busy == 0; });
    m_job = nullptr;
}

void WorkerPool::runWorkers(const WorkerJob& job) {
    if (m_workers.empty()) return job(0, 1);
    std::unique_lock<std::mutex> lock(m_mutex);
    if (m_job || m_workerJob) {
        lock.unlock();
        return job(0, 1);
    }
    // Номера выдаются один раз при старте потока. Учитываем даже тех,
    // кто проснётся уже после последней стадии ведущего.
    m_workerJob = &job;
    m_busy = m_workers.size();
    m_open = true;
    ++m_round;
    lock.unlock();
    m_wake.notify_all();
    std::exception_ptr failure;
    try {
        job(0, threads());
    } catch (...) {
        failure = std::current_exception();
    }
    lock.lock();
    m_finished.wait(lock, [&] { return m_busy == 0; });
    m_open = false;
    m_workerJob = nullptr;
    if (failure) std::rethrow_exception(failure);
}

} // namespace kp
