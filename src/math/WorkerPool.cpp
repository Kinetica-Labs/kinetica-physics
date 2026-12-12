#include <math/WorkerPool.h>

#include <math/StepMemory.h>

#include <algorithm>
#include <exception>

namespace kp {

WorkerPool& WorkerPool::shared() {
    static WorkerPool pool(int(std::max(1u, std::thread::hardware_concurrency())));
    return pool;
}

WorkerPool::WorkerPool(int threads) { resize(threads); }

WorkerPool::~WorkerPool() { stop(); }

void WorkerPool::stop() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_all();
    for (std::thread& worker : workers_) worker.join();
    workers_.clear(), stopping_ = false, started_ = 0;
}

// Возвращается, когда каждый поток завёл свой запас памяти шага: остановка пула не должна застать поток на старте. У g++
// MinGW 16.2 объект потока с деструктором портился, если одни потоки стартовали, пока другие выходили, — программа, менявшая
// размер пула первым делом, падала с ошибкой кучи (проверка poolStopsRightAfterStart).
void WorkerPool::resize(int threads) {
    stop();
    for (int k = 1; k < threads; ++k) workers_.emplace_back([this,k] { work(k); });
    std::unique_lock<std::mutex> lock(mutex_);
    finished_.wait(lock, [&] { return started_ == workers_.size(); });
}

// Поток ждёт нового круга заданий и входит в него, только если круг ещё открыт.
void WorkerPool::work(int index) {
    StepMemory::serve();
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        ++started_;
    }
    finished_.notify_one();
    size_t seen = 0;
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return stopping_ || round_ != seen; });
            if (stopping_) return;
            seen = round_;
            if (!open_) continue;
            if (!workerJob_) ++busy_;
        }
        if (workerJob_) (*workerJob_)(index,threads());
        else drain();
        const std::lock_guard<std::mutex> lock(mutex_);
        if (--busy_ == 0) finished_.notify_one();
    }
}

void WorkerPool::drain() {
    for (size_t i = next_.fetch_add(1); i < count_; i = next_.fetch_add(1)) (*job_)(i);
}

// Будится не больше потоков, чем заданий сверх одного: одно берёт вызывающий.
void WorkerPool::run(size_t count, const std::function<void(size_t)>& job) {
    if (workers_.empty() || count < 2) {
        for (size_t i = 0; i < count; ++i) job(i);
        return;
    }
    {
        std::unique_lock<std::mutex> lock(mutex_);
        // Другой мир ещё пользуется счётчиком и job_. При вложенной
        // выдаче ждать нельзя — вызывающий может сам выполнять это задание.
        if (job_ || workerJob_) {
            lock.unlock();
            for (size_t i=0;i<count;++i) job(i);
            return;
        }
        job_ = &job, count_ = count, next_ = 0, open_ = true, ++round_;
    }
    if (count > workers_.size()) wake_.notify_all();
    else for (size_t k = 1; k < count; ++k) wake_.notify_one();
    drain();
    std::unique_lock<std::mutex> lock(mutex_);
    open_ = false;
    finished_.wait(lock, [&] { return busy_ == 0; });
    job_ = nullptr;
}

void WorkerPool::runWorkers(const WorkerJob& job) {
    if (workers_.empty()) return job(0,1);
    std::unique_lock<std::mutex> lock(mutex_);
    if (job_ || workerJob_) {
        lock.unlock();
        return job(0,1);
    }
    // Номера выдаются один раз при старте потока. Учитываем даже тех,
    // кто проснётся уже после последней стадии ведущего.
    workerJob_ = &job;
    busy_ = workers_.size();
    open_ = true;
    ++round_;
    lock.unlock();
    wake_.notify_all();
    std::exception_ptr failure;
    try { job(0,threads()); }
    catch (...) { failure = std::current_exception(); }
    lock.lock();
    finished_.wait(lock, [&] { return busy_ == 0; });
    open_ = false;
    workerJob_ = nullptr;
    if (failure) std::rethrow_exception(failure);
}

} // namespace kp
