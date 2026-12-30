// Ответ не зависит от числа потоков, а память шага возвращается вовремя.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "memory/StepMemory.hpp"
#include "threads/WorkerPool.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <thread>
#include <vector>

namespace {
using namespace kp;
using namespace kp::test;

// Память шага возвращается потоку в конце его шага, даже когда в это время шагает другой поток:
// иначе программа с несколькими мирами в потоках не возвращает её никогда (таблица случаев,
// 12 миров в 12 потоках, занимала 13 ГБ и была убита системой).
void stepMemoryReturnsPerThread() {
    std::atomic<bool> opened{false}, release{false};
    std::thread other([&] {
        const StepMemory longStep;
        opened = true;
        while (!release) std::this_thread::yield();
    });
    while (!opened) std::this_thread::yield();
    {
        const StepMemory mine;
        const StepArray<int> work(1000);
        CHECK(StepMemory::held() >= 1000 * sizeof(int), "внутри шага занято %zu байт", StepMemory::held());
    }
    CHECK(StepMemory::held() == 0, "после шага занято %zu байт", StepMemory::held());
    release = true;
    other.join();
}

// Часть запаса возвращается раньше конца шага: рабочие массивы одного решения системы отдаются
// сразу, иначе шаг с сотнями тысяч решений держит память каждого (рывок за куб пирамиды в точном
// шаге занимал 2,7 ГБ за две минуты). Массив, созданный до отметки, остаётся цел.
void stepMemoryScopeReturnsEarly() {
    const StepMemory step;
    StepArray<int> kept(100, 7);
    const size_t before = StepMemory::held();
    for (int round = 0; round < 1000; ++round) {
        const StepMemory::Scope scope;
        const StepArray<double> work(10000, 1.0);
        CHECK(StepMemory::held() > before, "внутри отметки занято %zu байт, до неё %zu", StepMemory::held(), before);
    }
    CHECK(StepMemory::held() == before, "после тысячи отметок занято %zu байт, до них %zu", StepMemory::held(), before);
    CHECK(kept.front() == 7 && kept.back() == 7, "массив до отметки: %d … %d", kept.front(), kept.back());
}

// Мир живёт в коротком потоке: поток сделал три шага и закрылся. У g++ на Windows выход потока, в котором есть
// thread_local std::vector, портит кучу, и программа падает — поэтому рабочие массивы решателя берутся из памяти шага.
void shortThreadsKeepHeap() {
    std::atomic<int> bodies{0};
    for (int round = 0; round < 40; ++round) {
        std::vector<std::thread> threads;
        for (int k = 0; k < 8; ++k)
            threads.emplace_back([&] {
                World world;
                world.addBody(slab());
                for (int i = 0; i < 3; ++i) world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, Real(0.5 + i), 0}));
                run(world, 3);
                bodies += int(world.bodies().size());
            });
        for (std::thread& thread : threads) thread.join();
    }
    CHECK(bodies == 40 * 8 * 4, "тел во всех мирах %d", bodies.load());
}

// Основной шаг считает проходы решателя всеми потоками. Пирамида
// из 385 кубов даёт около 1 900 контактов — достаточно, чтобы потоки включились; куб, брошенный ей в бок,
// даёт удары и контакты, найденные посреди шага. Ответ обязан совпасть с одним потоком бит в бит.
void threadsKeepAnswer() {
    const auto stateWith = [](int threads) {
        WorkerPool::shared().resize(threads);
        World world = worldOf(StepMethod::Realtime);
        std::vector<BodyId> ids{world.addBody(slab())};
        const int side = 10;
        const Real edge = 0.4;
        for (int level = 0; level < side; ++level)
            for (int i = 0; i < side - level; ++i)
                for (int k = 0; k < side - level; ++k)
                    ids.push_back(
                        world.addBody(Body::box({edge / 2, edge / 2, edge / 2}, 1000,
                                                {edge * (i - (side - level - 1) / Real(2)), edge / 2 + edge * level,
                                                 edge * (k - (side - level - 1) / Real(2))})));
        Body thrown = Body::box({0.3, 0.3, 0.3}, 4000, {-3.5, 1.2, 0.1});
        thrown.linearMomentum = (1 / thrown.mass.inverseMass) * Vector3{6, 0, 0};
        ids.push_back(world.addBody(thrown));
        run(world, 30);
        std::vector<Real> state;
        for (BodyId id : ids) {
            const Body& body = world.body(id);
            for (Real value :
                 {body.position.x, body.position.y, body.position.z, body.orientation.w, body.orientation.x,
                  body.orientation.y, body.orientation.z, body.linearMomentum.x, body.linearMomentum.y,
                  body.linearMomentum.z, body.angularMomentum.x, body.angularMomentum.y, body.angularMomentum.z})
                state.push_back(value);
        }
        return state;
    };
    const int before = WorkerPool::shared().threads();
    const std::vector<Real> one = stateWith(1), many = stateWith(4);
    WorkerPool::shared().resize(before);
    size_t differing = 0;
    for (size_t k = 0; k < one.size(); ++k) differing += std::memcmp(&one[k], &many[k], sizeof(Real)) != 0;
    CHECK(differing == 0, "при четырёх потоках расходятся %zu чисел состояния из %zu", differing, one.size());
}

// Пул останавливают сразу после создания (так делает resize в начале программы): одни потоки ещё стартуют, другие уже
// выходят. У g++ MinGW 16.2 объект потока с деструктором (запас StepMemory) при этом портился, и процесс падал с
// ошибкой кучи.
void poolStopsRightAfterStart() {
    for (int round = 0; round < 50; ++round) WorkerPool(20).resize(1);
    WorkerPool pool(4);
    std::vector<int> done(100, 0);
    pool.run(done.size(), [&](size_t i) { done[i] = 1; });
    CHECK(std::count(done.begin(), done.end(), 1) == 100, "после 50 остановок пул выполнил %d заданий из 100",
          int(std::count(done.begin(), done.end(), 1)));
}

} // namespace

void threadsAndMemoryTests() {
    threadsKeepAnswer();
    stepMemoryScopeReturnsEarly();
    shortThreadsKeepHeap();
    stepMemoryReturnsPerThread();
    poolStopsRightAfterStart();
}
