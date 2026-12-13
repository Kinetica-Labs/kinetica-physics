#include "CubeSleep.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace kp::gpu {

// Опорной позы покоя у тела ещё нет: она дальше любой сцены, м, — первый же счёт покоя ставит её на место тела.
constexpr float kNowhere = 1e18f;

CubeSleep::CubeSleep(const Device& device, int dynamic, float speed, float time, int depth)
    : m_device(device), m_count(device.function("cubeRest")), m_mark(device.function("cubeSleepMark")), m_spread(device.function("cubeWakeSpread")),
      m_sleep(device.function("cubeSleep")), m_rest(device, size_t(dynamic)), m_fromPosition(device, 3 * size_t(dynamic)), m_fromOrientation(device, 4 * size_t(dynamic)),
      m_calm(device, size_t(dynamic)), m_asleep(device, size_t(dynamic)), m_marks(device, size_t(dynamic)), m_level(device, size_t(dynamic)), m_loaded(device, size_t(dynamic)), m_held(device, size_t(dynamic)),
      m_dynamic(dynamic), m_depth(depth), m_speed(speed), m_time(time) {
    m_rest.upload(std::vector<float>(size_t(dynamic), 0.0f)), m_calm.upload(std::vector<float>(size_t(dynamic), 0.0f));
    m_fromPosition.upload(std::vector<float>(3 * size_t(dynamic), kNowhere)), m_fromOrientation.upload(std::vector<float>(4 * size_t(dynamic), 0.0f));
    for (DeviceArray<int>* zeros : {&m_asleep, &m_marks, &m_level, &m_loaded, &m_held}) zeros->upload(std::vector<int>(size_t(dynamic), 0));
}

namespace {

// SleepRule ядер.
struct Rule {
    float speed, time, dt;
    int depth;
};

} // namespace

void CubeSleep::decide(void* rigid, void* parent, void* touched, void* islandOf, void* colored, int active) {
    Rule rule{m_speed, m_time, 0, m_depth};
    void* mark[] = {rigid, &rule, parent, m_marks.argument(), m_level.argument()};
    m_device.launch(m_mark, m_dynamic, mark);
    for (int layer = 1; layer <= m_depth; ++layer) {
        void* spread[] = {colored, &active, &m_dynamic, &layer, m_level.argument()};
        m_device.launch(m_spread, active, spread);
    }
    void* sleep[] = {rigid, &rule, parent, touched, m_marks.argument(), m_level.argument(), m_calm.argument(), m_loaded.argument(), m_held.argument(), islandOf};
    m_device.launch(m_sleep, m_dynamic, sleep), m_decided = true;
}

void CubeSleep::count(void* rigid, float dt) {
    Rule rule{m_speed, m_time, dt, m_depth};
    void* arguments[] = {rigid, &rule, m_fromPosition.argument(), m_fromOrientation.argument(), m_calm.argument(), m_marks.argument()};
    m_device.launch(m_count, m_dynamic, arguments);
}

bool CubeSleep::wakeAll() {
    if (!std::exchange(m_decided, false)) return false;
    m_asleep.upload(std::vector<int>(size_t(m_dynamic), 0));
    return true;
}

int CubeSleep::sleepers() const {
    std::vector<int> flags;
    m_asleep.download(flags);
    return int(std::count_if(flags.begin(), flags.end(), [](int flag) { return flag != 0; }));
}

} // namespace kp::gpu
