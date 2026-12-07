#include "CubeSleep.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace kp::gpu {

// Опорной позы покоя у тела ещё нет: она дальше любой сцены, м, — первый же счёт покоя ставит её на место тела.
constexpr float kNowhere = 1e18f;

CubeSleep::CubeSleep(const Device& device, int dynamic, float speed, float time)
    : device_(device), count_(device.function("cubeRest")), mark_(device.function("cubeSleepMark")), sleep_(device.function("cubeSleep")),
      rest_(device, size_t(dynamic)), fromPosition_(device, 3 * size_t(dynamic)), fromOrientation_(device, 4 * size_t(dynamic)), asleep_(device, size_t(dynamic)), marks_(device, size_t(dynamic)), dynamic_(dynamic), speed_(speed), time_(time) {
    rest_.upload(std::vector<float>(size_t(dynamic), 0.0f));
    fromPosition_.upload(std::vector<float>(3 * size_t(dynamic), kNowhere)), fromOrientation_.upload(std::vector<float>(4 * size_t(dynamic), 0.0f));
    asleep_.upload(std::vector<int>(size_t(dynamic), 0)), marks_.upload(std::vector<int>(size_t(dynamic), 0));
}

void CubeSleep::decide(void* rigid, void* parent, void* touched, void* islandOf) {
    void* mark[] = {rigid, &time_, parent, marks_.argument()};
    device_.launch(mark_, dynamic_, mark);
    void* sleep[] = {rigid, parent, touched, marks_.argument(), islandOf};
    device_.launch(sleep_, dynamic_, sleep), decided_ = true;
}

void CubeSleep::count(void* rigid, float dt) {
    const struct {
        float speed, time, dt;
    } rule{speed_, time_, dt}; // SleepRule ядра
    void* arguments[] = {rigid, const_cast<void*>(static_cast<const void*>(&rule)), fromPosition_.argument(), fromOrientation_.argument(), marks_.argument()};
    device_.launch(count_, dynamic_, arguments);
}

bool CubeSleep::wakeAll() {
    if (!std::exchange(decided_, false)) return false;
    asleep_.upload(std::vector<int>(size_t(dynamic_), 0));
    return true;
}

int CubeSleep::sleepers() const {
    std::vector<int> flags;
    asleep_.download(flags);
    return int(std::count_if(flags.begin(), flags.end(), [](int flag) { return flag != 0; }));
}

} // namespace kp::gpu
