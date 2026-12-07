#include "CubeSleep.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace kp::gpu {

// Опорной позы покоя у тела ещё нет: она дальше любой сцены, м, — первый же счёт покоя ставит её на место тела.
constexpr float kNowhere = 1e18f;

CubeSleep::CubeSleep(const Device& device, int dynamic, float speed, float time, int depth)
    : device_(device), count_(device.function("cubeRest")), mark_(device.function("cubeSleepMark")), spread_(device.function("cubeWakeSpread")),
      sleep_(device.function("cubeSleep")), rest_(device, size_t(dynamic)), fromPosition_(device, 3 * size_t(dynamic)), fromOrientation_(device, 4 * size_t(dynamic)),
      calm_(device, size_t(dynamic)), asleep_(device, size_t(dynamic)), marks_(device, size_t(dynamic)), level_(device, size_t(dynamic)), loaded_(device, size_t(dynamic)), held_(device, size_t(dynamic)),
      dynamic_(dynamic), depth_(depth), speed_(speed), time_(time) {
    rest_.upload(std::vector<float>(size_t(dynamic), 0.0f)), calm_.upload(std::vector<float>(size_t(dynamic), 0.0f));
    fromPosition_.upload(std::vector<float>(3 * size_t(dynamic), kNowhere)), fromOrientation_.upload(std::vector<float>(4 * size_t(dynamic), 0.0f));
    for (DeviceArray<int>* zeros : {&asleep_, &marks_, &level_, &loaded_, &held_}) zeros->upload(std::vector<int>(size_t(dynamic), 0));
}

namespace {

// SleepRule ядер.
struct Rule {
    float speed, time, dt;
    int depth;
};

} // namespace

void CubeSleep::decide(void* rigid, void* parent, void* touched, void* islandOf, void* colored, int active) {
    Rule rule{speed_, time_, 0, depth_};
    void* mark[] = {rigid, &rule, parent, marks_.argument(), level_.argument()};
    device_.launch(mark_, dynamic_, mark);
    for (int layer = 1; layer <= depth_; ++layer) {
        void* spread[] = {colored, &active, &dynamic_, &layer, level_.argument()};
        device_.launch(spread_, active, spread);
    }
    void* sleep[] = {rigid, &rule, parent, touched, marks_.argument(), level_.argument(), calm_.argument(), loaded_.argument(), held_.argument(), islandOf};
    device_.launch(sleep_, dynamic_, sleep), decided_ = true;
}

void CubeSleep::count(void* rigid, float dt) {
    Rule rule{speed_, time_, dt, depth_};
    void* arguments[] = {rigid, &rule, fromPosition_.argument(), fromOrientation_.argument(), calm_.argument(), marks_.argument()};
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
