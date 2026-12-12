// Изолируем одну нормаль. К шарикам и опоре добавлен общий перенос U вдоль Y.
// Горизонтальные касания связывают остров, их начальная относительная скорость нулевая.
#include <dynamics/time_stepping/IslandNormals.h>
#include <math/WorkerPool.h>
#include <cstdio>

namespace {
using namespace kp;
constexpr int count = 264;
constexpr Real h = Real(1) / 480, closing = Real(1e-3);

void sample(Real speed, bool mixed) {
    std::vector<Body> bodies(count + 1);
    StepArray<SolverBody> states(count + 1);
    StepArray<SoftContact> contacts;
    const auto add = [&](int a, int b, Vector3 at, Vector3 n) {
        ContactPair pair;
        pair.a = a, pair.b = b, pair.manifold.normal = n;
        pair.manifold.add({at, at, 0, 0});
        contacts.emplace_back(pair, bodies, states, Softness::rigid(), Span<ContactForces::Entry>{}, h, false, false);
    };
    states[0].v.y = speed, bodies[0].drivenVelocity.y = speed;
    for (int i = 1; i <= count; ++i) {
        bodies[i].mass.inverseMass = states[i].inverseMass = 1;
        bodies[i].position = {Real(i), 0.5, 0};
        states[i].inverseInertia = Matrix3x3::diagonal({10, 10, 10});
        states[i].v.y = speed - closing;
        add(0, i, {Real(i), 0, 0}, {0, 1, 0});
    }
    for (int i = 1; i < count; ++i) add(i, i + 1, {Real(i) + Real(0.5), 0.5, 0}, {1, 0, 0});
    IslandNormals solver(512, 0, 0);
    if (mixed) solver.solve(contacts, bodies, states, false, h, 3);
    else for (auto& c : contacts) c.solveNormals(states, false, h, 3);
    Real error = 0;
    for (int i = 0; i < count; ++i) error = std::max(error, kp::abs(contacts[i].normalRow(0).impulse - closing));
    std::printf("%g %d %zu %.17g %.17g %.17g\n", speed, int(mixed), solver.springs.size(),
                contacts[0].normalRow(0).impulse, error, speed - states[1].v.y);
}
} // namespace

int main() {
    kp::WorkerPool::shared().resize(1);
    for (int u : {0, 1, 10, 100, 1024, 65536})
        for (bool mixed : {false, true}) sample(u, mixed);
}
