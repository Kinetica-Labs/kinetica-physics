#include "Check.h"
#include <dynamics/time_stepping/IslandNormals.h>
#include <joints/TetherJoint.h>
#include <tuple>
#ifdef __SSE2__
#include <xmmintrin.h>
#endif

namespace {
using namespace kp;
constexpr Real h = Real(1) / 480;

// Неподвижный пол, тела по 1 кг. Пружины включены принудительно даже на одной паре.
struct Floor {
    std::vector<Body> bodies;
    StepArray<SolverBody> states;
    StepArray<SoftContact> contacts;
    IslandNormals solver;

    // directRows — предел точек островка, решаемого напрямую; ноль — всё на пружинах.
    explicit Floor(int count, int directRows = 0) : bodies(count + 1), states(count + 1), solver(directRows, 0, 0) {
        for (int i = 1; i <= count; ++i) {
            bodies[i].mass.inverseMass = states[i].inverseMass = 1;
            states[i].inverseInertia = Matrix3x3::diagonal({1, 1, 1});
        }
        for (auto& b : bodies) b.friction = Real(0.5);
    }

    void add(int a, int b, int points, Real load = 0) {
        ContactPair pair;
        pair.a = a, pair.b = b;
        pair.manifold.normal = {0, 1, 0};
        for (int i = 0; i < points; ++i) {
            const Vector3 p = points == 1 ? Vector3{} : Vector3{i & 1 ? 1.0 : -1.0, 0, i & 2 ? 1.0 : -1.0};
            pair.manifold.add({p, p, 0, unsigned(i)});
        }
        ContactForces::Entry old{{a, b, 0, 0, 0}, {load/h, {}, 0}};
        contacts.emplace_back(pair, bodies, states, Softness::rigid(), Span<ContactForces::Entry>{&old, 1}, h, false, false);
    }

    // Группу для проверки ядер задаём явно: пары через один неподвижный пол
    // в мире были бы отдельными островами.
    void prepare() {
        SpringContacts::Islands groups(1);
        for (size_t k = 0; k < contacts.size(); ++k) groups[0].push_back(k);
        solver.springs.build(contacts, bodies, groups);
        CHECK(solver.springs.size() == contacts.size(), "ожидался проход пружин");
    }

    void solve() {
        prepare();
        auto& rows = solver.springs;
        rows.warmStart(contacts, states);
        rows.solveNormals(contacts, states, true, h, 3, nullptr);
        rows.solveNormals(contacts, states, false, h, 3, nullptr);
        rows.solveFriction(contacts, states, h);
    }
};

// Тело с сочленением: опора, которая держит его или выталкивает не быстрее pushSpeed, остаётся; та, что бросает его на 100 м/с,
// снимается вся. Без сочленения бросок остаётся решателю нормалей.
void staleWarmStart() {
    constexpr Real pushSpeed = 3, fall = Real(9.81) * h;
    for (const auto& [tethered, load, kept] : {std::tuple<bool, Real, bool>{true, fall, true}, {true, fall + pushSpeed, true}, {true, 100, false}, {false, 100, true}}) {
        Floor f(1, 512);
        JointSet joints;
        if (tethered) joints.add(TetherJoint(0, f.bodies[0], 1, f.bodies[1], {}, {}, 1, 1));
        f.states[1].v = {0, -fall, 0};
        f.add(0, 1, 1, load);
        f.solver.warmStart(f.contacts, f.bodies, f.states, joints, pushSpeed);
        CHECK_NEAR(f.contacts[0].normalRow(0).impulse, kept ? load : 0, 1e-12);
        CHECK_NEAR(f.states[1].v.y, kept ? load - fall : -fall, 1e-12);
    }
}

// Удар через центр без отскока. За 1 м/с сближения нужна 1 Н·с, трение снимет до 0,5 м/с.
// Разлетающаяся пара должна снять прежние 0,25 Н·с без трения. Девятая пара проверяет остаток.
void impactAndSlip() {
    Floor f(9);
    for (int i = 1; i <= 9; ++i) {
        f.states[i].v = {Real(i)/8, i == 2 ? 1.0 : -1.0, 0};
        f.add(0, i, 1, Real(0.25));
    }
#ifdef __SSE2__
    const unsigned before = _mm_getcsr();
#endif
    f.solve();
#ifdef __SSE2__
    CHECK((_mm_getcsr() & 0xffc0) == (before & 0xffc0), "режим округления, FTZ или DAZ остался у вызывающего");
#endif
    for (int i = 1; i <= 9; ++i) {
        CHECK_NEAR(f.states[i].v.y, i == 2 ? 1 : 0, 1e-6);
        CHECK_NEAR(f.states[i].v.x, i == 2 ? Real(i)/8 : std::max(Real(0), Real(i)/8 - Real(0.5)), 1e-6);
        CHECK_NEAR(f.contacts[i-1].normalRow(0).impulse, i == 2 ? 0 : 1, 1e-6);
    }
}

// Четыре точки квадратной опоры дают зависимые строки. У сравниваемых пар совпадают
// начальные условия, одна решается в пачке, другая отдельно. Разворот меняет активный набор.
void squareAndTail() {
    for (int points = 2; points <= 4; ++points) {
        Floor f(9);
        for (int i = 1; i <= 9; ++i) {
            f.states[i].v = {Real(0.6), -1, 0};
            f.states[i].w = {Real((i-1)%8)/3, Real(0.3), -Real((i-1)%8)/5};
            f.add(0, i, points);
        }
        f.states[9] = f.states[7];
        f.solve();
        CHECK_NEAR((f.states[9].v - f.states[7].v).length(), 0, 0);
        CHECK_NEAR((f.states[9].w - f.states[7].w).length(), 0, 0);
        for (int k = 0; k < points; ++k) {
            CHECK_NEAR(f.contacts[6].normalRow(k).impulse, f.contacts[8].normalRow(k).impulse, 0);
            CHECK(f.contacts[6].normalRow(k).impulse >= 0, "отрицательная реакция");
        }
    }
}

// K · 1 = 4 · 1, Kᵢᵢ = 3. Проксимальная добавка 0,3 · 3, так что
// (K + 0,9 E) λ = 1 при λᵢ = 1 / 4,9 Н·с для каждой точки. Момент равен нулю.
void symmetricLoad() {
    Floor f(9);
    for (int i = 1; i <= 9; ++i) {
        f.states[i].v.y = -1;
        f.add(0, i, 4);
    }
    f.prepare();
    f.solver.springs.solveNormals(f.contacts, f.states, true, h, 3, nullptr);
    for (int i = 1; i <= 9; ++i) {
        for (int k = 0; k < 4; ++k) CHECK_NEAR(f.contacts[i-1].normalRow(k).impulse, 1 / Real(4.9), 2e-6);
        CHECK_NEAR(f.states[i].w.length(), 0, 2e-6);
    }
}

// При повторном решении только чётные тела отмечены движущимися. На остальных
// полосах сближение и сохранённая реакция должны остаться без изменений.
void partialRelaxation() {
    Floor f(9);
    StepArray<char> moving(10, 0);
    for (int i = 1; i <= 9; ++i) {
        f.states[i].v.y = -1;
        f.add(0, i, 1, Real(0.25));
        moving[i] = i % 2 == 0;
    }
    f.prepare();
    f.solver.springs.solveNormals(f.contacts, f.states, false, h, 3, &moving);
    for (int i = 1; i <= 9; ++i) {
        CHECK_NEAR(f.states[i].v.y, moving[i] ? 0 : -1, 0);
        CHECK_NEAR(f.contacts[i - 1].normalRow(0).impulse, moving[i] ? Real(1.25) : Real(0.25), 0);
    }
    f.solver.springs.build(f.contacts, f.bodies, {});
    CHECK(!f.solver.springs.holds(0) && f.solver.springs.size() == 0, "после перестройки остались старые полосы");
}

// Узкий остров из девяти последовательных контактов не даёт ни одной восьмёрки.
void narrowChain() {
    Floor f(9);
    for (int i = 1; i <= 9; ++i) f.add(i - 1, i, 1);
    f.solver.warmStart(f.contacts, f.bodies, f.states, {}, 3);
    CHECK(f.solver.springs.empty(), "цепочка перешла в Fast");
}

// Изменение системы отсчёта не меняет импульс. Сужение абсолютных скоростей
// в Fast до вычитания при 65536 м/с полностью теряло сближение 1 мм/с.
void movingSupport() {
    for (Real speed : {Real(1024), Real(65536)}) {
        Floor f(9);
        f.states[0].v.y = speed;
        for (int i = 1; i <= 9; ++i) {
            f.states[i].v.y = speed - Real(1e-3);
            f.add(0, i, 1);
        }
        f.prepare();
        f.solver.springs.solveNormals(f.contacts, f.states, false, h, 3, nullptr);
        for (int i = 1; i <= 9; ++i) {
            CHECK_NEAR(f.contacts[i - 1].normalRow(0).impulse, Real(1e-3), 1e-6);
            CHECK_NEAR(f.states[i].v.y, speed, 1e-6);
        }
        CHECK_NEAR(f.states[0].v.y, speed, 0);
    }
}

// A–B, B–C, A–D. Порядок контактов общего тела при неполной пачке должен сохраниться.
void forkOrder() {
    Floor f(12);
    f.states[1].v.y = 1;
    f.add(1, 2, 1), f.add(2, 3, 1);
    for (int i = 5; i <= 12; ++i) f.add(0, i, 1);
    f.add(1, 4, 1);
    f.prepare();
    f.solver.springs.solveNormals(f.contacts, f.states, true, h, 3, nullptr);
    for (int i = 1; i <= 4; ++i) CHECK_NEAR(f.states[i].v.y, Real(0.25), 0);
}
} // namespace

void springTests() {
    staleWarmStart();
    impactAndSlip();
    squareAndTail();
    symmetricLoad();
    partialRelaxation();
    narrowChain();
    movingSupport();
    forkOrder();
}
