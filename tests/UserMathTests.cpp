// Программа со своей математикой: её типы сами переходят в наши и обратно (math/UserMath.hpp).

#include "Check.hpp"
#include "TestWorld.hpp"

#include <type_traits>

namespace {

struct GameVector {
    float x, y, z;
};
struct GameQuaternion { // w последним, как хранят многие библиотеки
    float x, y, z, w;
};
struct GameMatrix { // 4 × 4 по столбцам, как ждёт OpenGL
    float columns[4][4];
};

} // namespace

template<> struct kp::UserMath<GameVector> {
    static Vector3 read(const GameVector& v) { return {v.x, v.y, v.z}; }
    static GameVector write(const Vector3& v) { return {float(v.x), float(v.y), float(v.z)}; }
};

template<> struct kp::UserMath<GameQuaternion> {
    static Quaternion read(const GameQuaternion& q) { return Quaternion{q.w, q.x, q.y, q.z}.unit(); }
    static GameQuaternion write(const Quaternion& q) { return {float(q.x), float(q.y), float(q.z), float(q.w)}; }
};

template<> struct kp::UserMath<GameMatrix> { // только наружу: для отрисовки
    static GameMatrix write(const Transform& pose) {
        GameMatrix matrix{};
        for (int column = 0; column < 3; ++column) {
            const Vector3 axis = pose.direction({Real(column == 0), Real(column == 1), Real(column == 2)});
            for (int row = 0; row < 3; ++row) matrix.columns[column][row] = float(axis[row]);
        }
        for (int row = 0; row < 3; ++row) matrix.columns[3][row] = float(pose.position[row]);
        matrix.columns[3][3] = 1;
        return matrix;
    }
};

namespace {

using namespace kp;

// Лишних переводов нет: чужой тип подходит только туда, где он описан.
static_assert(std::is_convertible_v<GameVector, Vector3> && std::is_convertible_v<Vector3, GameVector>);
static_assert(!std::is_convertible_v<GameVector, Quaternion> && !std::is_convertible_v<Quaternion, GameVector>);
static_assert(!std::is_convertible_v<Quaternion, Vector3> && !std::is_convertible_v<Vector3, Quaternion>);
static_assert(std::is_convertible_v<Transform, GameMatrix> && !std::is_convertible_v<GameMatrix, Transform>);
static_assert(!std::is_convertible_v<Vector3, float> && !std::is_convertible_v<float, Vector3>);

// Для быстрых проходов вектор остался тремя числами подряд.
static_assert(sizeof(Vector3) == 3 * sizeof(Real) && std::is_trivially_copyable_v<Vector3>);
static_assert(sizeof(Quaternion) == 4 * sizeof(Real) && std::is_trivially_copyable_v<Quaternion>);

void ownTypesDriveTheWorld() {
    World world;
    world.gravity = GameVector{0, -10, 0};
    const BodyId ball = world.addBody(Body::sphere(0.5, 1000, GameVector{1, 2, 3}));
    applyForce(world.body(ball), GameVector{0, 0, 0}, GameVector{1, 2, 3});

    const GameVector start = world.body(ball).position;
    CHECK(start.x == 1 && start.y == 2 && start.z == 3, "положение (%g, %g, %g)", start.x, start.y, start.z);

    world.step(0.5);
    GameVector fallen;
    fallen = world.body(ball).position; // 2 − 10 · 0,5² / 2
    CHECK_NEAR(fallen.y, 0.75, 1e-6);
}

void quaternionKeepsItsOrder() {
    const float half = 0.70710678f;
    Body body = Body::box({1, 1, 1}, 1000);
    body.orientation = GameQuaternion{0, 0, half, half}; // четверть оборота вокруг z: x переходит в y
    const Vector3 turned = body.orientation.rotate({1, 0, 0});
    CHECK_NEAR(turned.y, 1, 1e-12);

    const GameQuaternion back = body.orientation;
    CHECK_NEAR(back.z, half, 1e-7);
    CHECK_NEAR(back.w, half, 1e-7);
}

void poseBecomesMatrix() {
    const Transform pose{{5, 6, 7}, Quaternion::between({1, 0, 0}, {0, 1, 0})};
    const GameMatrix matrix = pose;
    CHECK_NEAR(matrix.columns[0][1], 1, 1e-7); // ось x тела смотрит вдоль y
    CHECK_NEAR(matrix.columns[1][0], -1, 1e-7);
    for (int row = 0; row < 3; ++row) CHECK_NEAR(matrix.columns[3][row], 5 + row, 0);
}

// Поворот между векторами переводит один в другой и тогда, когда они смотрят навстречу.
void betweenTurnsOneIntoAnother() {
    const Vector3 directions[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, 0, -1}, {0.6, 0, 0.8}, {-0.6, 0, -0.8}};
    for (const Vector3 from : directions)
        for (const Vector3 to : directions)
            CHECK_NEAR((Quaternion::between(from, to).rotate(from) - to).length(), 0, 1e-15);
}

} // namespace

void userMathTests() {
    ownTypesDriveTheWorld();
    quaternionKeepsItsOrder();
    poseBecomesMatrix();
    betweenTurnsOneIntoAnother();
}
