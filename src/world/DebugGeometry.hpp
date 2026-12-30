#pragma once
// Отладочная геометрия: всё, что движок может показать о себе, он отдаёт точками и отрезками.
//
// Движок ничего не рисует сам и не знает, кто будет рисовать: браузер, OpenGL или печать в
// консоль. Так устроена отладка во всех больших движках — `b3DebugDraw` в Box3D, `btIDebugDraw`
// в Bullet, `DebugRenderer` в Jolt, `PxRenderBuffer` в PhysX. Здесь выбран вариант PhysX: не
// обратные вызовы, а готовый список, потому что список — это обычное возвращаемое значение.
//
// Отладка читает мир снаружи и ничего в нём не меняет: в коде физики нет ни одной её строки.

#include "collision/narrowphase/ClosestPoints.hpp"
#include "world/World.hpp"

#include <string>
#include <vector>

namespace kp {

class DynamicTree;
struct ContactManifold;

// Что означает точка или отрезок. Цвет выбирает тот, кто рисует.
enum class DebugKind {
    Shape,
    StaticShape,
    ContactPoint,
    AwaitedPoint, // тела ещё врозь: решатель взял точку заранее, чтобы встретить их в этом кадре
    ContactNormal,
    ClosestPoints,
    TreeNode
};

struct DebugPoint {
    Vector3 position; // мир
    DebugKind kind;
};
struct DebugLine {
    Vector3 from, to; // мир
    DebugKind kind;
};

struct DebugGeometry {
    std::vector<DebugPoint> points;
    std::vector<DebugLine> lines;
    Real normalLength = Real(0.1); // длина отрезка, которым показана нормаль контакта, м

    // Рёбра многогранника; шар и капсула — окружностями.
    DebugGeometry& add(const ConvexShape& shape, const Transform& pose, DebugKind kind = DebugKind::Shape);
    // Точки контакта на теле A и нормаль из каждой.
    DebugGeometry& add(const ContactManifold& manifold);
    // Те самые касания, которые решал последний шаг. Точки — по позам, где он их нашёл: в шаге Realtime это начало
    // кадра, и у быстрого тела они отстают от нарисованной формы на его путь за кадр. До первого шага касаний нет.
    void addContactMarkers(const World& world);
    // Ближайшие точки двух форм и отрезок между ними.
    DebugGeometry& add(const ClosestPoints& closest);
    // Бруски внутренних узлов дерева поиска пар.
    DebugGeometry& add(const DynamicTree& tree);
};

// Весь мир: формы всех тел и касания последнего шага; по желанию — узлы дерева поиска пар.
DebugGeometry debugGeometry(const World& world, bool withTree = false);
// Формы и сочленения в текущих позах. Просмотрщик отдельно добавляет на них контактные отметки.
DebugGeometry debugBodyGeometry(const World& world, bool withTree = false, bool withMoving = true);

// То же словами, для консоли: по строке на тело, на касание последнего шага и на сам шаг.
std::string debugText(const World& world);

} // namespace kp
