#pragma once
// Преобразование: где находится тело и как повёрнуто. Переводит точки и направления из осей
// тела в мир и обратно. Перемещения твёрдого тела образуют группу SE(3): parent * local — сначала local, потом
// parent (поза формы в мире = поза тела * поза формы в теле); тождество — identity(); обратное — inverse().

#include "math/Quaternion.hpp"

namespace kp {

struct Transform {
    Vector3 position;
    Quaternion orientation;

    Transform() = default;
    Transform(Vector3 position_, Quaternion orientation_) : position(position_), orientation(orientation_) {}

    // Матрица пользователя туда и обратно (UserMath).
    template<class Theirs, class = IfReadAs<Theirs, Transform>> Transform(const Theirs& pose)
        : Transform(UserMath<Theirs>::read(pose)) {}
    template<class Theirs, class = IfWrittenFrom<Theirs, Transform>> operator Theirs() const {
        return UserMath<Theirs>::write(*this);
    }

    // Перемещение, которое оставляет всё на месте.
    static Transform identity() { return {}; }
    // Обратное перемещение: переводит мир в оси тела, (*this) * inverse() = identity() с точностью округления.
    Transform inverse() const { return {orientation.rotateInverse(-position), orientation.inverse()}; }

    Vector3 point(Vector3 local) const { return position + orientation.rotate(local); }
    Vector3 direction(Vector3 local) const { return orientation.rotate(local); }
    Vector3 localDirection(Vector3 world) const { return orientation.rotateInverse(world); }
    Vector3 localPoint(Vector3 world) const { return orientation.rotateInverse(world - position); }
    // Преобразование `other` в осях этого. Положения вычитаются до поворота: разность близких
    // больших чисел точна, поэтому геометрия пары тел не теряет точность вдали от начала координат.
    Transform relative(const Transform& other) const {
        return {localDirection(other.position - position), orientation.conjugate() * other.orientation};
    }
};

// Составление перемещений: сначала local, потом parent.
inline Transform operator*(const Transform& parent, const Transform& local) {
    return {parent.position + parent.orientation.rotate(local.position), parent.orientation * local.orientation};
}
inline bool operator==(const Transform& a, const Transform& b) {
    return a.position == b.position && a.orientation == b.orientation;
}
inline bool operator!=(const Transform& a, const Transform& b) { return !(a == b); }

} // namespace kp
