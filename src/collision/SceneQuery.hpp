#pragma once
// Вопросы к миру, на которые отвечает геометрия. Луч: первое тело на его пути — тело под курсором, расстояние до
// стены, видимость. Проезд формы: докуда она доедет, не поворачиваясь, — пройдёт ли здесь ящик. Перекрытие: какие тела
// стоят в этой области. Каждый вопрос перебирает тела по охватывающим шарам: его цена растёт с их числом.

#include "body/Body.hpp"
#include "math/Ray.hpp"

#include <vector>

namespace kp {

struct CastHit {
    int body = -1; // номер тела; −1 — на пути никого
    int part = 0;  // номер части (Body::part)
    Real distance = 0;
    Vector3 point, normal; // точка входа (у проезда — касания) и нормаль поверхности в ней, мир
    explicit operator bool() const { return body >= 0; }
};

// excluded во всех трёх: пропустить это тело и те, которых оно не касается (Body::filter), — датчик видит то, на что
// наткнулось бы его тело.

// Ближайшее к началу луча пересечение с поверхностями тел. Начало луча внутри тела — попадание
// на нулевом расстоянии.
CastHit castRay(const std::vector<Body>& bodies, const Ray& ray, const Body* excluded = nullptr);
// Начало осей формы едет по лучу path, поворот orientation не меняется. CastHit::distance — путь до касания; ноль —
// форма касается тела уже в начале.
CastHit castShape(const std::vector<Body>& bodies, const ConvexShape& shape, Quaternion orientation, const Ray& path,
                  const Body* excluded = nullptr);
// Номера тел, которых касается форма в позе pose, по возрастанию.
std::vector<int> overlapShape(const std::vector<Body>& bodies, const ConvexShape& shape, const Transform& pose,
                              const Body* excluded = nullptr);

} // namespace kp
