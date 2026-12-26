#pragma once
// Пары тел, которые касаются или могут коснуться за шаг, и точки контакта между ними.

#include "body/Body.hpp"
#include "collision/narrowphase/ContactManifold.hpp"
#include "collision/narrowphase/ContactMargin.hpp"

#include <optional>
#include <vector>

namespace kp {

// Допуск перекрытия: на сколько телам разрешено войти друг в друга.
//
// Пока перекрытие мельче, шаг идёт дальше. С половины допуска тела раздвигаются в начале следующего отрезка: их позы
// сдвигаются и поворачиваются, а скорости не меняются (OverlapSeparation). Отрезок обрывается, только когда перекрытие
// дошло бы до самого допуска (EventSearch.cpp, crossingStart).
//
// Величина — выбор между двумя бедами. Мельче — шаг дробится чаще и там, где контакт не видит места сближения, может не
// кончиться. Крупнее — раздвигание добавляет телам больше энергии. 10 мкм в десять раз меньше полосы касания и в
// пятьсот раз меньше допуска Box3D (5 мм).
constexpr Real kOverlap = Real(1e-5); // м

struct ContactPair {
    int a = 0, b = 0;         // номера тел; нормаль многообразия направлена от a к b
    int partA = 0, partB = 0; // номера частей этих тел (Body::part); у простого тела часть одна
    Real distance = 0;        // между поверхностями в начале шага
    Real reach = 0;           // насколько тела могут сблизиться за шаг: граница скорости сближения × время
    ContactManifold manifold; // пусто, если тела дальше запаса

    bool inContact() const { return distance <= kContactDistance; }
};

// Доказательство, что пара далёкая (examinePairWithin): расстояние между формами не меньше distance. axis — опорная ось
// спуска GJK, по которой это доказано, в осях A (ClosestPoints::axis); ноль — границу дал расчёт расстояния.
struct FarBound {
    Real distance = 0;
    Vector3 axis;
};

// Верхняя граница скорости любой точки тела, пока его импульсы прежние, — как бы оно ни повернулось.
//
// По ней поиск времени удара решает, насколько далеко можно шагнуть и не пропустить столкновение. Завышенная граница
// делает шаги мелкими, заниженная пропустила бы удар. Поэтому она строгая и учитывает форму тела по главным осям.
Real maxPointSpeed(const Body& body);
// Сколько скорости сила и момент (Body::force, torque) добавят точке тела за время h, не больше:
//   |F| h / m + |τ| h · (наибольший I⁻¹) · R,   R — охватывающий радиус.
// Прибавляется к maxPointSpeed там, где считается путь тела за шаг: иначе поиск не заметил бы пару, до которой тело
// долетит, разогнанное силой.
Real forcedSpeedGain(const Body& body, Real h);

// На сколько тела вошли друг в друга; ноль и меньше — не вошли.
//
// Откуда берётся глубина:
//   — у двух многогранников — из разделяющей оси;
//   — у скруглённых форм — из расстояния между ядрами, пока сами ядра разделены, а у двух точечных ядер всегда;
//   — у многогранника и круглой формы с перекрытыми ядрами — из контакта по грани многогранника;
//   — у двух круглых форм с перекрытыми ядрами её взять неоткуда, и они считаются вошедшими на радиус.
//
// Глубина обязана расти от нуля непрерывно. Если бы касание сразу означало заметное перекрытие, шаг подбирался бы к его
// моменту без конца.
Real overlapDepth(const Body& a, const Body& b);

// Расстояние между телами со знаком (отрицательное — глубина перекрытия) и направление от a к b,
// вдоль которого оно измерено. Глубина — та же, что у overlapDepth.
struct Separation {
    Real distance = 0;
    Vector3 normal;
};
Separation separationOf(const Body& a, const Body& b);

// Зазор между телами вдоль единичного направления n (от a к b): на сколько их можно сдвинуть навстречу вдоль n до
// касания. Отрицательный — на сколько они перекрыты вдоль n.
//
// Это расстояние между двумя опорными плоскостями с нормалью n: хватает одной опорной точки каждого тела. Зазор вдоль
// любого направления не больше расстояния со знаком, поэтому он — надёжная нижняя граница.
Real gapAlong(const Body& a, const Body& b, Vector3 n);

// Пара выпуклых тел (или частей составных тел), если за время h они могут сблизиться до касания:
// проверка по охватывающим шарам, затем точное расстояние и точки контакта. Номера тел и частей
// вписывает вызывающий.
std::optional<ContactPair> examinePair(const Body& a, const Body& b, Vector3 gravity, Real h,
                                       Real boundary = kOnBoundary);
// Путь сближения пары за время h при наибольших скоростях точек тел speedA и speedB (maxPointSpeed):
// (speedA + speedB + g h) h — за время h сила тяжести добавляет к скорости не больше g h.
inline Real approachReach(Real speedA, Real speedB, Vector3 gravity, Real h) {
    return (speedA + speedB + gravity.length() * h) * h;
}
// То же, что examinePair, когда путь сближения reach уже посчитан: поиск пар считает наибольшую скорость точки раз на
// тело, а не на каждую его пару.
//
// separated — сюда пишется доказательство, если пара отвергнута как далёкая; иначе не меняется.
//
// band — полоса точек контакта, м. Пара в пределах пути reach остаётся в ответе, но точки площадки берутся только не
// дальше kContactDistance + min(reach, band). У пары за полосой площадка пуста, а distance — расстояние для
// перепроверки (MissedContacts). Ноль — полоса равна пути.
std::optional<ContactPair> examinePairWithin(const Body& a, const Body& b, Real reach, Real boundary = kOnBoundary,
                                             FarBound* separated = nullptr, Real band = 0);
// При положительном witnessTime (с) раздельные формы получают строку ближайших
// точек, если они могут достичь опорной плоскости к следующему обновлению.
std::optional<ContactPair> examinePairWithin(const Body& a, const Body& b, Real reach, Real boundary,
                                             FarBound* separated, Real band, Real witnessTime);
struct SeparatingAxisCache;
struct SimplexCache;
// Для шага с постоянной ценой кадра. У двух острых оболочек distance — неотрицательная часть зазора
// по оси площадки (м). Для евклидова расстояния нужен closestPoints.
std::optional<ContactPair> examineIncidentPair(const Body& a, const Body& b, Real reach, Real boundary,
                                               FarBound* separated, Real band, SeparatingAxisCache* axis = nullptr,
                                               SimplexCache* simplex = nullptr, const PairMotion* motion = nullptr);
// Зазор между охватывающими шарами форм — нижняя граница расстояния между формами. Формы обязаны быть.
Real sphereGap(const Body& a, const Body& b);
// Первый отсев examinePairWithin: охватывающие шары форм дальше
// запаса reach + kContactDistance. Формы обязаны быть.
bool spheresApart(const Body& a, const Body& b, Real reach);
// То же для простых тел i и j.
std::optional<ContactPair> examinePair(const std::vector<Body>& bodies, int i, int j, Vector3 gravity, Real h,
                                       Real boundary = kOnBoundary);

} // namespace kp
