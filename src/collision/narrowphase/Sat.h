#pragma once
// Теорема о разделяющей оси для двух выпуклых многогранников.
//
// Два выпуклых многогранника не пересекаются тогда и только тогда, когда их проекции на
// какую-то ось не перекрываются, и такую ось достаточно искать среди нормалей граней обоих
// тел и векторных произведений пар их рёбер. Перебор конечен, поэтому ответ точен: если
// разделяющей оси нет, находится ось наименьшего перекрытия — по ней тела нужно раздвинуть
// меньше всего.
//
// Пары рёбер отсеиваются по карте Гаусса: ось из пары рёбер имеет смысл, только если эти
// рёбра образуют грань разности Минковского. Gregorius, «The Separating Axis Test between
// ConvexShape Polyhedra», Game Developers Conference, 2013.

#include "TransformedHull.h"
#include <math/Transform.h>

namespace kp {

struct SeparatingAxisCache;

// SeparatingAxis и запас kFacePreference — в SeparatingAxis.h: их делят CPU и видеокарта.

SeparatingAxis findSeparatingAxis(const ConvexHull& a, const Transform& poseA, const ConvexHull& b,
                                  const Transform& poseB, Real preference = kFacePreference);
// То же для оболочек, уже переведённых в общие оси; ось — в этих же осях. Отсечение граней строит
// оболочки один раз на пару и пользуется ими и здесь, и дальше.
SeparatingAxis findSeparatingAxis(const TransformedHull& A, const TransformedHull& B,
                                  Real preference = kFacePreference);
// Любая разделяющая ось за пределами margin исключает контакт, включая внутренний стык частей. При
// успехе response содержит геометрически предпочтительную ось для построения площадки. faceAxis
// (если задан) — лучшая ось среди нормалей граней: её же ищет clip::settleAxis, когда победила
// пара рёбер, и повторять перебор граней ему незачем. distance — верхняя граница зазора любой оси,
// если известна: расстояние между телами, у вошедших друг в друга — ноль (sat::scanAxes: пока ось
// пары рёбер не может победить ось граней, рёбра не перебираются).
bool findContactAxis(const TransformedHull& A, const TransformedHull& B, Real margin, Real preference,
                     SeparatingAxis& response, SeparatingAxis* faceAxis = nullptr,
                     Real distance = std::numeric_limits<Real>::infinity());
// Лучшая ось только среди нормалей граней. Нужна контакту почти параллельных граней: точная ось
// там — пара рёбер, но касаются тела всей площадкой (HullClip.h, clip::settleAxis).
SeparatingAxis findFaceAxis(const TransformedHull& A, const TransformedHull& B, Real preference = kFacePreference);

// Есть ли ось рёбер с зазором больше floor (м). При успехе возвращается EdgePair.
// При зазоре дальше margin любой такой оси достаточно для исключения пары. prior
// — пара рёбер прошлого кадра: перебор начинается с неё, и отсев оставляет
// только рёбра, способные её превзойти; ответ тот же, что без неё.
SeparatingAxis findEdgeAbove(const TransformedHull& A, const TransformedHull& B, SeparatingAxis face, Real floor,
                             Real margin, const SeparatingAxisCache* prior = nullptr);

// Ось наружной грани (ConvexHull::outerFace), если она есть у одного из тел: зазор — от плоскости
// этой грани до самой глубокой вершины другого тела. Тела даны в общих осях; false — наружной
// грани нет ни у одного.
bool outerFaceAxis(const TransformedHull& A, const TransformedHull& B, SeparatingAxis& axis);

} // namespace kp
