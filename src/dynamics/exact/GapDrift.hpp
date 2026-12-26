#pragma once
// Ускорение зазора пары по измерению: силы прошлого прохода приводят тела в конец отрезка, GJK
// меряет там настоящий зазор, и всё, чего силы не видят, — кривизна поверхностей и повороты —
// уходит в поправку строки. Приём SHAKE (ExactStep::shakeBonds), перенесённый на контакт:
// формул кривизны для каждой пары форм не нужно.

#include "ContactRows.hpp"

#include <limits>
#include <vector>

namespace kp {

// Меняет ли зазор пары кривизна её поверхностей. У двух многогранников её нет: вершину на грани
// точно ведёт geometricAcceleration, а ближайшая точка GJK скачет вдоль параллельных рёбер.
bool hasCurvedGap(const ContactPair& pair, const std::vector<Body>& bodies);

// Наибольший уход зазора, м, и доля, на которую изменилось плечо опоры
struct MissedGap {
    Real gap = 0, lever = 0;
};

// Меняет Row::drift и Pair::drift пар, что держатся на одной точке; middle — тела в начале
// отрезка h с импульсами середины, end — в его конце, куда их привели силы forces.
MissedGap measureDrift(ContactRows& rows, const std::vector<Body>& middle, const std::vector<Body>& end,
                       const ContactForces& forces, Real h);

// Подбор сил опоры на одном отрезке: проход за проходом, пока измеренный зазор не перестанет уходить.
class GapFit {
public:
    // TooLong — подбор не сходится или точка опоры ушла: отрезок надо укоротить
    enum class Verdict { Again, Found, TooLong };
    Verdict judge(MissedGap now);

private:
    int m_passes = 0;
    Real m_missed = std::numeric_limits<Real>::infinity(); // уход зазора на прошлом проходе, м
};

} // namespace kp
