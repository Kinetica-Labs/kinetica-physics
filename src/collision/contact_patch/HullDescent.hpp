#pragma once
// Ближайшие места оболочки и ядра круглого тела (шара, капсулы, цилиндра): спуск GJK в осях оболочки по разности
// «вершина оболочки минус точка ядра». Он начинается с симплекса прошлого кадра (SimplexCache): тела за кадр
// сдвигаются мало, и спуск кончается за один-два шага. Нужен, когда ближайшее место оболочки — ребро или вершина.

#include "HullRoundPair.hpp"
#include "collision/narrowphase/Gjk.hpp"

#include <algorithm>

namespace kp {

class HullDescent {
public:
    explicit HullDescent(const HullRoundPair& pair) : m_pair(pair), m_vertexCount(m_pair.hull.vertexCount) {}

    // Ложь — ядра вошли друг в друга. Дальше distanceLimit, м, расстояние не нужно.
    bool run(const Contact* previous, SimplexCache& cache, Real distanceLimit) {
        const auto support = [this](Vector3 direction) { return supportAlong(direction); };
        if (!previous || !recall(cache, directionToHull(*previous))) {
            m_simplex.vertex[0] = support(m_pair.roundCentre);
            m_simplex.weight[0] = 1;
            m_simplex.count = 1;
            m_nearest = m_simplex.vertex[0].w;
        }
        const Real tolerance = m_pair.core.coreRadius > 0 ? kCylinderTolerance : kDefaultTolerance;
        if (!gjk::descend(support, m_simplex, m_nearest, m_result, distanceLimit, tolerance)) {
            cache = {};
            return false;
        }
        remember(cache);
        return true;
    }

    bool isBeyondLimit() const { return m_result.beyond; } // ядра дальше distanceLimit
    Real distance() const { return m_result.distance; }
    Vector3 separationVector() const { return -m_nearest; } // от оболочки к круглому телу

    // Ближайшее место на оболочке, в её осях.
    Vector3 closestOnHull() const {
        Vector3 place;
        for (int i = 0; i < m_simplex.count; ++i) place += m_simplex.weight[i] * m_simplex.vertex[i].a;
        return place;
    }

private:
    // Доля квадрата расстояния, меньше которой спуск кончается (gjk::descend). На гладкой кромке цилиндра он
    // сходится медленно, и последние знаки стоят половины шагов. Нормаль неточна на корень доли, около 10⁻⁵.
    static constexpr Real kCylinderTolerance = Real(1e-10);
    static constexpr Real kDefaultTolerance = 64 * kEpsilon;

    const Vector3& vertex(int i) const { return m_pair.hull.vertices[i]; }

    // Точка ядра в осях оболочки: верхний или нижний конец оси, а у цилиндра ещё место кромки в стороне direction.
    // Составляющая вдоль оси вычитается дважды: после первого раза от округления остаётся шум, и точка кромки
    // выходила из плоскости торца.
    Vector3 corePoint(bool atTop, Vector3 direction) const {
        const Real halfLength = atTop ? m_pair.core.halfLength : -m_pair.core.halfLength;
        const Vector3 end = m_pair.roundCentre + halfLength * m_pair.roundAxis;
        if (m_pair.core.coreRadius == 0) return end;
        Vector3 radial = direction - direction.dot(m_pair.roundAxis) * m_pair.roundAxis;
        radial = radial - radial.dot(m_pair.roundAxis) * m_pair.roundAxis;
        const Real square = radial.lengthSquare();
        return square > kEpsilon * direction.lengthSquare() ? end + (m_pair.core.coreRadius / sqrt(square)) * radial
                                                            : end;
    }

    // Опорная точка разности «оболочка минус ядро» в направлении direction.
    gjk::Vertex supportAlong(Vector3 direction) const {
        int farthest = 0;
        Real farthestAlong = vertex(0).dot(direction);
        for (int i = 1; i < m_vertexCount; ++i)
            if (const Real along = vertex(i).dot(direction); along > farthestAlong) {
                farthest = i;
                farthestAlong = along;
            }
        const Vector3 onHull = vertex(farthest);
        const Vector3 onCore = corePoint(direction.dot(m_pair.roundAxis) < 0, -direction);
        return {onHull - onCore, onHull, onCore};
    }

    // От круглого тела к оболочке в прошлом кадре, в осях оболочки: вдоль него кромка цилиндра ближе всего.
    Vector3 directionToHull(const Contact& previous) const {
        return m_pair.toHullAxes((m_pair.hullIsB ? 1 : -1) * toReal(previous.normal));
    }

    // Строит симплекс по памяти прошлого кадра; ложь — памяти нет или она не годится.
    bool recall(const SimplexCache& cache, Vector3 towardHull) {
        int& count = m_simplex.count;
        for (count = 0; count < 3 && cache.a[count] < m_vertexCount; ++count) {
            const Vector3 onHull = vertex(cache.a[count]);
            const Vector3 onCore = corePoint(cache.b[count] != 0, towardHull);
            m_simplex.vertex[count] = {onHull - onCore, onHull, onCore};
        }
        if (count == 0) return false;
        gjk::solve(m_simplex);
        m_nearest = m_simplex.closest();
        m_simplex.reduce();
        return m_simplex.count > 0 && isFinite(m_nearest.x + m_nearest.y + m_nearest.z);
    }

    // Запоминает на следующий кадр номера вершин оболочки и концы оси ядра. Симплекс хранит места, а не номера,
    // поэтому номер вершины находится сравнением координат: они совпадают до бита.
    void remember(SimplexCache& cache) const {
        cache = {};
        for (int i = 0; i < std::min(m_simplex.count, 3); ++i) {
            const Vector3 onHull = m_simplex.vertex[i].a;
            int k = 0;
            while (k + 1 < m_vertexCount &&
                   !(vertex(k).x == onHull.x && vertex(k).y == onHull.y && vertex(k).z == onHull.z))
                ++k;
            cache.a[i] = SupportId(k);
            cache.b[i] = (m_simplex.vertex[i].b - m_pair.roundCentre).dot(m_pair.roundAxis) > 0;
        }
    }

    const HullRoundPair& m_pair;
    int m_vertexCount;
    gjk::Simplex m_simplex;
    Vector3 m_nearest; // ближайшая к началу точка разности
    ClosestPoints m_result;
};

} // namespace kp
