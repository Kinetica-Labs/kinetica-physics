#pragma once
// Ближайшие места ребра или вершины оболочки и круглого тела — спуск GJK в осях оболочки: разность её вершин и ядра тела. Начало —
// симплекс прошлого кадра.

#include "AboveHull.h"
#include <collision/narrowphase/GjkCore.h>

#include <algorithm>

namespace kp::boxstep {

class HullDescent {
public:
    explicit HullDescent(const AboveHull& pair) : at(pair), m_count(at.hull.vertexCount) {}
    // Ложь — ядра вошли друг в друга. farther — м, дальше которого расстояние не нужно.
    bool run(const Contact* before, SimplexCache& cache, Real farther)
    {
        constexpr Real kEnough = Real(1e-10); // погрешность нормали — её корень, 10⁻⁵
        const auto support = [this](Vector3 d) { return supportAlong(d); };
        if (!before || !recall(cache, at.inward((at.onB ? 1 : -1) * real(before->normal)))) {
            m_simplex.vertex[0] = support(at.centre), m_simplex.weight[0] = 1, m_simplex.count = 1;
            m_nearest = m_simplex.vertex[0].w;
        }
        if (!gjk::descend(support, m_simplex, m_nearest, m_result, farther, at.core.rim > 0 ? kEnough : 64 * kEpsilon)) return cache = {}, false;
        return remember(cache), true;
    }
    bool beyond() const { return m_result.beyond; } // ядра дальше farther
    Real distance() const { return m_result.distance; }
    Vector3 towards() const { return -m_nearest; } // от оболочки к круглому телу
    Vector3 onHull() const
    {
        Vector3 place;
        for (int i = 0; i < m_simplex.count; ++i) place += m_simplex.weight[i] * m_simplex.vertex[i].a;
        return place;
    }

private:
    const Vector3& vertex(int i) const { return at.hull.vertices[i]; }
    // Точка ядра: конец оси и у цилиндра — место кромки вдоль d. Проекция вычитается дважды: у d вдоль оси после первого раза остаётся
    // шум округления, и точка кромки выходила из плоскости торца.
    Vector3 core(bool up, Vector3 d) const
    {
        const Vector3 end = at.centre + (up ? at.core.half : -at.core.half) * at.axis;
        if (at.core.rim == 0) return end;
        Vector3 flat = d - d.dot(at.axis) * at.axis;
        flat = flat - flat.dot(at.axis) * at.axis;
        const Real square = flat.lengthSquare();
        return square > kEpsilon * d.lengthSquare() ? end + (at.core.rim / sqrt(square)) * flat : end;
    }
    gjk::Vertex supportAlong(Vector3 d) const
    {
        int best = 0;
        Real most = vertex(0).dot(d);
        for (int i = 1; i < m_count; ++i)
            if (const Real along = vertex(i).dot(d); along > most) best = i, most = along;
        const Vector3 p = vertex(best), q = core(d.dot(at.axis) < 0, -d);
        return {p - q, p, q};
    }
    // down — от круглого тела к оболочке в прошлом кадре: вдоль него кромка цилиндра ближе всего.
    bool recall(const SimplexCache& cache, Vector3 down)
    {
        int& count = m_simplex.count;
        for (count = 0; count < 3 && cache.a[count] < m_count; ++count) {
            const Vector3 p = vertex(cache.a[count]), q = core(cache.b[count] != 0, down);
            m_simplex.vertex[count] = {p - q, p, q};
        }
        if (count == 0) return false;
        gjk::solve(m_simplex);
        m_nearest = m_simplex.closest();
        m_simplex.reduce();
        return m_simplex.count > 0 && isFinite(m_nearest.x + m_nearest.y + m_nearest.z);
    }
    void remember(SimplexCache& cache) const
    {
        cache = {};
        for (int i = 0; i < std::min(m_simplex.count, 3); ++i) {
            const Vector3 p = m_simplex.vertex[i].a;
            int k = 0;
            while (k + 1 < m_count && !(vertex(k).x == p.x && vertex(k).y == p.y && vertex(k).z == p.z)) ++k;
            cache.a[i] = SupportId(k), cache.b[i] = (m_simplex.vertex[i].b - at.centre).dot(at.axis) > 0;
        }
    }

    const AboveHull& at;
    int m_count;
    gjk::Simplex m_simplex;
    Vector3 m_nearest;
    ClosestPoints m_result;
};

} // namespace kp::boxstep
