#pragma once
// Торец цилиндра, лежащий на грани оболочки: общая часть круга торца и грани. Сначала берутся места кромки на
// углах 0°, 90°, 180° и 270° от самого низкого, если они над гранью. Если хоть одного нет, круг выходит за грань:
// добавляются места, где кромка пересекает стороны грани, и углы грани под кругом. Больше четырёх мест
// сокращаются до четырёх (ReducePatch.hpp).
//
// Нормаль касания — нормаль опорной плоскости: плоскости грани или плоскости торца, смотря от какой зазор больше.

#include "HullRoundPair.hpp"
#include "ReducePatch.hpp"
#include "memory/SmallVector.hpp"

#include <algorithm>
#include <limits>

namespace kp {

class CapPatch {
public:
    // axisCosine и axisSine — косинус и синус угла между осью цилиндра и нормалью грани.
    CapPatch(const HullRoundPair& pair, const HullFace& face, Real axisCosine, Real axisSine)
        : m_pair(pair), m_face(face) {
        m_axis = axisCosine < 0 ? -pair.roundAxis : pair.roundAxis;
        m_low = pair.core.coreRadius * (axisSine > kUpright ? (1 / axisSine) * (abs(axisCosine) * m_axis - face.normal)
                                                            : pair.toHullAxes(pair.roundPart.axes[0]));
        m_side = m_axis.cross(m_low);
        m_centre = pair.roundCentre - (pair.core.halfLength + pair.core.roundingRadius) * m_axis;
        m_up = supportNormal();
    }

    // Записывает нормаль и до четырёх точек в to. Ложь — торец не над гранью, точек нет.
    bool collide(const Within& within, const Contact* previous, Contact& to) {
        collectSpots(within.maxSeparation);
        const int count = int(m_spots.size());
        if (count == 0) return false;

        const PatchIndices chosen = chooseFour(count, previous);
        m_pair.setNormal(to, m_up);
        for (int k = 0; k < chosen.pointCount; ++k) {
            const Spot& spot = m_spots[chosen.indices[k]];
            m_pair.addRoundPoint(to, spot.position, m_up, spot.gap, spot.id);
        }
        return true;
    }

private:
    // Синус наклона, меньше которого цилиндр стоит торцом. Самое низкое место его кромки случайно, поэтому углы
    // кромки отсчитываются от оси x тела: точки остаются на месте от кадра к кадру.
    static constexpr Real kUpright = Real(1e-4);
    // Номера черт фигур (featureIds): по ним тёплый старт находит ту же точку в следующем кадре.
    static constexpr std::uint32_t kQuarterId = 2;    // места кромки на четвертях круга: 2…5
    static constexpr std::uint32_t kCrossingId = 6;   // кромка пересекает сторону k: 6 + 2k и 7 + 2k
    static constexpr std::uint32_t kCornerId = 0x100; // угол k грани: 0x100 + k

    struct Spot {
        Vector3 position; // на торце
        Real gap;         // вдоль m_up до грани
        std::uint32_t id;
    };

    // Нормаль опорной плоскости, от грани к цилиндру. Опорная — та из плоскостей торца и грани, что разделяет тела
    // с большим зазором: у торца он до ближайшего угла грани, у грани — до самого низкого места кромки.
    Vector3 supportNormal() const {
        Real faceTop = -std::numeric_limits<Real>::infinity(); // самое близкое к торцу место грани вдоль оси
        for (int k = 0; k < m_face.count; ++k) faceTop = std::max(faceTop, m_axis.dot(m_pair.corner(m_face, k)));
        const Real capGap = m_axis.dot(m_centre) - faceTop;
        const Real rimGap = m_face.normal.dot(m_centre + m_low) - m_face.offset;
        return capGap > rimGap + kContactDistance ? m_axis : m_face.normal;
    }

    void collectSpots(Real maxSeparation) {
        constexpr Real kQuarter[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}}; // cos и sin угла кромки
        int inside = 0;
        for (std::uint32_t k = 0; k < 4; ++k)
            inside += addRim(kQuarter[k][0], kQuarter[k][1], kQuarterId + k, maxSeparation);
        if (inside < 4) {
            addCrossings(maxSeparation);
            addCorners(maxSeparation);
        }
    }

    // До четырёх точек: все места, если их не больше четырёх, иначе выбор прошлого кадра, пока места те же,
    // иначе лучшие по ReducePatch.
    PatchIndices chooseFour(int count, const Contact* previous) const {
        PatchIndices chosen{{0, 1, 2, 3}, count};
        if (count > 4 && !reusePreviousChoice(previous, count, [&](int i) { return m_spots[i].id; }, chosen)) {
            StepArray<reduction::CandidatePoint> points;
            points.reserve(size_t(count));
            for (int i = 0; i < count; ++i) points.push_back({toFloat(m_spots[i].position), float(m_spots[i].gap), i});
            chosen = reduction::choose(points, toFloat(m_up));
        }
        return chosen;
    }

    void addSpot(Vector3 p, Real gap, std::uint32_t id, Real maxSeparation) {
        if (gap <= maxSeparation) m_spots.push_back({p, gap, id});
    }

    // Место кромки m_centre + cosine·m_low + sine·m_side; ответ — над гранью ли оно. На стороне skip оно лежит.
    bool addRim(Real cosine, Real sine, std::uint32_t id, Real maxSeparation, int skip = -1) {
        const Vector3 p = m_centre + cosine * m_low + sine * m_side;
        if (!m_pair.isAbove(m_face, p, skip)) return false;
        addSpot(p, (m_face.normal.dot(p) - m_face.offset) / m_face.normal.dot(m_up), id, maxSeparation);
        return true;
    }

    // Места, где кромка пересекает плоскости над сторонами грани: a·cos φ + b·sin φ = c.
    void addCrossings(Real maxSeparation) {
        for (int k = 0; k < m_face.count; ++k) {
            const Vector3 outward = m_pair.wall(m_face, k);
            const Real a = outward.dot(m_low);
            const Real b = outward.dot(m_side);
            const Real c = -outward.dot(m_centre - m_pair.corner(m_face, k));
            const Real square = a * a + b * b;
            if (square <= c * c) continue;
            const Real root = sqrt(square - c * c);
            for (int sign : {-1, 1}) {
                const std::uint32_t id = kCrossingId + 2 * std::uint32_t(k) + (sign > 0);
                addRim((a * c - sign * b * root) / square, (b * c + sign * a * root) / square, id, maxSeparation, k);
            }
        }
    }

    // Углы грани, что лежат под кругом торца: точка торца над углом вдоль нормали опорной плоскости.
    void addCorners(Real maxSeparation) {
        for (int k = 0; k < m_face.count; ++k) {
            const Vector3 q = m_pair.corner(m_face, k);
            const Real gap = m_axis.dot(m_centre - q) / m_axis.dot(m_up);
            const Vector3 p = q + gap * m_up;
            if ((p - m_centre).lengthSquare() <= m_pair.core.coreRadius * m_pair.core.coreRadius)
                addSpot(p, gap, kCornerId + std::uint32_t(k), maxSeparation);
        }
    }

    const HullRoundPair& m_pair;
    const HullFace& m_face;
    Vector3 m_centre; // центр торца на поверхности цилиндра
    Vector3 m_low;    // от центра торца к самому низкому месту кромки; длина — радиус
    Vector3 m_side;   // поперёк m_low в плоскости торца; длина — радиус
    Vector3 m_axis;   // ось от торца внутрь цилиндра
    Vector3 m_up;     // нормаль опорной плоскости, от грани к цилиндру
    SmallVector<Spot, 16> m_spots;
};

} // namespace kp
