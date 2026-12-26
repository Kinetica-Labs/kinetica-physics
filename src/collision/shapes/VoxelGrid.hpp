#pragma once
// Тело, заполненное кубиками-вокселями: по ним видно, где у его оболочки пустота. Служит разбиению на выпуклые
// части (ConvexDecomposition.hpp).

#include "collision/Bounds.hpp"
#include "collision/shapes/ConvexDecomposition.hpp"

#include <vector>

namespace kp {

struct Voxel {
    int i = 0, j = 0, k = 0;
    int along(int axis) const { return axis == 0 ? i : axis == 1 ? j : k; }
};
inline Voxel operator+(Voxel a, Voxel b) { return {a.i + b.i, a.j + b.j, a.k + b.k}; }
inline Voxel operator-(Voxel a, Voxel b) { return {a.i - b.i, a.j - b.j, a.k - b.k}; }

// Брусок вдоль осей, охватывающий точки.
Bounds boundsOf(const std::vector<Vector3>& points);

// Число шагов длины step, которыми покрывается длина: наименьшее целое не меньше length / step.
int stepsAcross(Real length, Real step);

class VoxelGrid {
public:
    // resolution вокселей вдоль наибольшего размера тела. Занят тот, чей центр внутри.
    VoxelGrid(const TriangleMesh& solid, int resolution);

    const std::vector<Voxel>& occupied() const { return m_occupied; } // пусто, если тело не охватывает объёма
    size_t size() const { return m_isOccupied.size(); }
    Real edge() const { return m_edge; }         // м
    Real diagonal() const { return m_diagonal; } // м: диагональ бруска, охватывающего тело

    bool contains(Voxel v) const {
        return v.i >= 0 && v.j >= 0 && v.k >= 0 && v.i < m_countX && v.j < m_countY && v.k < m_countZ;
    }
    bool isOccupied(Voxel v) const { return contains(v) && m_isOccupied[index(v)]; }
    size_t index(Voxel v) const {
        return size_t(v.i) + size_t(m_countX) * (size_t(v.j) + size_t(m_countY) * size_t(v.k));
    }

    Vector3 lowCorner(Voxel v) const { return m_low + m_edge * Vector3{Real(v.i), Real(v.j), Real(v.k)}; }
    Vector3 centre(Voxel v) const { return lowCorner(v) + Real(0.5) * Vector3{m_edge, m_edge, m_edge}; }
    Voxel voxelAt(Vector3 point) const;        // у точки снаружи сетки — крайний воксель
    Voxel nearestCorner(Vector3 point) const;  // ближайший узел сетки
    Real distanceToSolid(Vector3 point) const; // м; меньше нуля — точка касается тела
    Real volumeOf(const std::vector<Voxel>& voxels) const { return Real(voxels.size()) * m_edge * m_edge * m_edge; }
    Real solidVolumeOf(const std::vector<Voxel>& voxels) const;

    // Углы вокселей набора, среди которых все вершины его оболочки.
    std::vector<Vector3> outerCorners(const std::vector<Voxel>& voxels);
    // Углы вокселей набора, вокруг которых тело со всех сторон.
    std::vector<Vector3> innerCorners(const std::vector<Voxel>& voxels) const;

private:
    void fillColumn(const TriangleMesh& solid, int j, int k, std::vector<Real>& crossings);
    void measureDistances();

    Vector3 m_low; // наименьший угол сетки
    Real m_edge = 0;
    Real m_diagonal = 0;
    int m_countX = 0, m_countY = 0, m_countZ = 0;
    std::vector<Voxel> m_occupied;
    std::vector<char> m_isOccupied;
    std::vector<Real> m_squaredDistance; // от центра вокселя до центра ближайшего занятого, в рёбрах вокселя

    // Метки outerCorners: воксель в наборе и угол уже выдан, если метка равна нынешней.
    std::vector<int> m_voxelMark, m_cornerMark;
    int m_mark = 0;
};

} // namespace kp
