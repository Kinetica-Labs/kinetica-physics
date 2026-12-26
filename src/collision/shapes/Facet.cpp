#include "Facet.hpp"

#include <algorithm>
#include <limits>

namespace kp {

Facet::Facet(const HullFace& outer, const Vector3 (&corners)[3], const Vector3 (&beyond)[3], Real deep)
    : face(outer), thickness(deep) {
    const auto put = [&](int plane, Vector3 n, Real place) {
        normal.x[plane] = n.x;
        normal.y[plane] = n.y;
        normal.z[plane] = n.z;
        offset[plane] = place;
    };
    face.first = 0;
    face.count = 3;
    shortest = std::numeric_limits<Real>::infinity();
    put(0, face.normal, face.offset);
    for (int k = 0; k < 3; ++k) {
        corner[k] = corners[k];
        across[k] = beyond[k];
        rise[k] = face.normal.dot(beyond[k]) - face.offset;
        const Vector3 along = corners[(k + 1) % 3] - corners[k];
        const Vector3 out = along.cross(face.normal);
        const Vector3 unit = (1 / out.length()) * out;
        put(k + 1, unit, unit.dot(corners[k]));
        shortest = std::min(shortest, along.length());
    }
}

HullView Facet::view() const {
    static constexpr int kLoop[3] = {0, 1, 2};
    HullView view;
    view.vertices = corner;
    view.vertexCount = 3;
    view.faces = &face;
    view.faceCount = 1;
    view.loops = kLoop;
    view.outerFace = 0;
    return view;
}

} // namespace kp
