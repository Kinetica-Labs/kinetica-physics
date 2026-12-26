// Закрытые грани неподвижных брусков (SealedFaces.hpp). Рамки неподвижных брусков сортируются по x, и рядом лежащие
// пары проверяются обходом: у каждой стороны каждого бруска собираются прямоугольники, которыми закрывают её грани
// соседей, и сторона закрыта, если вместе они покрывают её грань целиком. Всё считается один раз, когда неподвижные
// части сменились, а не каждый кадр.

#include "SealedFaces.hpp"

#include "collision/narrowphase/ContactMargin.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <utility>

namespace kp {
namespace {

constexpr Real kSeamGap = kContactDistance; // м: щель уже этой — шов, а не щель; полоса уже неё в покрытии не в счёт
constexpr Real kParallel = Real(1e-9);      // 1 − |cos|, меньше которого оси считаются параллельными

// Прямоугольник на грани в её осях (u, v), м, от центра грани.
struct Rectangle {
    Real fromU, toU, fromV, toV;
};

// Сторона face бруска part закрыта прямоугольником rect грани соседа.
struct Cover {
    int part, face;
    Rectangle rect;
    bool operator<(const Cover& other) const { return part != other.part ? part < other.part : face < other.face; }
};

// Рамка бруска в осях мира; part — номер части.
struct Frame {
    Vector3 low, high;
    int part;
};

Frame frameOf(const PlacedPart& box, int part) {
    const Vector3 half = box.boundsHalfExtents(box.axes);
    return {box.centre - half, box.centre + half, part};
}

// Рамки близки по y и z: по x их ведёт обход.
bool areNear(const Frame& a, const Frame& b) {
    return a.low.y <= b.high.y + kSeamGap && b.low.y <= a.high.y + kSeamGap && a.low.z <= b.high.z + kSeamGap &&
           b.low.z <= a.high.z + kSeamGap;
}

// Ось бруска вдоль direction или −1.
int axisAlong(const PlacedPart& box, Vector3 direction) {
    for (int k = 0; k < 3; ++k)
        if (abs(box.axes[k].dot(direction)) >= 1 - kParallel) return k;
    return -1;
}

// Прямоугольник, которым сосед other закрывает сторону (axis, isPositive) бруска own; пусто — не закрывает: его грань
// не в одной плоскости с этой, или повёрнута вокруг нормали так, что её стороны не вдоль сторон этой.
std::optional<Rectangle> coverOf(const PlacedPart& own, int axis, bool isPositive, const PlacedPart& other) {
    const Vector3 normal = (isPositive ? Real(1) : Real(-1)) * own.axes[axis];
    const int facing = axisAlong(other, normal);
    if (facing < 0) return std::nullopt;

    // Грань соседа, обращённая к этой, лежит на его стороне −normal.
    const Real plane = normal.dot(own.centre) + own.halfExtent(axis);
    const Real nearSide = normal.dot(other.centre) - other.halfExtent(facing) * abs(other.axes[facing].dot(normal));
    if (abs(nearSide - plane) > kSeamGap) return std::nullopt;

    const Vector3 u = own.axes[(axis + 1) % 3];
    const Vector3 v = own.axes[(axis + 2) % 3];
    Real halfU = 0, halfV = 0;
    for (int k = 0; k < 3; ++k) {
        if (k == facing) continue;
        if (abs(other.axes[k].dot(u)) >= 1 - kParallel)
            halfU = other.halfExtent(k);
        else if (abs(other.axes[k].dot(v)) >= 1 - kParallel)
            halfV = other.halfExtent(k);
        else
            return std::nullopt;
    }
    const Vector3 between = other.centre - own.centre;
    return Rectangle{u.dot(between) - halfU, u.dot(between) + halfU, v.dot(between) - halfV, v.dot(between) + halfV};
}

// Закрытия сторон двух соседних брусков друг другом.
void addCovers(const std::vector<PlacedPart>& parts, int first, int second, std::vector<Cover>& covers) {
    for (const auto& [own, other] : {std::pair(first, second), std::pair(second, first)})
        for (int axis = 0; axis < 3; ++axis)
            for (const bool isPositive : {false, true})
                if (const auto rect = coverOf(parts[size_t(own)], axis, isPositive, parts[size_t(other)]))
                    covers.push_back({own, 2 * axis + isPositive, *rect});
}

// Закрытия всех сторон: пары соседей по обходу рамок вдоль x.
std::vector<Cover> findCovers(const std::vector<PlacedPart>& parts) {
    std::vector<Frame> frames;
    for (size_t i = 0; i < parts.size(); ++i)
        if (parts[i].isFixed && parts[i].isBox()) frames.push_back(frameOf(parts[i], int(i)));
    std::sort(frames.begin(), frames.end(), [](const Frame& a, const Frame& b) {
        return a.low.x != b.low.x ? a.low.x < b.low.x : a.part < b.part;
    });

    std::vector<Cover> covers;
    for (size_t a = 0; a < frames.size(); ++a)
        for (size_t b = a + 1; b < frames.size() && frames[b].low.x <= frames[a].high.x + kSeamGap; ++b)
            if (areNear(frames[a], frames[b])) addCovers(parts, frames[a].part, frames[b].part, covers);
    std::stable_sort(covers.begin(), covers.end());
    return covers;
}

// Границы клеток вдоль одной оси грани: её края и края прямоугольников внутри неё.
template<class Edges> std::vector<Real> cutsOf(Real half, const Cover* first, const Cover* last, const Edges& edges) {
    std::vector<Real> cuts{-half, half};
    for (const Cover* cover = first; cover != last; ++cover)
        for (const Real edge : edges(cover->rect))
            if (edge > -half && edge < half) cuts.push_back(edge);
    std::sort(cuts.begin(), cuts.end());
    return cuts;
}

bool isInside(const Rectangle& rect, Real u, Real v) {
    return rect.fromU <= u && u <= rect.toU && rect.fromV <= v && v <= rect.toV;
}

// Покрывают ли прямоугольники [first, last) грань с полуразмерами halfU, halfV целиком. Грань делится краями
// прямоугольников на клетки, и каждая клетка шире щели kSeamGap обязана лежать в каком-нибудь прямоугольнике.
bool isCovered(Real halfU, Real halfV, const Cover* first, const Cover* last) {
    const auto edgesU = [](const Rectangle& r) { return std::array<Real, 2>{r.fromU, r.toU}; };
    const auto edgesV = [](const Rectangle& r) { return std::array<Real, 2>{r.fromV, r.toV}; };
    const std::vector<Real> cutsU = cutsOf(halfU, first, last, edgesU);
    const std::vector<Real> cutsV = cutsOf(halfV, first, last, edgesV);
    for (size_t i = 0; i + 1 < cutsU.size(); ++i)
        for (size_t j = 0; j + 1 < cutsV.size(); ++j) {
            if (cutsU[i + 1] - cutsU[i] <= kSeamGap || cutsV[j + 1] - cutsV[j] <= kSeamGap) continue;
            const Real u = (cutsU[i] + cutsU[i + 1]) / 2;
            const Real v = (cutsV[j] + cutsV[j + 1]) / 2;
            const bool isCoveredCell = std::any_of(first, last, [&](const Cover& c) { return isInside(c.rect, u, v); });
            if (!isCoveredCell) return false;
        }
    return true;
}

// Отметки закрытых сторон по частям.
std::vector<unsigned char> sealedMasks(const std::vector<PlacedPart>& parts) {
    std::vector<unsigned char> masks(parts.size(), 0);
    const std::vector<Cover> covers = findCovers(parts);
    for (size_t begin = 0, end = 0; begin < covers.size(); begin = end) {
        while (end < covers.size() && !(covers[begin] < covers[end])) ++end; // закрытия одной стороны идут подряд
        const PlacedPart& box = parts[size_t(covers[begin].part)];
        const int axis = covers[begin].face / 2;
        if (isCovered(box.halfExtent((axis + 1) % 3), box.halfExtent((axis + 2) % 3), covers.data() + begin,
                      covers.data() + end))
            masks[size_t(covers[begin].part)] |= static_cast<unsigned char>(1 << covers[begin].face);
    }
    return masks;
}

} // namespace

std::vector<int> sealCoveredFaces(std::vector<PlacedPart>& parts) {
    const std::vector<unsigned char> masks = sealedMasks(parts);
    std::vector<int> changed;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (parts[i].sealed != masks[i]) changed.push_back(int(i));
        parts[i].sealed = masks[i];
    }
    return changed;
}

} // namespace kp
