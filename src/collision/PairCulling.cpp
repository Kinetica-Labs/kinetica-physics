#include "PairCulling.hpp"

#include <algorithm>
#include <cstring>
#ifdef __SSE2__
#include <emmintrin.h>
#endif

namespace kp {
namespace {

// Четыре числа в регистре: первый отсев считает сразу три оси мира, четвёртое число нужно только у half.
using Float4 = float __attribute__((vector_size(16)));

inline Float4 quad(const float (&from)[4]) {
    Float4 to;
    std::memcpy(&to, from, sizeof to);
    return to;
}

inline bool anyLane(decltype(Float4{} < Float4{}) mask) {
#ifdef __SSE2__
    return _mm_movemask_ps(_mm_castsi128_ps(__m128i(mask))) != 0;
#else
    return (mask[0] | mask[1] | mask[2] | mask[3]) != 0;
#endif
}

// Рамки двух частей разошлись на весь кадр: вдоль какой-то оси мира зазор между ними больше половины суммы
// сближения пары вдоль оси и длины её сдвига за кадр — так PairMotion::needed при kTurned = ½ решает, нужно ли
// паре касание (теорема о разделяющей оси); в коде зазор удвоен, чтобы не делить. Корень из суммы квадратов
// считается редко: зазор больше суммы составляющих сдвига доказывает разделение без него, а зазор, не
// положительный ни на одной оси, — что рамки сошлись.
bool boxesApart(const CoarseBox& a, const CoarseBox& b) {
    const Float4 between = quad(b.centre) - quad(a.centre);
    const Float4 move = quad(b.shift) - quad(a.shift);
    const Float4 zero{};
    const auto isBehind = between < zero;
    const Float4 gap = 2 * ((isBehind ? -between : between) - (quad(a.half) + quad(b.half))) -
                       (isBehind ? move : -move);

    const Float4 size = move < zero ? -move : move;
    const float sumOfComponents = size[0] + size[1] + size[2];
    if (anyLane(gap > Float4{sumOfComponents, sumOfComponents, sumOfComponents, sumOfComponents})) return true;
    if (!anyLane(gap > zero)) return false;

    const float square = size[0] * size[0] + size[1] * size[1] + size[2] * size[2];
    const float pathLength = rootOf(square);
    return anyLane(gap > Float4{pathLength, pathLength, pathLength, pathLength});
}

// Пара, которую расчёт уже находил врозь, остаётся врозь, пока хватает запаса pair.slack: зазора сверх
// запаса касания плюс пути поворотов на тот момент (rememberApart). Поверхности сблизились не больше, чем на
// сумму трёх величин: сдвиг центров с того момента (moved), движение пары в этом кадре (move) и повороты
// (turned). Пока сумма меньше запаса, касания нет.
bool slackLasts(const Neighbours::Pair& pair, const PartPlacement& placement) {
    const CoarseBox& boxA = placement.coarseBoxes[pair.partA];
    const CoarseBox& boxB = placement.coarseBoxes[pair.partB];
    const Real turned = placement.rotationPath[pair.partA] + placement.rotationPath[pair.partB] +
                        (boxA.half[3] + boxB.half[3]);
    if (!(turned < pair.slack)) return false;

    const Float4 moved = quad(boxB.centre) - quad(boxA.centre) -
                         Float4{pair.between[0], pair.between[1], pair.between[2], 0};
    const Float4 move = quad(boxB.shift) - quad(boxA.shift);
    const auto lengthOf = [](Float4 v) { return rootOf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
    return lengthOf(moved) + lengthOf(move) + turned < pair.slack;
}

} // namespace

// Написано без ветвлений: исход у соседних пар не угадать.
StepArray<size_t> PairCulling::meetingIndices(Neighbours::Range pairs) const {
    StepArray<size_t> meeting(pairs.size());
    size_t count = 0;
    for (size_t i = 0; i < pairs.size(); ++i) {
        const Neighbours::Pair& pair = pairs.begin[i];
        meeting[count] = i;
        count += !boxesApart(placement.coarseBoxes[pair.partA], placement.coarseBoxes[pair.partB]) &&
                 !slackLasts(pair, placement);
    }
    meeting.resize(count);
    return meeting;
}

bool PairCulling::isAllowed(const Neighbours::Pair& pair) const {
    const ContactProperties& a = placement.contactProperties[pair.partA];
    const ContactProperties& b = placement.contactProperties[pair.partB];
    if ((a.isStatic && b.isStatic) || !touches(a.filter, b.filter)) return false;
    return jointed.empty() ||
           !std::binary_search(jointed.begin(), jointed.end(), std::make_pair(pair.key[0], pair.key[1]));
}

void rememberApart(Neighbours::Pair& pair, Real gap, const PartPlacement& placement) {
    const CoarseBox& boxA = placement.coarseBoxes[pair.partA];
    const CoarseBox& boxB = placement.coarseBoxes[pair.partB];
    for (int k = 0; k < 3; ++k) pair.between[k] = boxB.centre[k] - boxA.centre[k];
    pair.slack = gap - (kSpeculativeDistance + kContactDistance) + placement.rotationPath[pair.partA] +
                 placement.rotationPath[pair.partB];
}

} // namespace kp
