#pragma once
// Последний признак одной пары частей. Храним индексы, ни точки, ни зазор не переносятся.
#include <collision/narrowphase/HullCore.h>

namespace kp {
struct BoxAxisCache {
    using Kind = SeparatingAxis::Kind;
    Kind kind = Kind::FaceA;
    int a = -1, b = -1;

    bool valid() const { return a>=0 && b>=0; }
    void save(const SeparatingAxis& axis) { kind=axis.kind; a=axis.featureA; b=axis.featureB; }
};

namespace boxaxes {
// Оба многогранника заданы в осях A. Величины по нормали в метрах.
bool supported(const HullView& a, const HullView& b);
SeparatingAxis faces(const TransformedView& a, const TransformedView& b, Real margin, const BoxAxisCache& prior);
// prior — пара рёбер прошлого кадра: перебор начинается с неё, и отсев оставляет только рёбра, способные её превзойти.
SeparatingAxis edges(const TransformedView& a, const TransformedView& b, SeparatingAxis face, Real floor, Real margin, const BoxAxisCache& prior);
} // namespace boxaxes
} // namespace kp
