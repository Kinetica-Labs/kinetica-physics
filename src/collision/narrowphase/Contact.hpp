#pragma once
// Касание основного шага: площадка до четырёх точек между выпуклыми частями двух тел. Вся она — одна запись
// на четыре строки кэша. Поиск касаний пишет её, решатели читают и кладут в неё импульсы, а следующий кадр
// начинает с этих импульсов. План кадра читает не саму запись, а ребро графа (ContactGraph.hpp).

#include "EntryKey.hpp"
#include "math/LaneVectors.hpp"
#include "memory/RawArray.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace kp {

// Входные данные решателя об одной точке. T — float для одного касания или восемь сразу (полосы).
template<class T> struct PointInput {
    LaneVector<T> armA, armB; // плечи от центров масс тел, м, в осях мира на начало кадра
    T separation{};           // зазор, м
    T padding{};              // до восьми чисел: точка читается одним регистром AVX2
};

// Импульсы за подшаг, Н·с; момент вокруг нормали — Н·м·с.
struct StoredImpulse {
    std::array<float, 4> normal{}; // по точкам
    Float3 tangent;                // вектором в осях мира: касательные площадки поворачиваются вместе с нормалью
    float twist{};                 // момент вокруг нормали
};

struct alignas(64) Contact {
    EntryKey key{}; // тела a и b и их части
    // Номера черт (вершин, пересечений рёбер), давших точки: по ним импульс прошлого кадра находит свою точку.
    std::array<std::uint32_t, 4> featureIds{};
    Float3 normal; // от a к b
    float friction{}, restitution{};
    unsigned char pointCount{};
    bool isDynamicA{}, isDynamicB{}; // у тела есть масса
    bool pinnedA{}, pinnedB{};       // точка неподвижна на теле, а не катится по нему
    alignas(64) std::array<PointInput<float>, 4> points{};
    StoredImpulse impulse;
    Float3 rollingImpulse; // импульс сопротивления качению

    int a() const { return key[0]; }
    int b() const { return key[1]; }
};
static_assert(sizeof(Contact) == 256 && offsetof(Contact, normal) == 32 && offsetof(Contact, points) == 64 &&
              offsetof(Contact, impulse) == 192 && offsetof(Contact, rollingImpulse) == 224);

using ContactArray = RawArray<Contact, HeapArray>;

} // namespace kp
