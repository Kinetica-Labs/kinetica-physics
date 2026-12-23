#pragma once
// Касание шага M — площадка до четырёх точек между выпуклыми частями двух тел. Всё о ней — в одной записи на четыре строки кэша: поиск
// пишет, решатели читают и возвращают импульсы, следующий кадр берёт их отсюда. План кадра читает вместо неё ребро (ContactGraph.h).

#include <collision/EntrySearch.h>
#include <dynamics/box_step/Lanes.h>
#include <dynamics/box_step/RawArray.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace kp::boxstep {

template<class T> struct PointInput {
    Vec<T> a, b;                // плечи от центров масс тел, м, оси мира в начале кадра
    T separation{}, approach{}; // зазор, м; у упругих — скорость сближения до решения, м/с
};

struct StoredLoad { // за подшаг: Н·с, момент вокруг нормали — Н·м·с
    std::array<float, 4> normal{};
    F3 tangent; // вектором в мире: касательные площадки меняются с нормалью
    float twist{};
};

struct alignas(64) Contact {
    EntryKey key{};                          // тела a и b, их части
    std::array<std::uint32_t, 4> features{}; // черты фигур, давшие точки: по ним импульс находит свою точку
    F3 normal;                               // от a к b
    float friction{}, restitution{};
    unsigned char count{};                   // точек
    bool dynamicA{}, dynamicB{};             // у тела есть масса
    bool pinnedA{}, pinnedB{};               // точка держится за материал тела, а не катится по нему
    alignas(64) std::array<PointInput<float>, 4> points{};
    StoredLoad load;
    F3 rolling;                              // импульс сопротивления качению

    int a() const { return key[0]; }
    int b() const { return key[1]; }
};
static_assert(sizeof(Contact) == 256 && offsetof(Contact, normal) == 32 && offsetof(Contact, points) == 64 &&
              offsetof(Contact, load) == 192 && offsetof(Contact, rolling) == 224);

using ContactArray = RawArray<Contact, HeapArray>;

} // namespace kp::boxstep
