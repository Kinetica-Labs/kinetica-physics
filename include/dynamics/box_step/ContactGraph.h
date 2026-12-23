#pragma once
// Граф касаний кадра: узлы — тела, рёбра — касания, номер ребра — номер касания. План кадра (кто стоит, чьи острова решаются точно, чья где
// пачка) читает только его: ребро вчетверо короче строки кэша, а само касание занимает четыре, и после поиска потоками они — у чужих ядер.

#include <cstdint>
#include <vector>

namespace kp::boxstep {

struct ContactEdge {
    int a = 0, b = 0;
    std::uint32_t scatter = 0;  // рассеянный ключ пары
    unsigned char points = 0;
    bool dynamicA : 1, dynamicB : 1; // тело принимает импульсы: есть масса, и остров его не стоит (RestingIslands)
    bool kept : 1;              // тела не тронуты: запись прошлого кадра
    bool passed : 1;            // в последний раз его решали проходы, а не точный решатель
    bool pressed : 1;           // давило в прошлом кадре
    bool bounces : 1;           // упругое

    ContactEdge() : dynamicA(false), dynamicB(false), kept(false), passed(false), pressed(false), bounces(false) {}
    bool solved() const { return dynamicA || dynamicB; } // в этом кадре его кто-то решает
};
static_assert(sizeof(ContactEdge) == 16);

using EdgeArray = std::vector<ContactEdge>;

} // namespace kp::boxstep
