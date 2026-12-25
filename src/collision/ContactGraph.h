#pragma once
// Граф касаний кадра: узлы — тела, ребро — одно касание, номер ребра равен номеру касания.
//
// План кадра (кто стоит, какие острова решает точный решатель, в какой пачке какое касание) читает рёбра, а
// не касания: ребро занимает четверть строки кэша, касание — четыре строки, и после поиска на потоках касания
// лежат в кэшах чужих ядер.

#include <cstdint>
#include <vector>

namespace kp {

struct ContactEdge {
    int a = 0, b = 0; // тела касания
    // Перемешанный ключ пары: по нему касание ищет место в пачке вразброс, иначе обход по ключам копит перекос.
    std::uint32_t keyHash = 0;
    unsigned char pointCount = 0; // точек в касании, до четырёх
    // Тело принимает импульсы: у него есть масса, и его остров не стоит (RestingIslands).
    bool isActiveA : 1, isActiveB : 1;
    bool isUnchanged : 1;    // касание взято из прошлого кадра: вход его расчёта прежний до бита
    bool solvedByPasses : 1; // в последний раз его решали проходы, а не точный решатель
    bool hadImpulse : 1;     // в прошлом кадре давило: нормальный импульс был больше нуля
    bool hasRestitution : 1; // упругое: коэффициент упругости больше нуля

    ContactEdge()
        : isActiveA(false),
          isActiveB(false),
          isUnchanged(false),
          solvedByPasses(false),
          hadImpulse(false),
          hasRestitution(false) {}
    bool isActive() const { return isActiveA || isActiveB; } // в этом кадре его кто-то решает
};
static_assert(sizeof(ContactEdge) == 16);

using EdgeArray = std::vector<ContactEdge>;

} // namespace kp
