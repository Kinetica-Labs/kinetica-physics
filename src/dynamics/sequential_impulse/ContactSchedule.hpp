#pragma once
// Расписание касаний, которые достались проходам: какие восемь решаются одной командой и какой поток их возьмёт.
//
// Тела поделены на области — соседние места в куче (ShapeTree::region). Касания внутри области решает один поток
// подряд. Касания между областями лежат в области следующего уровня, куда слиты четыре соседние, — и так до
// единственной. Потоки ждут друг друга только между уровнями, а уровней — логарифм числа тел.
// Расписание живёт, пока касания те же.

#include <array>
#include <cstddef>
#include <vector>

namespace kp {

class ContactSearch;
struct ContactList;
struct ContactPlan;

// До восьми касаний без общих подвижных тел.
struct ContactBatch {
    std::array<int, 8> contact{};
    int contactCount = 0;
    int packetIndex = -1; // место пачки, если она решается одной командой;
    int firstScalar = -1; // иначе — место первого из её касаний, решаемых поштучно
};

struct ContactSchedule {
    std::vector<ContactBatch> batches;   // уровень за уровнем, в уровне — область за областью
    std::vector<std::size_t> regionEnds; // где в batches кончается каждая область
    std::vector<std::size_t> levelEnds;  // где в regionEnds кончается каждый уровень
    std::size_t packets = 0;             // пачек, которые решаются одной командой,
    std::size_t wideContacts = 0;        // и касаний в них
    std::size_t scalars = 0;             // касаний, которые решаются поштучно
    bool initialized = false;
    bool reused = false; // касания прежние, и расписание прошлого кадра годится

    std::size_t firstBatch(std::size_t region) const { return region ? regionEnds[region - 1] : 0; }
};

// Составляет расписание заново, если с прошлого кадра сменились касания или то, кто их решает (plan).
void updateSchedule(ContactSchedule& schedule, ContactList& list, const ContactSearch& geometry,
                    const ContactPlan& plan);

} // namespace kp
