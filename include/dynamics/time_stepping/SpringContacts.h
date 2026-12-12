#pragma once
// Пружинные острова не делят подвижных тел с жёсткими. На время прохода скорости и
// контактные импульсы первых держим в Fast. Индексы живут до следующего доиска пар.
#include <dynamics/time_stepping/SoftContact.h>

namespace kp {

template<int Width> struct SpringPacket;
struct SpringVelocity;

class SpringContacts {
public:
    SpringContacts();
    ~SpringContacts();
    SpringContacts(const SpringContacts&) = delete;
    SpringContacts& operator=(const SpringContacts&) = delete;

    using Islands = StepArray<StepArray<size_t>>;
    void build(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const Islands& islands);
    bool empty() const { return order_.empty(); }
    size_t size() const { return count_; }
    bool holds(size_t c) const { return !empty() && packed_[c]; }
    // Новые плечи, зазоры и мировые тензоры инерции нужны с первого прохода после сдвига.
    void moved() { refresh_ = true; }
    void warmStart(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states);
    void solveNormals(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, bool bias, Real h, Real pushSpeed, const StepArray<char>* moving);
    void solveFriction(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states);

private:
    struct Group {
        size_t offset;
        bool wide;
    };
    // Общая опора может встречаться в нескольких островах. У каждого своя
    // поступательная система отсчёта, поэтому скорости собираем по островам.
    struct Range {
        size_t bodyEnd, groupEnd, reference;
    };
    template<class Job> void apply(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states, const Job& job);
    void append(const StepArray<SoftContact>& contacts, const std::vector<Body>& bodies, const StepArray<size_t>& pairs, StepArray<size_t>& after);
    void addGroups(const StepArray<SoftContact>& contacts, const size_t* order, size_t n);
    StepArray<Range> ranges_;
    StepArray<Group> order_;
    StepArray<char> packed_;
    size_t count_ = 0;
    StepArray<SpringPacket<1>> single_;
    StepArray<SpringPacket<8>> wide_;
    StepArray<size_t> members_;
    StepArray<SpringVelocity> velocity_;
    bool refresh_ = true;
};
} // namespace kp
