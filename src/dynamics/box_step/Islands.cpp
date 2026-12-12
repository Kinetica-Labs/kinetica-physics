#include "Islands.h"

namespace kp::boxstep {
namespace {
// Решатель пишет в тело импульс, только если у него есть масса.
bool written(const BodyData& body) { return body.invMass>0; }
// Ведомое тело движется по заданной скорости, но импульсов не принимает.
bool driven(const BodyData& body) { return body.moving && !written(body); }
} // namespace

BodyIslands::BodyIslands(const PairList& list, const StepArray<BodyData>& bodies)
    : parent_(bodies.size()), number_(bodies.size(),kShared) {
    std::iota(parent_.begin(),parent_.end(),0);
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const auto& c=list.contacts[i];
        if (written(bodies[size_t(c.a)]) && written(bodies[size_t(c.b)])) parent_[size_t(root(c.a))]=root(c.b);
    }
    const auto contacts=contactsPerRoot(list,bodies);
    StepArray<int> numberOfRoot(bodies.size(),kShared);
    for (size_t i=0; i<bodies.size(); ++i) {
        const int r=root(int(i));
        if (!bodies[i].moving || !written(bodies[i]) || contacts[size_t(r)]>kMaxContacts) continue;
        int& number=numberOfRoot[size_t(r)];
        if (number==kShared) number=int(count_++);
        number_[i]=number;
    }
}

// Корень с сокращением пути через одного (половинное сжатие).
int BodyIslands::root(int body) {
    while (parent_[size_t(body)]!=body) body=parent_[size_t(body)]=parent_[size_t(parent_[size_t(body)])];
    return body;
}

// Площадок у каждого корня; площадка с ведомым телом делает остров общим (больше kMaxContacts).
StepArray<size_t> BodyIslands::contactsPerRoot(const PairList& list, const StepArray<BodyData>& bodies) {
    StepArray<size_t> count(bodies.size(),0);
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const auto& c=list.contacts[i];
        const auto& a=bodies[size_t(c.a)];
        auto& n=count[size_t(root(written(a) ? c.a : c.b))];
        n=driven(a) || driven(bodies[size_t(c.b)]) ? kMaxContacts+1 : n+1;
    }
    return count;
}

IslandGroups::IslandGroups(const PairList& list, const StepArray<BodyData>& bodies)
    : list_(list), bodies_(bodies), islands_(list,bodies), group_(islands_.count()) {
    StepArray<size_t> items(islands_.count(),0);
    for (size_t i=0; i<list.contacts.size(); ++i) {
        const int island=islands_.of(writtenSide(int(i)));
        if (island!=kShared) ++items[size_t(island)];
    }
    for (size_t b=0; b<bodies.size(); ++b) if (islands_.of(int(b))!=kShared) ++items[size_t(islands_.of(int(b)))];
    size_t filled=0;
    for (size_t k=0; k<items.size(); ++k) {
        if (filled>=kMinItems) ++count_, filled=0;
        group_[k]=int(count_), filled+=items[k];
    }
    if (!items.empty()) ++count_;
}

int IslandGroups::ofBody(int body) const {
    const int island=islands_.of(body);
    return island==kShared ? kShared : group_[size_t(island)];
}

// Сторона площадки, в которую пишет решатель: её остров — остров площадки.
int IslandGroups::writtenSide(int contact) const {
    const auto& c=list_.contacts[size_t(contact)];
    return written(bodies_[size_t(c.a)]) ? c.a : c.b;
}
} // namespace kp::boxstep
