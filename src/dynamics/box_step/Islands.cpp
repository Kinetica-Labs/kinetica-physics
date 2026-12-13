#include "Islands.h"

namespace kp::boxstep {
namespace {
// Решатель пишет в тело импульс, только если у него есть масса.
bool written(const BodyData& body) { return body.invMass>0; }
// Ведомое тело движется по заданной скорости, но импульсов не принимает.
bool driven(const BodyData& body) { return body.moving && !written(body); }
} // namespace

StepArray<ContactEdge> contactEdges(const PairList& list, const StepArray<BodyData>& bodies) {
    StepArray<ContactEdge> edges(list.contacts.size());
    for (size_t i=0; i<edges.size(); ++i) {
        const auto& c=list.contacts[i];
        const auto& a=bodies[size_t(c.a)];
        const auto& b=bodies[size_t(c.b)];
        edges[i]={written(a) ? c.a : c.b, written(a) && written(b) ? c.b : kShared, driven(a) || driven(b)};
    }
    return edges;
}

BodyIslands::BodyIslands(const StepArray<ContactEdge>& edges, const StepArray<BodyData>& bodies)
    : parent_(bodies.size()), number_(bodies.size(),kShared) {
    std::iota(parent_.begin(),parent_.end(),0);
    for (const auto& e:edges) if (e.other!=kShared) parent_[size_t(root(e.written))]=root(e.other);
    const auto contacts=contactsPerRoot(edges);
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
StepArray<size_t> BodyIslands::contactsPerRoot(const StepArray<ContactEdge>& edges) {
    StepArray<size_t> count(parent_.size(),0);
    for (const auto& e:edges) {
        auto& n=count[size_t(root(e.written))];
        n=e.driven ? kMaxContacts+1 : n+1;
    }
    return count;
}

IslandGroups::IslandGroups(const PairList& list, const StepArray<BodyData>& bodies)
    : edges_(contactEdges(list,bodies)), islands_(edges_,bodies), group_(islands_.count()), contactGroup_(edges_.size()) {
    StepArray<size_t> items(islands_.count(),0);
    for (const auto& e:edges_) if (islands_.of(e.written)!=kShared) ++items[size_t(islands_.of(e.written))];
    for (size_t b=0; b<bodies.size(); ++b) if (islands_.of(int(b))!=kShared) ++items[size_t(islands_.of(int(b)))];
    size_t filled=0;
    for (size_t k=0; k<items.size(); ++k) {
        if (filled>=kMinItems) ++count_, filled=0;
        group_[k]=int(count_), filled+=items[k];
    }
    if (!items.empty()) ++count_;
    for (size_t i=0; i<edges_.size(); ++i) contactGroup_[i]=ofBody(edges_[i].written);
}

int IslandGroups::ofBody(int body) const {
    const int island=islands_.of(body);
    return island==kShared ? kShared : group_[size_t(island)];
}
} // namespace kp::boxstep
