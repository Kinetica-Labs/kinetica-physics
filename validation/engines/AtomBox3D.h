#pragma once
#include "AtomStateStream.h"
#include <box3d/box3d.h>
#ifdef KP_ATOM_PREPARED_COUNTS
#include "AtomLiveKeys.h"
#include <set>
#endif

namespace atomstudy {
template<class V> inline V3 vector(V v) { return {v.x,v.y,v.z}; }
inline b3Vec3 narrow(V3 v) { return {float(v.x),float(v.y),float(v.z)}; }
class BoxInput {
    const std::vector<b3BodyId>& m_ids;
#ifdef KP_ATOM_PREPARED_COUNTS
    LiveKeys m_keys;
    std::map<int,std::pair<int,int>> m_parts;
    int m_frame=0;
#endif
public:
    Ledger ledger;
    BoxInput(const std::vector<b3BodyId>& ids,int frames) : m_ids(ids),ledger(ids.size(),frames) {
        size_t moving=0;
        for (const auto id : ids) moving+=b3Body_GetType(id)!=b3_staticBody;
        writeBodyCount(moving);
#ifdef KP_ATOM_PREPARED_COUNTS
        if (m_keys.enabled()) indexParts();
#endif
    }
    State read(size_t i) const {
        const auto id=m_ids[i];
        const auto p=vector(b3Body_GetPosition(id)), c=vector(b3Body_GetWorldCenter(id));
        const auto q=b3Body_GetRotation(id);
        const auto w=vector(b3Body_GetAngularVelocity(id)), v=vector(b3Body_GetLinearVelocity(id));
        return {p,{q.s,q.v.x,q.v.y,q.v.z},v+cross(w,p-c),w};
    }
    void set(size_t i,const State& s) {
        const auto id=m_ids[i];
        const auto& q=s.turn;
        b3Pos p{};
        p.x=decltype(p.x)(s.at.x); p.y=decltype(p.y)(s.at.y); p.z=decltype(p.z)(s.at.z);
        b3Body_SetTransform(id,p,{{float(q.x),float(q.y),float(q.z)},float(q.w)});
        if (b3Body_GetType(id)==b3_staticBody) return;
        const auto c=vector(b3Body_GetWorldCenter(id));
        b3Body_SetLinearVelocity(id,narrow(s.v+cross(s.w,c-s.at)));
        b3Body_SetAngularVelocity(id,narrow(s.w));
    }
    void before() {
        ledger.before([&](size_t i){return read(i);},[&](size_t i,const State& s){set(i,s);});
    }
#ifdef KP_ATOM_PREPARED_COUNTS
    void after() {
        if (!m_keys.enabled()) return;
        std::set<int> visited;
        std::vector<b3ContactData> contacts;
        for (auto id:m_ids) {
            contacts.resize(size_t(b3Body_GetContactCapacity(id)));
            const int n=b3Body_GetContactData(id,contacts.data(),int(contacts.size()));
            for (int i=0;i<n;++i) if (visited.insert(contacts[i].contactId.index1).second) writeContact(contacts[i]);
        }
        ++m_frame;
    }
    void finish() { ledger.finish(); m_keys.finish(); }
private:
    void indexParts() {
        std::vector<b3ShapeId> shapes;
        for (size_t body=0;body<m_ids.size();++body) {
            shapes.resize(size_t(b3Body_GetShapeCount(m_ids[body])));
            const int n=b3Body_GetShapes(m_ids[body],shapes.data(),int(shapes.size()));
            if (size_t(n)!=shapes.size()) throw std::runtime_error("incomplete native shape index");
            // Все формы созданы последовательно в порядке hulls, затем balls; удалений нет.
            std::sort(shapes.begin(),shapes.end(),[](auto a,auto b){return a.index1<b.index1;});
            for (int p=0;p<n;++p) m_parts.emplace(shapes[p].index1,std::make_pair(int(body),p));
        }
    }
    void writeContact(const b3ContactData& c) {
        if (c.manifoldCount>1) throw std::runtime_error("live shape-pair keys require convex contacts");
        if (!c.manifoldCount || !c.manifolds[0].pointCount) return;
        const auto& m=c.manifolds[0];
        const auto* p=std::min_element(m.points,m.points+m.pointCount,
                                      [](const auto& a,const auto& b){return a.separation<b.separation;});
        m_keys.patch(m_frame,m_parts.at(c.shapeIdA.index1),m_parts.at(c.shapeIdB.index1),m.pointCount,
                    p->featureId,p->separation,vector(m.normal),-1,int(p->persisted));
    }
#endif
};
} // namespace atomstudy
