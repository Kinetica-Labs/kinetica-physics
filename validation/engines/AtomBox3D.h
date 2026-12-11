#pragma once
#include "AtomStateStream.h"
#include <box3d/box3d.h>

namespace atomstudy {
template<class V> inline V3 vector(V v) { return {v.x,v.y,v.z}; }
inline b3Vec3 narrow(V3 v) { return {float(v.x),float(v.y),float(v.z)}; }
class BoxInput {
    const std::vector<b3BodyId>& ids_;
public:
    Ledger ledger;
    BoxInput(const std::vector<b3BodyId>& ids,int frames) : ids_(ids),ledger(ids.size(),frames) {
        size_t moving=0;
        for (const auto id : ids) moving+=b3Body_GetType(id)!=b3_staticBody;
        writeBodyCount(moving);
    }
    State read(size_t i) const {
        const auto id=ids_[i];
        const auto p=vector(b3Body_GetPosition(id)), c=vector(b3Body_GetWorldCenter(id));
        const auto q=b3Body_GetRotation(id);
        const auto w=vector(b3Body_GetAngularVelocity(id)), v=vector(b3Body_GetLinearVelocity(id));
        return {p,{q.s,q.v.x,q.v.y,q.v.z},v+cross(w,p-c),w};
    }
    void set(size_t i,const State& s) {
        const auto id=ids_[i];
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
};
} // namespace atomstudy
