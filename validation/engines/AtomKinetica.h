#pragma once
#include "AtomStateStream.h"
#include "ReducePatch.h"
#include "FloatEnvironment.h"
#include <world/World.h>

namespace atomstudy {
inline V3 common(kp::Vector3 p) { return {p.x,p.y,p.z}; }
inline kp::Vector3 vector(V3 p) { return {p.x,p.y,p.z}; }

class KineticaInput {
    kp::World& world_;
    std::vector<kp::Transform> origins_;
    std::vector<kp::Body> before_;
    File packing_{nullptr,&std::fclose};
    int frame_=0;
public:
    Ledger ledger;
    KineticaInput(kp::World& world,const SceneSpec& scene,int frames) : world_(world),ledger(world.bodies().size(),frames) {
        size_t moving=0;
        for (size_t i=0; i<world.bodies().size(); ++i) {
            const auto& body=world.bodies()[i];
            moving+=!body.isStatic() || kp::isDriven(body);
            const auto& spec=scene.boxes.at(i);
            const auto q=spec.turn;
            origins_.push_back({body.orientation.rotateInverse(vector(spec.at)-body.position),
                                body.orientation.conjugate()*kp::Quaternion{q.w,q.x,q.y,q.z}});
        }
        writeBodyCount(moving);
        if (const char* file=std::getenv("KP_ATOM_PACKING")) {
            packing_=open(file,"w");
            std::fputs("frame,patches,rows,wide_patches,scalar_patches,recycled\n",packing_.get());
        }
    }
    State read(size_t i) const {
        const auto& b=world_.bodies()[i];
        const auto offset=b.orientation.rotate(origins_[i].position), w=b.angularVelocity();
        const auto q=b.orientation*origins_[i].orientation;
        return {common(b.position+offset),{q.w,q.x,q.y,q.z},common(b.linearVelocity()+w.cross(offset)),common(w)};
    }
    void set(size_t i,const State& s) {
        auto& b=world_.body(kp::BodyId(int(i)));
        b.orientation=kp::Quaternion{s.turn.w,s.turn.x,s.turn.y,s.turn.z}*origins_[i].orientation.conjugate();
        const auto offset=b.orientation.rotate(origins_[i].position), w=vector(s.w);
        b.position=vector(s.at)-offset;
        const auto v=vector(s.v)-w.cross(offset);
        if (b.isStatic()) { b.drivenVelocity=v; b.drivenSpin=w; return; }
        b.linearMomentum=(1/b.mass.inverseMass)*v;
        const auto omega=b.orientation.rotateInverse(w), inv=b.mass.inverseInertia;
        const kp::Vector3 local{inv.x>0 ? omega.x/inv.x : 0,inv.y>0 ? omega.y/inv.y : 0,inv.z>0 ? omega.z/inv.z : 0};
        b.angularMomentum=b.orientation.rotate(local);
    }
    void before() {
        ledger.before([&](size_t i){return read(i);},[&](size_t i,const State& s){set(i,s);});
        if (packing_) before_=world_.bodies();
    }
    // a378c2e вызывает ту же vertices в начале кадра. Полный многоугольник может дать меньше четырёх строк.
    std::pair<int,int> count() {
        if (!packing_) return {};
        const kp::boxstep::ScopedFloatControl control(kp::boxstep::FloatControl::read().flush());
        const kp::StepMemory arena;
        int patches=0,points=0,recycled=0;
        for (const auto& pair:kp::StepObserver::contactPairs(world_)) {
            const auto rows=kp::boxstep::vertices(pair,before_).count;
            if (!rows) continue;
            ++patches; points+=rows; recycled+=pair.recycledIndex>=0;
        }
        const int wide=kp::StepObserver::boxStep(world_).wideContacts();
        if (wide>patches || std::fprintf(packing_.get(),"%d,%d,%d,%d,%d,%d\n",frame_++,patches,points,wide,patches-wide,recycled)<0)
            throw std::runtime_error("invalid Kinetica packet counts");
        return {patches,points};
    }
    void finish() {
        ledger.finish();
        if (packing_ && std::fclose(packing_.release())!=0) throw std::runtime_error("failed closing packet counts");
    }
};
} // namespace atomstudy
