#pragma once
#include "AtomStateStream.h"
#include "collision/ReducePatch.h"
#include "threads/FloatEnvironment.h"
#include <world/World.h>
#ifdef KP_ATOM_PREPARED_COUNTS
#include "AtomLiveKeys.h"
#endif

namespace atomstudy {
inline V3 common(kp::Vector3 p) { return {p.x,p.y,p.z}; }
inline kp::Vector3 vector(V3 p) { return {p.x,p.y,p.z}; }

class KineticaInput {
    kp::World& m_world;
    std::vector<kp::Transform> m_origins;
    std::vector<kp::Body> m_before;
    File m_packing{nullptr,&std::fclose};
#ifdef KP_ATOM_PREPARED_COUNTS
    LiveKeys m_keys;
#endif
    int m_frame=0;
public:
    Ledger ledger;
    KineticaInput(kp::World& world,const SceneSpec& scene,int frames) : m_world(world),ledger(world.bodies().size(),frames) {
        size_t moving=0;
        for (size_t i=0; i<world.bodies().size(); ++i) {
            const auto& body=world.bodies()[i];
            moving+=!body.isStatic() || kp::isDriven(body);
            const auto& spec=scene.boxes.at(i);
            const auto q=spec.turn;
            m_origins.push_back({body.orientation.rotateInverse(vector(spec.at)-body.position),
                                body.orientation.conjugate()*kp::Quaternion{q.w,q.x,q.y,q.z}});
        }
        writeBodyCount(moving);
        if (const char* file=std::getenv("KP_ATOM_PACKING")) {
            m_packing=open(file,"w");
#ifdef KP_ATOM_PREPARED_COUNTS
            std::fputs("frame,patches,rows,wide_patches,scalar_patches,recycled,candidates,recycled_empty,reused_schedule,world_points_ms\n",m_packing.get());
#else
            std::fputs("frame,patches,rows,wide_patches,scalar_patches,recycled\n",m_packing.get());
#endif
        }
#ifdef KP_ATOM_PREPARED_COUNTS
        if (m_keys.enabled() && (!m_packing || !std::getenv("KP_FRAME_STAGES"))) throw std::runtime_error("Kinetica live keys require KP_ATOM_PACKING and KP_FRAME_STAGES");
#endif
    }
    State read(size_t i) const {
        const auto& b=m_world.bodies()[i];
        const auto offset=b.orientation.rotate(m_origins[i].position), w=b.angularVelocity();
        const auto q=b.orientation*m_origins[i].orientation;
        return {common(b.position+offset),{q.w,q.x,q.y,q.z},common(b.linearVelocity()+w.cross(offset)),common(w)};
    }
    void set(size_t i,const State& s) {
        auto& b=m_world.body(kp::BodyId(int(i)));
        b.orientation=kp::Quaternion{s.turn.w,s.turn.x,s.turn.y,s.turn.z}*m_origins[i].orientation.conjugate();
        const auto offset=b.orientation.rotate(m_origins[i].position), w=vector(s.w);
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
#ifdef KP_ATOM_PREPARED_COUNTS
        if (m_keys.enabled()) m_before=m_world.bodies();
#else
        if (m_packing) m_before=m_world.bodies();
#endif
    }
#ifdef KP_ATOM_PREPARED_COUNTS
    std::pair<int,int> count() {
        const auto& step=kp::StepObserver::boxStep(m_world);
        const int patches=step.solvedContacts(), points=step.solvedPoints(), wide=step.wideContacts();
        if (!m_packing) return {patches,points};
        const auto start=Clock::now();
        const auto& pairs=kp::StepObserver::contactPairs(m_world);
        const double observeMs=milliseconds(start);
        const auto recycled=std::count_if(pairs.begin(),pairs.end(),[](const auto& p){return p.recycledIndex>=0;});
        if (m_keys.enabled()) writeKeys(pairs,patches,points);
        if (wide>patches || recycled>patches || std::fprintf(m_packing.get(),"%d,%d,%d,%d,%d,%d,%zu,%d,%d,%.9f\n",
            m_frame++,patches,points,wide,patches-wide,int(recycled),pairs.size(),step.recycledEmpty(),int(step.reusedSchedule()),observeMs)<0)
            throw std::runtime_error("invalid Kinetica prepared counts");
        return {patches,points};
    }
#else
    // a378c2e вызывает ту же vertices в начале кадра. Полный многоугольник может дать меньше четырёх строк.
    std::pair<int,int> count() {
        if (!m_packing) return {};
        const kp::boxstep::ScopedFloatControl control(kp::boxstep::FloatControl::read().flush());
        const kp::StepMemory arena;
        int patches=0,points=0,recycled=0;
        for (const auto& pair:kp::StepObserver::contactPairs(m_world)) {
            const auto rows=kp::boxstep::vertices(pair,m_before).count;
            if (!rows) continue;
            ++patches; points+=rows; recycled+=pair.recycledIndex>=0;
        }
        const int wide=kp::StepObserver::boxStep(m_world).wideContacts();
        if (wide>patches || std::fprintf(m_packing.get(),"%d,%d,%d,%d,%d,%d\n",m_frame++,patches,points,wide,patches-wide,recycled)<0)
            throw std::runtime_error("invalid Kinetica packet counts");
        return {patches,points};
    }
#endif
    void finish() {
        ledger.finish();
        if (m_packing && std::fclose(m_packing.release())!=0) throw std::runtime_error("failed closing packet counts");
#ifdef KP_ATOM_PREPARED_COUNTS
        m_keys.finish();
#endif
    }
#ifdef KP_ATOM_PREPARED_COUNTS
private:
    void writeKeys(const std::vector<kp::ContactPair>& pairs,int patches,int points) {
        const kp::boxstep::ScopedFloatControl control(kp::boxstep::FloatControl::read().flush());
        const kp::StepMemory arena;
        int n=0, rows=0;
        for (const auto& pair:pairs) {
            const auto picked=kp::boxstep::vertices(pair,m_before);
            if (!picked.count) continue;
            int deepest=picked.ids[0];
            for (int i=1;i<picked.count;++i) {
                const int id=picked.ids[i];
                if (pair.manifold.points[id].separation<pair.manifold.points[deepest].separation) deepest=id;
            }
            const auto& witness=pair.manifold.points[deepest];
            m_keys.patch(m_frame,{pair.a,pair.partA},{pair.b,pair.partB},picked.count,witness.id,witness.separation,
                        common(pair.manifold.normal),pair.recycledIndex>=0,-1);
            ++n; rows+=picked.count;
        }
        if (n!=patches || rows!=points) throw std::runtime_error("live Kinetica keys differ from the prepared constraints");
    }
#endif
};
} // namespace atomstudy
