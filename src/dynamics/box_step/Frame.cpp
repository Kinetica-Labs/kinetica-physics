#include "Recycle.h"
#include "ColorPass.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
// Для сочленений используем строки Kinetica. Их импульс входит в те же скорости, что и контакт.
class JointRows {
public:
    JointRows(const JointSet& joints, const std::vector<Body>& bodies, std::vector<std::vector<Real>>& memory) {
        if (joints.empty()) return;
        scratch_.resize(bodies.size()), memory.resize(joints.size());
        for (size_t i=0;i<bodies.size();++i) {
            scratch_[i].inverseMass=bodies[i].mass.inverseMass;
            scratch_[i].inverseInertia=inverseInertiaInWorld(bodies[i]);
        }
        std::vector<Bond> bonds;
        for (size_t j=0;j<joints.size();++j) {
            joints[j].writeBonds(bodies,bodies,bonds);
            if (memory[j].size()!=bonds.size()) memory[j].assign(bonds.size(),0);
            for (size_t k=0;k<bonds.size();++k) if (!bonds[k].idle) links_.emplace_back(&bonds[k],1,scratch_,&memory[j][k]);
        }
    }
    void apply(StepArray<FState>& states,Pass pass,const Step& s) {
        if (links_.empty()) return;
        for (size_t i=0;i<states.size();++i) scratch_[i].v=real(states[i].v),scratch_[i].w=real(states[i].w);
        const auto soft=Softness::make(std::min(s.jointHz,0.25f*s.invH),s.jointDamping,s.h);
        for (auto& link:links_) {
            if (pass==Pass::warm) link.warmStart(scratch_);
            else link.solve(scratch_,pass==Pass::push,s.h,soft,s.pushSpeed);
        }
        for (size_t i=0;i<states.size();++i) states[i].v=narrow(scratch_[i].v),states[i].w=narrow(scratch_[i].w);
    }
private:
    StepArray<SoftJoint> links_;
    StepArray<SolverBody> scratch_;
};

struct Frame {
    Step step;
    StepArray<FState> states;
    StepArray<BodyData> data;
    PairList list;
    std::unique_ptr<WideSolver> wide;
    const StageObserver& observer;
    const ContactSchedule& schedule;
    Frame(const std::vector<Body>& bodies,Vector3 gravity,const SoftStep& soft,float h,const StageObserver& watch,const ContactSchedule& graph)
        : step{h,1.0f/h,float(soft.pushSpeed),float(soft.bounceSpeed),float(soft.rollingResistance),float(soft.contactHertz),
               float(soft.contactDamping),float(soft.jointHertz),float(soft.jointDamping)}, states(bodies.size()),data(bodies.size()),observer(watch),schedule(graph) {
        ranges(bodies.size(),kParallelBodies,32,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) {
                states[i].v=narrow(bodies[i].linearVelocity()), states[i].w=narrow(bodies[i].angularVelocity()), states[i].dq.w=1;
                data[i]=properties(bodies[i],gravity,h);
            }
        });
    }
    void solve(Pass phase,ColorPass& round) {
        if (wide) { wide->run(list,states,step,phase,round); return; }
        round.contacts(schedule.scalarStages,schedule.scalarOrder.size(),[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) scalarPass(list.scalar[schedule.scalarOrder[i]],states,step,phase);
        });
    }
    void substep(const std::vector<Body>& bodies,JointRows& joints,float maxSpin,ColorPass& round) {
        round.move(data.size(),[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].dynamic) integrateVelocity(states[i],data[i],bodies[i],step.h);
        });
        notify(observer,StepStage::Forces);
        joints.apply(states,Pass::warm,step); solve(Pass::warm,round);
        notify(observer,StepStage::WarmStart);
        joints.apply(states,Pass::push,step); solve(Pass::push,round);
        notify(observer,StepStage::Normals);
        if (wide) wide->move(states,data,step.h,maxSpin,round);
        else round.move(data.size(),[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].moving) integratePosition(states[i],step.h,maxSpin);
        });
        notify(observer,StepStage::Motion);
        joints.apply(states,Pass::relax,step); solve(Pass::relax,round);
        notify(observer,StepStage::Friction);
    }
    void advance(const std::vector<Body>& bodies,JointRows& joints,float maxSpin,int n,bool freeOfJoints) {
        const size_t colors=wide ? schedule.packetStages.size() : schedule.scalarStages.size();
        const auto integrate=[&](ColorPass round,int steps,bool bounce) {
            for (int i=0;i<steps;++i) substep(bodies,joints,maxSpin,round);
            if (bounce) for (int i=0;i<2;++i) solve(Pass::bounce,round);
        };
        if (observer || !freeOfJoints || !colors || WorkerPool::shared().threads()==1) return integrate({},n,list.bounce);
        // На подшаг две стадии движения и три прохода по цветам.
        // Восстановление при ударе идёт дважды после последнего подшага.
        while (n>0) {
            const int steps=std::min(n,8);
            n-=steps;
            const bool bounce=!n && list.bounce;
            StepMemory::Scope scope;
            StepArray<ColorProgress> progress((2+3*colors)*steps+(bounce ? 2*colors : 0));
            dispatch(size_t(WorkerPool::shared().threads()),[&](size_t) {
                integrate({progress.data()},steps,bounce);
            });
        }
    }
    void finish(BoxShapePairs& geometry,std::vector<Body>& bodies,Vector3 gravity,Real dt) {
        // CCD читает позу своего тела и неизменяемые прокси соседей. Соседние
        // фильтры, массы и заданные скорости в publish не меняются.
        ranges(bodies.size(),kParallelBodies,16,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].moving) {
                auto& s=states[i];
                const auto q=s.dq;
                const Real fraction=data[i].dynamic ? geometry.finishMotion(int(i),bodies,real(s.dp),
                    {q.w,q.v.x,q.v.y,q.v.z},real(s.v),real(s.w),dt) : 1;
                if (fraction<1) restrictMotion(s,float(fraction),float(dt)*narrow(gravity));
                publish(bodies[i],s);
            }
        });
    }
};
} // namespace
} // namespace kp::boxstep

namespace kp {
void BoxStep::run(std::vector<Body>& bodies,const JointSet& joints,Vector3 gravity,Real dt,const SoftStep& soft,
                  std::vector<ContactPair>& pairs,const StageObserver& observer) {
    if (!(dt>0)) return;
    StageObserver watch;
    if (observer) watch=[&](StepStage stage) {
        if (stage==StepStage::Pairs) observe(pairs);
        observer(stage);
    };
    runFrame(bodies,joints,gravity,dt,soft,pairs,watch);
    observe(pairs);
}

void BoxStep::runFrame(std::vector<Body>& bodies,const JointSet& joints,Vector3 gravity,Real dt,const SoftStep& soft,
                       std::vector<ContactPair>& pairs,const StageObserver& observer) {
    using namespace boxstep;
    if (!(dt>0)) return;
    const int n=std::max(1,soft.substeps);
    const float h=float(dt)/float(n);
    gaps_.begin(bodies,last_.size());
    geometry_.collect(bodies, joints, last_, soft.edgeSlop, pairs, &empty_, &gaps_);
    notify(observer,StepStage::Pairs);
    // При первом пуске потоки наследуют режим вызывающего до включения FTZ.
    if (bodies.size()>=kParallelBodies || pairs.size()>=std::min(kParallelContacts,kFirstColorContacts))
        WorkerPool::shared();
    const ScopedFloatControl floatMode(FloatControl::read().flush());
    const StageObserver watch = floatMode.external(observer);
    Frame frame(bodies,gravity,soft,h,watch,schedule_);
    JointRows jointRows(joints,bodies,jointImpulses_);
    prepare(frame.list,pairs,bodies,frame.data,frame.states,last_,next_,frame.step,gaps_,1);
    updateSchedule(schedule_,frame.list,frame.data,last_);
#ifdef KP_BOX_W8
    if (__builtin_cpu_supports("avx2")) frame.wide=makeWide(frame.list,schedule_);
#endif
    if (!frame.wide) prepareAllScalar(frame.list);
    wideContacts_ = frame.wide ? frame.wide->wideContacts() : 0;
    notify(watch,StepStage::Contacts);
    const float maxSpin=0.25f*float(kPi)/float(dt);
    frame.advance(bodies,jointRows,maxSpin,n,joints.empty());
    if (frame.wide) frame.wide->finish(frame.list);
    store(frame.list,last_);
    frame.finish(geometry_,bodies,gravity,dt);
    started_=true;
    notify(watch,StepStage::Memory);
}
void BoxStep::clear() {
    *this=BoxStep{};
}
} // namespace kp
