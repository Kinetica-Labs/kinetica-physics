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
    Frame(const std::vector<Body>& bodies,Vector3 gravity,const SoftStep& soft,float h,const StageObserver& watch,const ContactSchedule& graph,ColorPass round)
        : step{h,1.0f/h,float(soft.pushSpeed),float(soft.bounceSpeed),float(soft.rollingResistance),float(soft.contactHertz),
               float(soft.contactDamping),float(soft.jointHertz),float(soft.jointDamping)}, states(bodies.size()),data(bodies.size()),observer(watch),schedule(graph) {
        list.task=round.task;
        round.run(Work::properties,bodies.size(),kParallelBodies,32,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) {
                states[i].v=narrow(bodies[i].linearVelocity()), states[i].w=narrow(bodies[i].angularVelocity()), states[i].dq.w=1;
                data[i]=properties(bodies[i],gravity,h);
            }
        });
    }
    void solve(Pass phase,ColorPass& round) {
        if (wide) { wide->run(list,states,step,phase,round); return; }
        round.contacts(phase,schedule.scalarStages,schedule.scalarOrder.size(),[&](size_t begin,size_t end) {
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
    void advance(const std::vector<Body>& bodies,JointRows& joints,float maxSpin,int n,ColorPass round) {
        for (int i=0;i<n;++i) substep(bodies,joints,maxSpin,round);
        if (list.bounce) for (int i=0;i<2;++i) solve(Pass::bounce,round);
    }
    void finish(BoxShapePairs& geometry,std::vector<Body>& bodies,Vector3 gravity,Real dt) {
        // CCD читает позу своего тела и неизменяемые прокси соседей. Соседние
        // фильтры, массы и заданные скорости в publish не меняются.
        ColorPass{list.task}.run(Work::finalize,bodies.size(),kParallelBodies,32,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].moving) {
                auto& s=states[i];
                const auto q=s.dq;
                const Real fraction=data[i].dynamic ? geometry.finishMotion(int(i),bodies,real(s.dp),
                    {q.w,q.v.x,q.v.y,q.v.z},real(s.v),real(s.w),dt) : 1;
                if (fraction<1) restrictMotion(s,float(fraction),float(dt)*narrow(gravity));
                publish(bodies[i],s);
                if (list.task) geometry.markMotion(int(i),bodies[i]);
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
    const auto solve=[&](ColorPass round) {
        const ScopedFloatControl floatMode(FloatControl::read().flush());
        const StageObserver watch=floatMode.external(observer);
        Frame frame(bodies,gravity,soft,h,watch,schedule_,round);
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
        frame.advance(bodies,jointRows,maxSpin,n,round);
        if (frame.wide) frame.wide->finish(frame.list);
        store(frame.list,last_);
        frame.finish(geometry_,bodies,gravity,dt);
    };
    // Пул создаём до FTZ. При первом поиске число площадок ещё неизвестно.
    const bool parallel=pooled(bodies.size(),kParallelBodies) || geometry_.parallelSearch();
    const auto search=[&](ColorPass round) {
        gaps_.begin(bodies,last_.size());
        geometry_.collect(bodies,joints,last_,soft.edgeSlop,pairs,&empty_,&gaps_,round.task);
        notify(observer,StepStage::Pairs);
        if (!parallel && pooled(pairs.size(),kFirstColorContacts)) runSolver(solve);
        else solve(round);
    };
    if (parallel) runSolver(search);
    else search({});
    started_=true;
    notify(observer,StepStage::Memory);
}
void BoxStep::clear() {
    *this=BoxStep{};
}
} // namespace kp
