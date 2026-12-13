#include "Recycle.h"
#include "ColorPass.h"
#include <algorithm>

namespace kp::boxstep {
namespace {
// Для сочленений используем строки Kinetica. Их импульс входит в те же скорости, что и контакт. Связи строятся по нынешним
// позам и заново после каждого сдвига тел (follow), как у быстрого шага (SoftStep.cpp, JointRows): построенные раз за кадр, они
// правили во всех подшагах одну и ту же ошибку положения начала кадра — разрыв маятника в окне 230 мм, цепи — метры.
class JointRows {
public:
    JointRows(const JointSet& joints, const std::vector<Body>& bodies, std::vector<std::vector<Real>>& memory)
        : joints_(joints), memory_(memory) {
        if (joints.empty()) return;
        posed_=bodies;
        scratch_.resize(bodies.size()), memory.resize(joints.size());
        for (size_t i=0;i<bodies.size();++i) {
            scratch_[i].inverseMass=bodies[i].mass.inverseMass;
            scratch_[i].inverseInertia=inverseInertiaInWorld(bodies[i]);
        }
        for (const Joint& joint:joints) members_.push_back(joint.a),members_.push_back(joint.b);
        std::sort(members_.begin(),members_.end());
        members_.erase(std::unique(members_.begin(),members_.end()),members_.end());
        build();
    }
    // Позы сочленённых тел — начало кадра плюс сдвиг решателя (publish), связи — заново по ним.
    void follow(const std::vector<Body>& bodies,const StepArray<FState>& states) {
        if (members_.empty()) return;
        for (const int b:members_) {
            Body& body=posed_[size_t(b)];
            body=bodies[size_t(b)];
            publish(body,states[size_t(b)]);
            scratch_[size_t(b)].inverseInertia=inverseInertiaInWorld(body);
        }
        build();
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
    void build() {
        links_.clear();
        for (size_t j=0;j<joints_.size();++j) {
            joints_[j].writeBonds(posed_,posed_,bonds_);
            if (memory_[j].size()!=bonds_.size()) memory_[j].assign(bonds_.size(),0);
            for (size_t k=0;k<bonds_.size();++k) if (!bonds_[k].idle) links_.emplace_back(&bonds_[k],1,scratch_,&memory_[j][k]);
        }
    }
    const JointSet& joints_;
    std::vector<std::vector<Real>>& memory_;
    std::vector<Body> posed_;  // тела по позам решателя — только сочленённые (members_) обновляются после сдвига
    std::vector<int> members_;
    std::vector<Bond> bonds_;
    StepArray<SoftJoint> links_;
    StepArray<SolverBody> scratch_;
};

bool avx2() {
#ifdef KP_BOX_W8
    return __builtin_cpu_supports("avx2");
#else
    return false;
#endif
}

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
               float(soft.contactDamping),float(soft.jointHertz),float(soft.jointDamping),float(soft.anchorTurn)}, states(bodies.size()),data(bodies.size()),observer(watch),schedule(graph) {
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
    // Решатель кадра — пачки по 8 или поштучный. Возвращает, нужен ли общий подшаг.
    bool build(bool avx2) {
#ifdef KP_BOX_W8
        if (avx2) wide=makeWide(list,schedule);
#endif
        if (!wide) prepareAllScalar(list);
        return markIslands();
    }
    // Тела островов решают их задания; общий подшаг нужен, если остались общие пачки или движущиеся тела.
    bool markIslands() {
        for (int b:schedule.islandBodies) data[size_t(b)].island=true;
        bool shared=schedule.sharedBatches>0;
        for (const auto& d:data) shared|=d.moving && !d.island;
        return shared;
    }
    // Группа островов целиком одним потоком: все n подшагов подряд, тот же порядок, что у общего подшага,
    // но без стадий между подшагами — у малых островов их синхронизация дороже счёта (Islands.h).
    void solveGroup(size_t k,const std::vector<Body>& bodies,float maxSpin,int n) {
        const auto& job=schedule.islands[k];
        const size_t first=k ? schedule.islands[k-1].bodyEnd : 0;
        const size_t begin=k ? schedule.islands[k-1].batchEnd : schedule.sharedBatches;
        const auto each=[&](const auto& act) {
            for (size_t i=first;i<job.bodyEnd;++i) act(size_t(schedule.islandBodies[i]));
        };
        for (int s=0;s<n;++s) {
            each([&](size_t b) { if (data[b].dynamic) integrateVelocity(states[b],data[b],bodies[b],step.h); });
            wide->solveRange(list,states,step,Pass::warm,begin,job.batchEnd);
            wide->solveRange(list,states,step,Pass::push,begin,job.batchEnd);
            each([&](size_t b) { integratePosition(states[b],step.h,maxSpin); });
            wide->solveRange(list,states,step,Pass::relax,begin,job.batchEnd);
        }
        if (list.bounce) for (int i=0;i<2;++i) wide->solveRange(list,states,step,Pass::bounce,begin,job.batchEnd);
    }
    void substep(const std::vector<Body>& bodies,JointRows& joints,float maxSpin,ColorPass& round) {
        round.move(data.size(),[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].dynamic && !data[i].island) integrateVelocity(states[i],data[i],bodies[i],step.h);
        });
        notify(observer,StepStage::Forces);
        joints.apply(states,Pass::warm,step); solve(Pass::warm,round);
        notify(observer,StepStage::WarmStart);
        joints.apply(states,Pass::push,step); solve(Pass::push,round);
        notify(observer,StepStage::Normals);
        if (wide) wide->move(states,data,step.h,maxSpin,round);
        else round.move(data.size(),[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) if (data[i].moving && !data[i].island) integratePosition(states[i],step.h,maxSpin);
        });
        notify(observer,StepStage::Motion);
        joints.follow(bodies,states);
        joints.apply(states,Pass::relax,step); solve(Pass::relax,round);
        notify(observer,StepStage::Friction);
    }
    void advance(const std::vector<Body>& bodies,JointRows& joints,float maxSpin,int n,bool shared,ColorPass round) {
        if (!schedule.islands.empty())
            round.jobs(Work::islands,schedule.islands.size(),[&](size_t k) { solveGroup(k,bodies,maxSpin,n); });
        // Наблюдатель по-прежнему видит пять стадий каждого подшага; время островов — в первой стадии «силы».
        if (!shared) {
            for (int i=0;i<n;++i)
                for (auto stage:{StepStage::Forces,StepStage::WarmStart,StepStage::Normals,StepStage::Motion,StepStage::Friction}) notify(observer,stage);
            return;
        }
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
        // Острова — только у широкого решателя и без сочленений: строки сочленений идут по всем телам сразу.
        updateSchedule(schedule_,frame.list,frame.data,last_,avx2() && joints.empty());
        const bool shared=frame.build(avx2());
        wideContacts_ = frame.wide ? frame.wide->wideContacts() : 0;
        notify(watch,StepStage::Contacts);
        const float maxSpin=0.25f*float(kPi)/float(dt);
        frame.advance(bodies,jointRows,maxSpin,n,shared,round);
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
