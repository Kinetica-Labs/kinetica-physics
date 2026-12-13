#include "ContactKernel.h"
#include "ContactMasses.h"
#include "../body/PoseIntegration.h"
#include "../threads/ColorPass.h"
#include <algorithm>
#include <cstring>

namespace kp::boxstep {
namespace {
using Row=std::array<FloatLane8,8>;
using Indices=std::array<int,8>;

KP_CONTACT_INLINE Row transpose(const Row& d) {
    Row p, q, result;
    for (int i=0;i<8;i+=2) {
        p[i]=_mm256_unpacklo_ps(d[i],d[i+1]); p[i+1]=_mm256_unpackhi_ps(d[i],d[i+1]);
    }
    for (int j=0;j<8;j+=4) {
        q[j]=_mm256_shuffle_ps(p[j],p[j+2],0x44); q[j+1]=_mm256_shuffle_ps(p[j],p[j+2],0xee);
        q[j+2]=_mm256_shuffle_ps(p[j+1],p[j+3],0x44); q[j+3]=_mm256_shuffle_ps(p[j+1],p[j+3],0xee);
    }
    for (int k=0;k<4;++k) {
        result[k]=_mm256_permute2f128_ps(q[k],q[k+4],0x20);
        result[k+4]=_mm256_permute2f128_ps(q[k],q[k+4],0x31);
    }
    return result;
}
static_assert(offsetof(BodyState,v)==0 && offsetof(BodyState,w)==16);
// Скорости и поза записывают нули в те же поля, что и конструктор состояния.
static_assert(offsetof(BodyState,padV)==12 && offsetof(BodyState,padW)==28 && offsetof(BodyState,padP)==44);
static_assert(BodyState{}.padV==0 && BodyState{}.padW==0 && BodyState{}.padP==0);
static_assert(sizeof(BodyState)==16*sizeof(float) && offsetof(BodyState,deltaPosition)==32 && offsetof(BodyState,deltaRotation)==48);
static_assert(std::is_trivially_copyable_v<BodyState> && alignof(BodyState)>=alignof(FloatLane8));

// У тела два блока по 32 байта: скорости и приращения позы. Постоянные номера
// полос позволяют передать блоки в транспонирование без копии массива на стеке.
template<size_t offset>
KP_CONTACT_INLINE Row gatherBlock(const StepArray<BodyState>& states,const Indices& ids) {
    static_assert(offset+sizeof(FloatLane8)<=sizeof(BodyState));
    const auto load=[&](int lane) {
        FloatLane8 block;
        const auto* bytes=reinterpret_cast<const unsigned char*>(&states[ids[lane]]);
        std::memcpy(&block,bytes+offset,sizeof(block));
        return block;
    };
    return transpose({load(0),load(1),load(2),load(3),load(4),load(5),load(6),load(7)});
}

template<bool placementNeeded>
KP_CONTACT_INLINE State<FloatLane8> gather(const StepArray<BodyState>& states,const Indices& ids) {
    const Row velocity=gatherBlock<0>(states,ids);
    State<FloatLane8> s{};
    s.v={velocity[0],velocity[1],velocity[2]}, s.w={velocity[4],velocity[5],velocity[6]};
    if constexpr (placementNeeded) {
        const Row placement=gatherBlock<offsetof(BodyState,deltaPosition)>(states,ids);
        s.deltaPosition={placement[0],placement[1],placement[2]}, s.deltaRotation={{placement[4],placement[5],placement[6]},placement[7]};
    }
    return s;
}
KP_CONTACT_INLINE void scatter(StepArray<BodyState>& states,const Indices& ids,const State<FloatLane8>& s,unsigned dynamic) {
    if (dynamic==0) return;
    const Row v=transpose({s.v.x,s.v.y,s.v.z,FloatLane8{},s.w.x,s.w.y,s.w.z,FloatLane8{}});
    const auto store=[&](int k) {
        std::memcpy(static_cast<void*>(&states[ids[k]]),&v[k],sizeof(FloatLane8));
    };
    if (dynamic==255) {
        store(0); store(1); store(2); store(3);
        store(4); store(5); store(6); store(7);
        return;
    }
    for (int k=0;k<8;++k) if (dynamic&(1u<<k)) store(k);
}

// Восемь соседних тел двигаются независимо, в порядке номеров.
void moveEight(StepArray<BodyState>& states,int i,float h,float maxSpin) {
    const Indices ids{i,i+1,i+2,i+3,i+4,i+5,i+6,i+7};
    auto s=gather<true>(states,ids);
    if (advancePose(s,h,maxSpin)) scatter(states,ids,s,255);
    const Row pose=transpose({s.deltaPosition.x,s.deltaPosition.y,s.deltaPosition.z,FloatLane8{},s.deltaRotation.v.x,s.deltaRotation.v.y,s.deltaRotation.v.z,s.deltaRotation.w});
    for (int lane=0;lane<8;++lane) {
        auto* bytes=reinterpret_cast<unsigned char*>(&states[i+lane]);
        std::memcpy(bytes+offsetof(BodyState,deltaPosition),&pose[lane],sizeof(FloatLane8));
    }
}

template<class S,class W> void pack(W& dst, const std::array<const S*,8>& src) {
    static_assert(std::is_trivially_copyable_v<S> && std::is_trivially_copyable_v<W> && sizeof(W)==8*sizeof(S));
    static_assert(sizeof(S)%sizeof(float)==0 && sizeof(Row)==8*sizeof(FloatLane8));
    auto* to = reinterpret_cast<unsigned char*>(&dst);
    size_t offset = 0;
    for (; offset+sizeof(FloatLane8)<=sizeof(S); offset+=sizeof(FloatLane8)) {
        Row tile;
        for (int k=0;k<8;++k)
            std::memcpy(&tile[k],reinterpret_cast<const unsigned char*>(src[k])+offset,sizeof(FloatLane8));
        const Row columns=transpose(tile);
        std::memcpy(to+8*offset,columns.data(),sizeof(columns));
    }
    for (;offset<sizeof(S);offset+=sizeof(float)) {
        std::array<float,8> column;
        for (int k=0;k<8;++k)
            std::memcpy(&column[k],reinterpret_cast<const unsigned char*>(src[k])+offset,sizeof(float));
        std::memcpy(to+8*offset,column.data(),sizeof(column));
    }
}
static_assert(sizeof(PatchMaterial<float>)==21*sizeof(float) && sizeof(WarmLoad<float>)==10*sizeof(float));

unsigned packBodies(Symmetric<FloatLane8>& inertia, FloatLane8& invMass, const Indices& ids, const BodySolverData* data) {
    static_assert(offsetof(BodySolverData,inverseInertia)==0 && offsetof(BodySolverData,invMass)==6*sizeof(float));
    Row rows;
    for (int k=0; k<8; ++k) std::memcpy(&rows[k],&data[ids[k]],sizeof(FloatLane8));
    const Row columns=transpose(rows);
    inertia={columns[0],columns[1],columns[2],columns[3],columns[4],columns[5]};
    invMass=columns[6];
    return unsigned(_mm256_movemask_ps(_mm256_cmp_ps(invMass,_mm256_setzero_ps(),_CMP_GT_OQ)));
}

void packPoint(Point<FloatLane8>& out, const std::array<const ContactConstraint*,8>& contacts, int i) {
    Row rows;
    for (int k=0; k<8; ++k) {
        const auto point=contacts[k]->point(i);
        static_assert(std::is_trivially_copyable_v<decltype(point)> && sizeof(point)==sizeof(FloatLane8));
        std::memcpy(&rows[k],&point,sizeof(point));
    }
    const Row columns=transpose(rows);
    out.a={columns[0],columns[1],columns[2]}, out.b={columns[3],columns[4],columns[5]};
    out.separation=columns[6], out.approach=columns[7];
}

struct Packet {
    Patch<FloatLane8> p;
    Load<FloatLane8> l;
    Indices a{},b{},contact{};
    unsigned writeA{},writeB{};
    int count{},live{};
    void prepare(const Batch& batch, const PairList& list) {
        live=batch.count;
        contact=batch.contact;
        // Заполняем остаток допустимым входом. Из повторных полос ничего не записываем.
        std::fill(contact.begin()+live,contact.end(),contact[live-1]);
        std::array<const ContactConstraint*,8> inputs;
        std::array<const PatchMaterial<float>*,8> materials;
        std::array<const WarmLoad<float>*,8> loads;
        FloatLane8 counts;
        for (int k=0; k<8; ++k) {
            const auto& c=list.contacts[contact[k]];
            a[k]=c.a, b[k]=c.b;
            count=std::max(count,c.count), counts[k]=float(c.count);
            inputs[k]=&c, materials[k]=&c.patch, loads[k]=&c.load;
        }
        writeA=packBodies(p.ia,p.ma,a,list.bodies), writeB=packBodies(p.ib,p.mb,b,list.bodies);
        const unsigned mask=(1u<<live)-1;
        writeA&=mask, writeB&=mask;
        pack(static_cast<PatchMaterial<FloatLane8>&>(p),materials);
        for (int i=0; i<count; ++i) packPoint(p.points[i],inputs,i);
        pack(static_cast<WarmLoad<FloatLane8>&>(l),loads);
        prepareMasses(p,counts,count);
    }
    void store(PairList& list) const {
        const auto* from=reinterpret_cast<const unsigned char*>(static_cast<const WarmLoad<FloatLane8>*>(&l));
        Row columns;
        std::memcpy(columns.data(),from,sizeof(columns));
        const Row rows=transpose(columns);
        for (int k=0; k<live; ++k) {
            auto* to=reinterpret_cast<unsigned char*>(&list.contacts[contact[k]].load);
            std::memcpy(to,&rows[k],sizeof(FloatLane8));
            for (size_t j=sizeof(FloatLane8); j<sizeof(WarmLoad<float>); j+=sizeof(float))
                std::memcpy(to+j,from+8*j+k*sizeof(float),sizeof(float));
        }
    }
    template<Pass phase> void solve(StepArray<BodyState>& states,const Step& s) {
        auto sa=gather<phase!=Pass::warm>(states,a), sb=gather<phase!=Pass::warm>(states,b);
        kernel<phase>(p,l,sa,sb,s,count);
        scatter(states,a,sa,writeA), scatter(states,b,sb,writeB);
    }
};
class PackedSolver final : public WideSolver {
public:
    PackedSolver(PairList& list, const ContactSchedule& graph) : m_packets(graph.packets), m_graph(graph) {
        m_wideContacts=int(list.contacts.size()-graph.scalars);
        list.scalar.resize(graph.scalars);
        const auto minimum=list.contacts.size()<kParallelContacts ? graph.batches.size()+1 : kParallelPackets;
        ColorPass{list.task}.run(Work::pack,graph.batches.size(),minimum,4,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) {
                const Batch& batch=graph.batches[i];
                if (batch.packet>=0) m_packets.make(size_t(batch.packet)).prepare(batch,list);
                else for (int k=0;k<batch.count;++k) prepareScalar(list,batch.contact[k],batch.scalar+k);
            }
        });
    }
    int wideContacts() const override { return m_wideContacts; }
    void run(PairList& l, StepArray<BodyState>& b,const Step& s,Pass p,ColorPass& round) override {
        switch (p) {
        case Pass::warm: pass<Pass::warm>(l,b,s,round); break;
        case Pass::push: pass<Pass::push>(l,b,s,round); break;
        case Pass::relax: pass<Pass::relax>(l,b,s,round); break;
        case Pass::bounce: pass<Pass::bounce>(l,b,s,round); break;
        }
    }
    void solveRange(PairList& l, StepArray<BodyState>& b, const Step& s, Pass p, size_t begin, size_t end) override {
        switch (p) {
        case Pass::warm: solveBatches<Pass::warm>(l,b,s,begin,end); break;
        case Pass::push: solveBatches<Pass::push>(l,b,s,begin,end); break;
        case Pass::relax: solveBatches<Pass::relax>(l,b,s,begin,end); break;
        case Pass::bounce: solveBatches<Pass::bounce>(l,b,s,begin,end); break;
        }
    }
    void move(StepArray<BodyState>& states,const StepArray<BodySolverData>& data,float h,float maxSpin,ColorPass& round) override {
        round.move(data.size(),[&](size_t i,size_t last) {
            while (i<last) {
                if (!data[i].moving || data[i].island) { ++i; continue; }
                size_t end=i+1;
                while (end<last && data[end].moving && !data[end].island) ++end;
                for (;i+8<=end;i+=8) moveEight(states,int(i),h,maxSpin);
                for (;i<end;++i) integratePosition(states[i],h,maxSpin);
            }
        });
    }
    void finish(PairList& list) override {
        const auto minimum=list.contacts.size()<kParallelContacts ? m_packets.size()+1 : kParallelPackets;
        ColorPass{list.task}.run(Work::unpack,m_packets.size(),minimum,8,[&](size_t begin,size_t end) {
            for (size_t i=begin;i<end;++i) m_packets[i].store(list);
        });
    }
private:
    int m_wideContacts{};
    RawArray<Packet> m_packets;
    const ContactSchedule& m_graph;
    template<Pass phase> void solveBatches(PairList& list, StepArray<BodyState>& states, const Step& step, size_t begin, size_t end) {
        for (size_t i=begin;i<end;++i) {
            const auto& batch=m_graph.batches[i];
            if (batch.packet>=0) m_packets[size_t(batch.packet)].solve<phase>(states,step);
            else for (int k=0;k<batch.count;++k) scalarKernel<phase>(list.scalar[size_t(batch.scalar+k)],states,step);
        }
    }
    template<Pass phase> void pass(PairList& list, StepArray<BodyState>& states, const Step& step,ColorPass& round) {
        round.contacts(phase,m_graph.packetStages,m_graph.sharedBatches,[&](size_t begin,size_t end) {
            solveBatches<phase>(list,states,step,begin,end);
        });
    }
};
} // namespace

std::unique_ptr<WideSolver> makeWide(PairList& list, const ContactSchedule& graph) { return std::make_unique<PackedSolver>(list, graph); }
} // namespace kp::boxstep
