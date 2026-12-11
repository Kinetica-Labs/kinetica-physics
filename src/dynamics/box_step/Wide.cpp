#include "ContactKernel.h"
#include "PacketOrder.h"
#include <cstring>

namespace kp::boxstep {
namespace {
using Row=std::array<Eight,8>;
using Indices=std::array<int,8>;

Row transpose(const Row& d) {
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
static_assert(sizeof(FState)==16*sizeof(float) && offsetof(FState,dp)==32 && offsetof(FState,dq)==48);

template<bool placementNeeded>
State<Eight> gather(const StepArray<FState>& states,const Indices& ids) {
    Row velocity, placement;
    for (int k=0;k<8;++k) {
        const auto& body=states[ids[k]];
        std::memcpy(&velocity[k],&body.v,32);
        if constexpr (placementNeeded) std::memcpy(&placement[k],&body.dp,32);
    }
    velocity=transpose(velocity);
    State<Eight> s{};
    s.v={velocity[0],velocity[1],velocity[2]}, s.w={velocity[4],velocity[5],velocity[6]};
    if constexpr (placementNeeded) {
        placement=transpose(placement);
        s.dp={placement[0],placement[1],placement[2]}, s.dq={{placement[4],placement[5],placement[6]},placement[7]};
    }
    return s;
}
void scatter(StepArray<FState>& states,const Indices& ids,const State<Eight>& s,unsigned dynamic) {
    if (dynamic==0) return;
    const Row v=transpose({s.v.x,s.v.y,s.v.z,Eight{},s.w.x,s.w.y,s.w.z,Eight{}});
    if (dynamic==255) {
        for (int k=0;k<8;++k) std::memcpy(static_cast<void*>(&states[ids[k]]),&v[k],sizeof(Eight));
        return;
    }
    for (int k=0;k<8;++k) if (dynamic&(1u<<k))
        std::memcpy(static_cast<void*>(&states[ids[k]]),&v[k],sizeof(Eight));
}

template<class S,class W> void insertLane(W& dst,const S& src,int k) {
    static_assert(std::is_trivially_copyable_v<W> && sizeof(W)==8*sizeof(S));
    auto* to=reinterpret_cast<unsigned char*>(&dst)+k*sizeof(float);
    const auto* from=reinterpret_cast<const unsigned char*>(&src);
    for (size_t j=0;j<sizeof(S);j+=sizeof(float)) std::memcpy(to+8*j,from+j,sizeof(float));
}
template<class S,class W> void readLane(S& dst,const W& src,int k) {
    static_assert(std::is_trivially_copyable_v<S> && sizeof(W)==8*sizeof(S));
    const auto* from=reinterpret_cast<const unsigned char*>(&src)+k*sizeof(float);
    auto* to=reinterpret_cast<unsigned char*>(&dst);
    for (size_t j=0;j<sizeof(S);j+=sizeof(float)) std::memcpy(to+j,from+8*j,sizeof(float));
}

struct Packet {
    Patch<Eight> p;
    Load<Eight> l;
    Indices a{},b{},contact{};
    unsigned writeA{},writeB{};
    int count{};
    void insert(int lane, int id, const Constraint& c) {
        contact[lane]=id, a[lane]=c.a, b[lane]=c.b;
        if (c.patch.ma>0) writeA|=1u<<lane;
        if (c.patch.mb>0) writeB|=1u<<lane;
        count=std::max(count,c.count);
        insertLane(p,c.patch,lane), insertLane(l,c.load,lane);
    }
    template<Pass phase> void solve(StepArray<FState>& states,const Step& s) {
        auto sa=gather<phase!=Pass::warm>(states,a), sb=gather<phase!=Pass::warm>(states,b);
        kernel<phase>(p,l,sa,sb,s,count);
        scatter(states,a,sa,writeA), scatter(states,b,sb,writeB);
    }
};
class PackedSolver final : public WideSolver {
public:
    PackedSolver(const PairList& list, size_t bodyCount) {
        PacketOrder order(bodyCount);
        const auto insert = [&](int id) {
            const auto& c = list.contacts[id];
            order.insert(id, c.patch.ma > 0 ? c.a : -1, c.patch.mb > 0 ? c.b : -1);
        };
        for (int id : list.colors.back()) insert(id);
        for (size_t i = 0; i + 1 < list.colors.size(); ++i)
            for (int id : list.colors[i]) insert(id);
        batches_ = std::move(order.batches);
        packets_.reserve(list.contacts.size() / 8);
        for (Batch& batch : batches_) {
            if (batch.count != 8) continue;
            batch.packet = int(packets_.size());
            auto& packet = packets_.emplace_back();
            for (int k = 0; k < 8; ++k) packet.insert(k, batch.contact[k], list.contacts[batch.contact[k]]);
        }
    }
    int wideContacts() const override { return int(packets_.size()) * 8; }
    void run(PairList& l, StepArray<FState>& b,const Step& s,Pass p) override {
        switch (p) {
        case Pass::warm: pass<Pass::warm>(l,b,s); break;
        case Pass::push: pass<Pass::push>(l,b,s); break;
        case Pass::relax: pass<Pass::relax>(l,b,s); break;
        case Pass::bounce: pass<Pass::bounce>(l,b,s); break;
        }
    }
    void finish(PairList& list) override {
        for (const auto& p:packets_)
            for (int k=0;k<8;++k) readLane(list.contacts[p.contact[k]].load,p.l,k);
    }
private:
    std::vector<Packet> packets_; // operator new(align_val_t) выравнивает регистры AVX2 на 32 байта
    StepArray<Batch> batches_;
    template<Pass phase> void pass(PairList& list, StepArray<FState>& states, const Step& step) {
        for (const auto& batch : batches_) {
            if (batch.packet >= 0) packets_[batch.packet].solve<phase>(states, step);
            else for (int k = 0; k < batch.count; ++k)
                scalarKernel<phase>(list.contacts[batch.contact[k]], states, step);
        }
    }
};
} // namespace

std::unique_ptr<WideSolver> makeWide(const PairList& list, size_t bodyCount) { return std::make_unique<PackedSolver>(list, bodyCount); }
} // namespace kp::boxstep
