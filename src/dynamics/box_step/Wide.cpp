#include "ContactKernel.h"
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
struct Group { size_t start{},end{},tail{}; };

class PackedSolver final : public WideSolver {
public:
    explicit PackedSolver(const PairList& list) {
        packets_.reserve(list.contacts.size()/8);
        for (size_t i=0; i<23; ++i) {
            const auto& ids=list.colors[i]; auto& g=groups_[i];
            g.start=packets_.size(), g.tail=(ids.size()/8)*8;
            for (size_t j=0; j<g.tail; j+=8) {
                auto& packet=packets_.emplace_back();
                for (int k=0;k<8;++k) packet.insert(k,ids[j+k],list.contacts[ids[j+k]]);
            }
            g.end=packets_.size();
        }
    }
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
    std::array<Group,23> groups_{};
    template<Pass phase> void pass(PairList& l, StepArray<FState>& b,const Step& s) {
        for (int id:l.colors.back()) scalarKernel<phase>(l.contacts[id],b,s);
        for (size_t i=0; i<groups_.size(); ++i) {
            const auto& g=groups_[i]; const auto& ids=l.colors[i];
            for (size_t j=g.start;j<g.end;++j) packets_[j].solve<phase>(b,s);
            for (size_t j=g.tail;j<ids.size();++j) scalarKernel<phase>(l.contacts[ids[j]],b,s);
        }
    }
};
} // namespace

std::unique_ptr<WideSolver> makeWide(const PairList& list) { return std::make_unique<PackedSolver>(list); }
} // namespace kp::boxstep
