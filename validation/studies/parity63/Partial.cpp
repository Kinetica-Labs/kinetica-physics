// Сравнение неполной пачки T3 с одиночными проходами той же версии.
#include "Wide.cpp"
#include <cstdio>

namespace kp::boxstep {
struct Sample {
    std::array<ManifoldAnchors,8> anchor{};
    std::array<BodySolverData,18> data{};
    Batch batch;
    PairList inputs;
    StepArray<BodyState> fast{18},slow{18};
    Packet packet{};
    unsigned left=0,right=0;

    void moving(int id) {
        data[id].invMass=0.07f*id;
        data[id].inverseInertia={0.6f,0,0,0.4f,0,0.5f};
        BodyState s{};
        s.v={0.1f*id,0.5f-id*0.09f,0.07f};
        s.w={0.13f*id,-0.004f,-0.5f};
        s.deltaPosition={1e-4f*id,-0.00023f,0.000016f};
        s.deltaRotation.w=1;
        fast[id]=slow[id]=s;
    }
    void pair(int k,int a,int b,int count) {
        batch.contact[k]=k;
        auto& c=inputs.contacts.emplace_back();
        c.a=a; c.b=b; c.count=count; c.anchors=&anchor[k];
        c.patch.normal={0,1,0}; c.patch.t1={1,0,0}; c.patch.t2={0,0,-1};
        c.patch.bias=30; c.patch.friction=0.5f; c.patch.restitution=0.3f;
        c.patch.massScale=0.9f; c.patch.impulseScale=0.1f;
        c.load.tangent1=-0.002f; c.load.tangent2=0.003f;
        if (a>1) moving(a),left|=1u<<k;
        if (b>1) moving(b),right|=1u<<k;
        for (int i=0;i<count;++i) {
            anchor[k].a[i]={0.12*i,0.03,-0.07*k};
            anchor[k].b[i]={0.12*i,-0.02,0.04*k};
            anchor[k].gap[i]=i%2 ? 0.0002f : -0.0007f;
            c.approach[i]=-1.4f-i;
            c.load.normal[i]=0.03f*(i+1);
        }
    }
    bool start(int live,unsigned mask,int variation) {
        inputs.bodies=data.data();
        batch.count=live;
        int count=0;
        for (int k=0;k<live;++k) {
            int a=2+2*k,b=a+1;
            if (variation<4 || k%2) ((mask>>k)&1 ? a : b)=k%2;
            pair(k,a,b,1+(variation+k)%4);
            count=std::max(count,inputs.contacts.back().count);
        }
        prepareAllScalar(inputs);
        packet.prepare(batch,inputs);
        return packet.live==live && packet.count==count && packet.writeA==left && packet.writeB==right;
    }
    template<Pass phase> bool one() {
        const Step step{1.0f/240,240,3,1,0.01f,30,1,60,1};
        for (auto& c:inputs.scalar) scalarPass(c,slow,step,phase);
        packet.solve<phase>(fast,step);
        packet.store(inputs);
        if (std::memcmp(fast.data(),slow.data(),fast.size()*sizeof(BodyState))) return false;
        for (int k=0;k<batch.count;++k) {
            const auto& ref=static_cast<const WarmLoad<float>&>(inputs.scalar[k].load);
            if (std::memcmp(&inputs.contacts[k].load,&ref,sizeof(ref))) return false;
        }
        return true;
    }
};

bool check(int live,unsigned mask,int variant) {
    StepMemory memory;
    Sample s;
    return s.start(live,mask,variant) && s.one<Pass::warm>() && s.one<Pass::push>()
        && s.one<Pass::relax>() && s.one<Pass::bounce>();
}
} // namespace kp::boxstep

int main() {
    int failed=0;
    std::puts("live,mask,variant,pass");
    for (int live=4;live<=7;++live) for (unsigned m=0;m<(1u<<live);++m) for (int v=0;v<8;++v) {
        const bool ok=kp::boxstep::check(live,m,v);
        std::printf("%d,%u,%d,%d\n",live,m,v,ok);
        failed+=!ok;
    }
    return failed!=0;
}
