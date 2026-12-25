// Одна единица трансляции с проверяемым ядром. Используются его собственные индексы полос.
#include "Wide.cpp"
#include <cstdio>

namespace kp::boxstep {
using Data = std::array<float,16>;

bool sameLane(const State<FloatLane8>& s, int lane, const Data& want, bool pose) {
    const float values[] = {s.v.x[lane],s.v.y[lane],s.v.z[lane],s.w.x[lane],s.w.y[lane],s.w.z[lane],
                            s.deltaPosition.x[lane],s.deltaPosition.y[lane],s.deltaPosition.z[lane],s.deltaRotation.v.x[lane],s.deltaRotation.v.y[lane],s.deltaRotation.v.z[lane],s.deltaRotation.w[lane]};
    const int at[] = {0,1,2,4,5,6,8,9,10,12,13,14,15};
    for (int i=0;i<(pose ? 13 : 6);++i) if (values[i]!=want[at[i]]) return false;
    return true;
}

int checkMask(unsigned mask) {
    StepMemory scope;
    StepArray<BodyState> pool(10);
    std::array<Data,10> want;
    for (int i=0;i<10;++i) {
        for (int j=0;j<16;++j) want[i][j]=float(100*i+j+1);
        std::memcpy(static_cast<void*>(&pool[i]),want[i].data(),sizeof(BodyState));
    }
    Indices ids{};
    for (int k=0;k<8;++k) ids[k]=(mask&(1u<<k)) ? 8-k : 0;
    auto full=gather<true>(pool,ids);
    const auto fast=gather<false>(pool,ids);
    int errors=0;
    for (int k=0;k<8;++k) {
        auto& data=want[ids[k]];
        errors+=!sameLane(full,k,data,true) || !sameLane(fast,k,data,false);
        const float x=float(-100*k-1000);
        full.v.x[k]=x; full.v.y[k]=x-1; full.v.z[k]=x-2;
        full.w.x[k]=x-4; full.w.y[k]=x-5; full.w.z[k]=x-6;
        if (mask&(1u<<k)) {
            for (int j=0;j<8;++j) data[j]=(j==3 || j==7) ? 0 : x-float(j);
        }
    }
    scatter(pool,ids,full,mask);
    for (int i=0;i<10;++i) errors+=std::memcmp(&pool[i],want[i].data(),sizeof(BodyState))!=0;
    return errors;
}
}

int main() {
    int failures=0;
    for (unsigned mask=0;mask<256;++mask) failures+=kp::boxstep::checkMask(mask);
    std::printf("masks=256 failures=%d\n",failures);
    return failures ? 1 : 0;
}
