#include "Gaps4.h"
#include <cstdio>
#include <cstring>
#include <random>

int main() {
    using namespace kp;
    std::mt19937 random(630100);
    const auto sample=[&](){ return 2*Real(random())/Real(random.max())-1; };
    const auto v=[&](){ return Vector3{sample(),sample(),sample()}; };
    const auto q=[&](){ return Quaternion{sample(),sample(),sample(),sample()}.unit(); };
    int errors=0;
    for (int i=0;i<65536;++i) {
        ManifoldAnchors e{};
        e.normal=v();
        const Real scale=i%2 ? 0.001 : 1000;
        const auto a=q(),b=q();
        const auto dc=scale*v();
        std::array<Real,4> slow,fast;
        for (int k=0;k<4;++k) {
            e.gap[k]=float(sample()*0.1);
            e.a[k]=scale*v();
            e.b[k]=scale*v();
            slow[k]=e.gap[k]+(dc+(b.rotate(e.b[k])-a.rotate(e.a[k]))).dot(e.normal);
        }
        const auto least=boxstep::fourGaps(e,a,b,dc,fast);
        const bool different=std::memcmp(&slow,&fast,sizeof(slow)) || least!=*std::min_element(slow.begin(),slow.end());
        if (different && !errors) std::printf("first,%d\n",i);
        errors+=different;
    }
    std::printf("seed,630100,patches,65536,failures,%d\n",errors);
    return errors!=0;
}
