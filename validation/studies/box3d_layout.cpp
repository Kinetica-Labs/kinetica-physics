// Два исполняемых файла используют один этот объект. Отличается поставщик BoxStep::runFrame.
#include "solver/ContactConstraint.h"
#include <world/World.h>
#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace {
using namespace kp;
using State = std::array<Real,13>;

World contacts() {
    World w;
    w.realtime=w.box3d=true;
    w.soft.substeps=32, w.soft.contactHertz=240, w.soft.jointHertz=480;
    w.soft.rollingResistance=0.002;
    w.addBody(Body::box({2,0.1,2},0,{0,-0.1,0}));
    for (int i=0; i<9; ++i) {
        Body b=Body::box({0.1,0.1,0.1},1000,{0.5*(i%3-1),0.101+0.0005*i,0.5*(i/3-1)});
        b.filter.group=1;
        b.restitution=0.2;
        b.orientation=Quaternion::fromRotationVector({0.02*i,-0.015*i,0.03*i});
        b.linearMomentum={0.5,-4,0.1*i};
        b.angularMomentum={0.003,0.002,0.0003*i};
        w.addBody(b);
    }
    return w;
}

State state(const Body& body) {
    const auto p=body.position, v=body.linearVelocity(), w=body.angularVelocity();
    const auto q=body.orientation;
    return {p.x,p.y,p.z,v.x,v.y,v.z,w.x,w.y,w.z,q.w,q.x,q.y,q.z};
}

struct Differences {
    std::array<Real,3> vectors{};
    Real angle=0;
    int different=0;

    bool compare(std::ifstream& ref, int frame, int body, const State& value) {
        std::string label;
        int f,b;
        State other;
        if (!(ref>>label>>f>>b) || label!="state" || f!=frame || b!=body) return false;
        for (Real& x : other) if (!(ref>>x) || !isFinite(x)) return false;
        different+=std::memcmp(value.data(),other.data(),sizeof(State))!=0;
        for (int i=0; i<3; ++i) {
            const int j=3*i;
            const Vector3 d{value[j]-other[j],value[j+1]-other[j+1],value[j+2]-other[j+2]};
            vectors[i]=std::max(vectors[i],d.length());
        }
        const Quaternion a{value[9],value[10],value[11],value[12]}, q{other[9],other[10],other[11],other[12]};
        if (!std::equal(value.begin()+9,value.end(),other.begin()+9)) {
            const auto delta=a*q.conjugate();
            angle=std::max(angle,2*kp::atan2(Vector3{delta.x,delta.y,delta.z}.length(),kp::abs(delta.w)));
        }
        return true;
    }
};
} // namespace

int main(int argc, char** argv) {
    const bool scalar=argc==3 && std::strcmp(argv[1],"scalar")==0;
    if (!scalar && !(argc==2 && std::strcmp(argv[1],"native")==0)) return 2;
    std::ifstream reference;
    if (scalar) { reference.open(argv[2]); if (!reference) return 2; }
    auto w=contacts();
    int nine=0,wide=0,wideAtNine=0;
    Differences difference;
    std::cout<<std::setprecision(17);
    for (int frame=0; frame<60; ++frame) {
        w.step(kp::Real(1)/60);
        const auto& step=kp::StepObserver::boxStep(w);
        wide=std::max(wide,step.wideContacts());
        if (step.solvedContacts()==9) { ++nine; wideAtNine=std::max(wideAtNine,step.wideContacts()); }
        for (int body=1; body<=9; ++body) {
            const auto s=state(w.body(kp::BodyId(body)));
            std::cout<<"state "<<frame<<" "<<body;
            for (auto x : s) { if (!kp::isFinite(x)) return 3; std::cout<<" "<<x; }
            std::cout<<"\n";
            if (scalar && !difference.compare(reference,frame,body,s)) return 3;
        }
    }
    std::cout<<"layout constraint_B="<<sizeof(kp::boxstep::ContactConstraint)<<" scalar_B="<<sizeof(kp::boxstep::ScalarContactConstraint)
             <<" pointer_B="<<sizeof(void*)<<" real_B="<<sizeof(kp::Real)<<"\n";
    std::cout<<"coverage nine_frames="<<nine<<" wide_max="<<wide<<" wide_at_nine="<<wideAtNine<<"\n";
    if (scalar) std::cout<<"difference rows=540 different_bits="<<difference.different<<" position_m="<<difference.vectors[0]
                         <<" velocity_m_s="<<difference.vectors[1]<<" angular_rad_s="<<difference.vectors[2]
                         <<" orientation_rad="<<difference.angle<<"\n";
    return std::cout && nine>0 && (scalar ? wide==0 : wideAtNine>=8) ? 0 : 4;
}
