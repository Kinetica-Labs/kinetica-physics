// Оракул 15 осей для двух брусков без вызовов SAT движка. Единицы СИ.
#include <body/CompoundBodyBuilder.h>
#include <dynamics/box_step/BoxStep.h>
#include <math/StepMemory.h>
#include <cstdio>
#include <random>

namespace {
using namespace kp;
std::mt19937 randomBits(630012);
Real sample() { return 2*Real(randomBits())/Real(randomBits.max())-1; }
Vector3 randomVector(Real size) { return size*Vector3{sample(),sample(),sample()}; }
Quaternion rotation() { return Quaternion{sample(),sample(),sample(),sample()}.unit(); }

struct Box {
    Vector3 centre,half;
    Quaternion turn;
    Real width(Vector3 n) const {
        const auto u=turn.rotateInverse(n);
        return half.dot({abs(u.x),abs(u.y),abs(u.z)});
    }
    Body body() const {
        auto b=Body::box(half,780,centre);
        b.orientation=turn;
        return b;
    }
};

Real separation(const Box& a,const Box& b) {
    Real best=-1e10;
    const auto axis = [&](Vector3 n) {
        const Real l=n.length();
        if (l<1e-12) return;
        const Real gap=abs(n.dot(a.centre-b.centre))-a.width(n)-b.width(n);
        best=std::max(best,gap/l);
    };
    const Vector3 unit[]={{1,0,0},{0,1,0},{0,0,1}};
    for (const auto& u : unit) {
        axis(a.turn.rotate(u));
        axis(b.turn.rotate(u));
        for (const auto& v : unit) axis(a.turn.rotate(u).cross(b.turn.rotate(v)));
    }
    return best;
}

bool patch(int row) {
    const Box a{{},{0.12,0.08,0.035},rotation()};
    const Box b{randomVector(0.22),{0.035,0.145,0.079},rotation()};
    const Real gap=separation(a,b);
    const auto first=a.body(), second=b.body();
    const auto points=[](const Body& x,const Body& y) {
        const auto p=examineIncidentPair(x,y,0.02,kOnBoundary,nullptr,0.02);
        return p ? int(p->manifold.count) : 0;
    };
    const int n=points(first,second), m=points(second,first);
    const bool ok=!(gap < -0.005 && (!n || !m)) && !(gap > 0.0201+1e-9 && (n || m));
    std::printf("sat,%d,%.15g,%d,%d,%d\n",row,gap,n,m,ok);
    return ok;
}

bool sweep(int row) {
    const Body floor=Body::box({1,0.03,1},0,{});
    auto moving=CompoundBodyBuilder::compound({Body::sphere(0.08,500,{-0.6,0,0}),
                                               Body::box({0.1,0.05,0.07},700,{0.4,0,0})});
    moving.position=randomVector(2);
    moving.position.y=sample();
    moving.orientation=rotation();
    const auto delta=randomVector(1);
    const auto q=row%8 ? rotation() : Quaternion{0,0,0,1};
    ShapePairSearch geometry;
    std::vector<ContactPair> pairs;
    std::vector<Body> bodies{floor,moving};
    const auto fraction=[&]() {
        geometry.collect(bodies,{}, {},kOnBoundary,pairs);
        return geometry.sweepFraction(1,bodies,delta,q);
    };
    const Real single=fraction();
    bodies.push_back(Body::box({0.1,0.1,0.1},0,{20,20,20}));
    const Real tree=fraction();
    const bool ok=single>0 && single<=1 && abs(single-tree)<=1e-12;
    std::printf("ccd,%d,0,%.17g,%.17g,%d\n",row,single,tree,ok);
    return ok;
}
} // namespace

int main() {
    std::puts("test,index,gap_m,first,second,pass");
    int failed=0;
    for (int i=0;i<16384;++i) {
        const kp::StepMemory memory;
        failed+=!patch(i);
        if (i<4096) failed+=!sweep(i);
    }
    return failed!=0;
}
