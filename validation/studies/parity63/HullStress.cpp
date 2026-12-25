// Независимая проверка признаков двух выпуклых тел. Все длины и зазоры в метрах.
#include <collision/narrowphase/BoxAxes.h>
#include <collision/narrowphase/HullVsHullAlgorithm.h>
#include <math/StepMemory.h>
#include <cstdio>
#include <random>

namespace {
using namespace kp;
std::mt19937 numbers(630090);
Real sample() { return 2*Real(numbers())/Real(numbers.max())-1; }

struct WorldHull {
    std::vector<Vector3> vertices,edges,normals;
    WorldHull(const ConvexHull& h,const Transform& pose) {
        for (auto v:h.vertices()) vertices.push_back(pose.point(v));
        for (auto e:h.edges()) edges.push_back(vertices[e.head]-vertices[e.tail]);
        for (const auto& f:h.faces()) normals.push_back(pose.direction(f.normal));
    }
    std::pair<Real,Real> project(Vector3 n) const {
        Real lo=vertices[0].dot(n), hi=lo;
        for (const auto v:vertices) {
            lo=std::min(lo,v.dot(n));
            hi=std::max(hi,v.dot(n));
        }
        return {lo,hi};
    }
};

// Полные интервалы, без отсева по центрам, дугам или пробной вершине.
Real separation(const WorldHull& a,const WorldHull& b) {
    Real best=-std::numeric_limits<Real>::infinity();
    const auto axis=[&](Vector3 n) {
        const Real len=n.length();
        if (len<1e-14) return;
        const auto x=a.project(n),y=b.project(n);
        best=std::max(best,std::max(x.first-y.second,y.first-x.second)/len);
    };
    for (auto v:a.normals) axis(v);
    for (auto v:b.normals) axis(v);
    for (auto x:a.edges) for (auto y:b.edges) axis(x.cross(y));
    return best;
}

ConvexHull body(bool thin,Real scale) {
    std::vector<Vector3> points;
    if (thin) {
        for (Real z:{-0.006,0.006}) {
            for (Vector3 v:std::vector<Vector3>{{-0.12,-0.04,z},{0.13,-0.05,z},{0.04,0.11,z},{-0.08,0.1,z}})
                points.push_back(scale*v);
        }
    } else {
        for (int i=0;i<8;++i) {
            const Vector3 v=scale*Vector3{0.14*sample(),0.09*sample(),0.12*sample()};
            points.push_back(v);
            points.push_back(-v);
        }
    }
    return ConvexHull::fromPoints(points);
}

int series(bool thin,Real scale) {
    const auto a=body(thin,scale),b=body(thin,scale);
    int failures=0;
    BoxAxisCache old;
    for (int i=0;i<1024;++i) {
        const StepMemory memory;
        const Real f=i%2 ? 1e-8 : 1;
        const auto q=Quaternion{1,f*sample(),f*sample(),f*sample()}.unit();
        const Transform pose{scale*Vector3{0.19*sample(),0.19*sample(),(thin ? 0.03 : 0.19)*sample()},q};
        const Real gap=separation({a,{}},{b,pose});
        SeparatingAxis axis;
        const auto count=[&](const BoxAxisCache& hint) {
            return HullVsHullAlgorithm::incidentPatch(a,{},b,pose,0.0201,axis,hint).count;
        };
        const int fresh=count({}),cached=count(old);
        old.save(axis);
        const bool miss=gap < -0.005 && !cached;
        const bool far=gap > 0.020100001 && cached;
        const bool pass=!miss && !far && cached==fresh;
        std::printf("%d,%.2f,%d,%.17g,%d,%d,%d,%d,%d\n",thin,scale,i,gap,fresh,cached,miss,far,pass);
        failures+=!pass;
    }
    return failures;
}
} // namespace

int main() {
    std::puts("thin,scale,index,gap_m,fresh,cached,miss,far,pass");
    int failures=0;
    for (bool thin:{false,true}) for (Real scale:{0.1,1.0,10.0}) failures+=series(thin,scale);
    return failures!=0;
}
