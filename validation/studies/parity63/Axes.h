#pragma once
// Только опыт на AVX2. Четыре нормали, умножение и сложение в порядке Vector3::dot.
#include <collision/narrowphase/HullCore.h>
#include <immintrin.h>

namespace kp::probe5 {
using Four = __m256d;
struct Normals { Four x,y,z; };

inline Four project(Normals a,Vector3 p) {
    return a.x*_mm256_set1_pd(p.x)+a.y*_mm256_set1_pd(p.y)+a.z*_mm256_set1_pd(p.z);
}

inline void scan(const TransformedView& a,const TransformedView& b, int* ids, int n, Real* gaps) {
    for (int i=n;i<4;++i) ids[i]=ids[0];
    const auto* v=a.normals;
    const auto x=v[ids[0]], y=v[ids[1]], z=v[ids[2]], w=v[ids[3]];
    const Normals normals{{x.x,y.x,z.x,w.x},{x.y,y.y,z.y,w.y},{x.z,y.z,z.z,w.z}};
    Four least=project(normals,b.vertices[0]);
    Four index{};
    for (int i=1;i<b.shape.vertexCount;++i) {
        const Four p=project(normals,b.vertices[i]);
        const auto wins=_mm256_cmp_pd(p,least,_CMP_LT_OQ);
        index=_mm256_blendv_pd(index,_mm256_set1_pd(double(i)),wins);
        least=_mm256_min_pd(least,p);
    }
    for (int k=0;k<n;++k) {
        const int id=ids[k];
        gaps[id]=v[id].dot(b.vertices[int(index[k])]-a.pointOnFace(id));
    }
}

inline sat::FaceChoice faces(const TransformedView& a,const TransformedView& b,Real tie) {
    constexpr int capacity=64;
    if (a.shape.faceCount>capacity) return sat::faceAxis(a,b,tie);
    int seed=0;
    Real best=-std::numeric_limits<Real>::infinity();
    for (int i=0;i<a.shape.faceCount;++i) {
        const Real d=a.normals[i].dot(b.centre-a.pointOnFace(i));
        if (d>best) best=d,seed=i;
    }
    const auto point=b.support(-a.normals[seed]);
    const Real floor=a.normals[seed].dot(point-a.pointOnFace(seed))-4*tie;
    int ids[4],n=0;
    Real gaps[capacity];
    for (int i=0;i<a.shape.faceCount;++i) {
        const Real limit=a.normals[i].dot(point-a.pointOnFace(i));
        gaps[i]=-std::numeric_limits<Real>::infinity();
        if (limit<floor) continue;
        ids[n++]=i;
        if (n==4) scan(a,b,ids,n,gaps),n=0;
    }
    if (n) scan(a,b,ids,n,gaps);
    const Real top=*std::max_element(gaps,gaps+a.shape.faceCount);
    for (int i=0;i<a.shape.faceCount;++i)
        if (top-gaps[i]<=tie && !a.shape.faces[i].internal) return {i,gaps[i],top};
    return sat::faceAxis(a,b,tie);
}
} // namespace kp::probe5
