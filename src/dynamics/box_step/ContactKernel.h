#pragma once
#include "ContactData.h"
#ifdef __AVX2__
#include <immintrin.h>
#endif

namespace kp::boxstep {
template<class T> inline T splat(float f);
template<> inline float splat<float>(float f) { return f; }
inline float choose(bool mask, float yes, float no) { return mask ? yes : no; }
inline float squareRoot(float f) { return rootOf(f); }
#ifdef __AVX2__
using Eight = float __attribute__((vector_size(32)));
using Mask = int __attribute__((vector_size(32)));
template<> inline Eight splat<Eight>(float f) { return _mm256_set1_ps(f); }
inline Eight choose(Mask mask, Eight yes, Eight no) {
    return _mm256_blendv_ps(no,yes,_mm256_castsi256_ps((__m256i)mask));
}
inline Eight squareRoot(Eight f) { return _mm256_sqrt_ps(f); }
#endif
template<class T> inline T smaller(T a,T b) { return choose(a<b,a,b); }
template<class T> inline T larger(T a,T b) { return choose(a>b,a,b); }

template<class T> inline void warm(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, int count) {
    T sum{};
    Vec<T> armA{}, armB{};
    for (int i=0;i<count;++i) {
        sum+=l.normal[i];
        armA=armA+l.normal[i]*p.points[i].a, armB=armB+l.normal[i]*p.points[i].b;
    }
    const auto tangent=l.tangent1*p.t1+l.tangent2*p.t2;
    const auto linear=tangent+sum*p.normal, torque=l.twist*p.normal+l.rolling;
    a.v=a.v-p.ma*linear, b.v=b.v+p.mb*linear;
    a.w=a.w-p.ia.apply(armA.cross(p.normal)+p.centerA.cross(tangent)+torque);
    b.w=b.w+p.ib.apply(armB.cross(p.normal)+p.centerB.cross(tangent)+torque);
}

template<class T> struct Geometry {
    T distance;
    Vec<T> na,nb;
    T gap(const Point<T>& pt) const { return (distance+(nb.dot(pt.b)-na.dot(pt.a)))+pt.separation; }
};
template<class T> inline Geometry<T> placed(const State<T>& a, const State<T>& b, Vec<T> n) {
    return {n.dot(b.dp-a.dp),a.dq.inverse(n),b.dq.inverse(n)};
}

template<class T> struct Reaction { T change{}, load{}, lever{}; };

// Δλ = max(−mₙ (kᵥ vₙ + bias) − kλ λ, −λ). Размерность λ — Н·с.
template<bool biased,class T> inline Reaction<T> normals(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b,
                                                         const Step& step, int count) {
    const auto g=placed(a,b,p.normal);
    const T invH=splat<T>(step.invH), zero{}, one=splat<T>(1.0f), limit=splat<T>(-step.pushSpeed);
    T forward=p.normal.dot(b.v-a.v);
    Reaction<T> r;
    for (int i=0;i<count;++i) {
        const auto& pt=p.points[i];
        const auto armA=pt.a.cross(p.normal), armB=pt.b.cross(p.normal);
        const T s=g.gap(pt), vn=forward+(armB.dot(b.w)-armA.dot(a.w));
        T force=pt.mass*(vn+larger(zero,s*invH));
        if constexpr (biased) {
            const auto air=s>zero;
            const T bias=choose(air,s*invH,larger(p.bias*s,limit));
            force=pt.mass*(choose(air,one,p.massScale)*vn+bias)+choose(air,zero,p.impulseScale)*l.normal[i];
        }
        const T delta=larger(-force,-l.normal[i]);
        l.normal[i]+=delta, r.change+=delta;
        forward+=(p.ma+p.mb)*delta;
        a.w=a.w-delta*p.ia.apply(armA), b.w=b.w+delta*p.ib.apply(armB);
        if constexpr (!biased) {
            l.total[i]+=l.normal[i], r.load+=l.normal[i], r.lever+=pt.lever*l.normal[i];
        }
    }
    return r;
}

template<class T> inline void rolling(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, T load) {
    const auto next=l.rolling+p.rollingMass.apply(a.w-b.w);
    const T limit=p.rolling*load, len2=next.dot(next), eps=splat<T>(std::numeric_limits<float>::epsilon());
    const T scale=choose(len2>limit*limit+eps,limit/(squareRoot(len2)+eps),splat<T>(1.0f));
    const auto change=scale*next-l.rolling;
    l.rolling=scale*next;
    a.w=a.w-p.ia.apply(change), b.w=b.w+p.ib.apply(change);
}

template<class T> inline void twist(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, T lever) {
    const T limit=p.friction*lever, impulse=-p.twistMass*p.normal.dot(b.w-a.w);
    const T delta=larger(-limit-l.twist,smaller(impulse,limit-l.twist));
    l.twist+=delta;
    a.w=a.w-delta*p.ia.apply(p.normal), b.w=b.w+delta*p.ib.apply(p.normal);
}

template<class T> inline Vec<T> friction(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, T load) {
    const auto linear=b.v-a.v, angular=b.w.cross(p.centerB)-a.w.cross(p.centerA);
    const T v1=p.t1.dot(linear)+p.t1.dot(angular), v2=p.t2.dot(linear)+p.t2.dot(angular);
    const T next1=l.tangent1-(p.tanXX*v1+p.tanXY*v2), next2=l.tangent2-(p.tanXY*v1+p.tanYY*v2);
    const T limit=p.friction*load, length2=next1*next1+next2*next2;
    const T scale=choose(length2>limit*limit,limit/(squareRoot(length2)+splat<T>(std::numeric_limits<float>::epsilon())),splat<T>(1.0f));
    const auto impulse=(scale*next1-l.tangent1)*p.t1+(scale*next2-l.tangent2)*p.t2;
    l.tangent1=scale*next1, l.tangent2=scale*next2;
    a.w=a.w-p.ia.apply(p.centerA.cross(impulse)), b.w=b.w+p.ib.apply(p.centerB.cross(impulse));
    return impulse;
}

template<bool biased,class T> inline void solve(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b,
                                               const Step& step, int count) {
    const auto r=normals<biased>(p,l,a,b,step,count);
    auto impulse=r.change*p.normal;
    if constexpr (!biased) {
        if (step.rolling>0) rolling(p,l,a,b,r.load);
        twist(p,l,a,b,r.lever);
        impulse=friction(p,l,a,b,r.load)+impulse;
    }
    a.v=a.v-p.ma*impulse, b.v=b.v+p.mb*impulse;
}

// Отскок ограничен импульсом сжатия. Покоящийся или расходящийся контакт не создаёт отскока.
template<class T> inline void bounce(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, const Step& step, int count) {
    const T zero{}, invH=splat<T>(step.invH), threshold=splat<T>(-step.bounceSpeed);
    const auto g=placed(a,b,p.normal);
    for (int i=0;i<count;++i) {
        const auto& pt=p.points[i];
        const T compression=l.total[i]-l.bounced[i];
        const auto armed=(p.restitution>zero) & (pt.approach<threshold) & (compression>zero);
        const T bias=choose(armed,p.restitution*pt.approach,larger(zero,g.gap(pt)*invH));
        const T vn=p.normal.dot((b.v+b.w.cross(pt.b))-(a.v+a.w.cross(pt.a)));
        const T mass=choose(p.restitution>zero,pt.mass,zero);
        T impulse=larger(l.normal[i]-mass*(vn+bias),zero)-l.normal[i];
        const T approach=smaller(larger(-mass*vn,zero),larger(impulse,zero));
        const T allowance=p.restitution*(compression+approach)-l.bounced[i];
        impulse=choose(armed,smaller(impulse,approach+larger(allowance,zero)),impulse);
        l.normal[i]+=impulse, l.bounced[i]+=impulse-approach, l.total[i]+=impulse;
        const auto delta=impulse*p.normal;
        a.w=a.w-impulse*p.ia.apply(pt.a.cross(p.normal)), b.w=b.w+impulse*p.ib.apply(pt.b.cross(p.normal));
        a.v=a.v-p.ma*delta, b.v=b.v+p.mb*delta;
    }
}

template<Pass pass,class T> inline void kernel(const Patch<T>& p, Load<T>& l, State<T>& a, State<T>& b, const Step& s,int n) {
    if constexpr (pass==Pass::warm) warm(p,l,a,b,n);
    if constexpr (pass==Pass::push) solve<true>(p,l,a,b,s,n);
    if constexpr (pass==Pass::relax) solve<false>(p,l,a,b,s,n);
    if constexpr (pass==Pass::bounce) bounce(p,l,a,b,s,n);
}
template<Pass phase> inline void scalarKernel(Constraint& c, StepArray<FState>& states, const Step& step) {
    auto a=states[c.a], b=states[c.b];
    kernel<phase>(c.patch,c.load,a,b,step,c.count);
    if (c.patch.ma>0) states[c.a].v=a.v, states[c.a].w=a.w;
    if (c.patch.mb>0) states[c.b].v=b.v, states[c.b].w=b.w;
}
} // namespace kp::boxstep
