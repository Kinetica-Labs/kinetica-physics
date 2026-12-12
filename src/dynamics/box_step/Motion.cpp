#include "ContactData.h"

namespace kp::boxstep {
namespace {
Rotation<float> rotation(Quaternion q) { return {{float(q.x),float(q.y),float(q.z)},float(q.w)}; }
Rotation<float> product(Rotation<float> a,Rotation<float> b) {
    return {a.w*b.v+b.w*a.v+a.v.cross(b.v),a.w*b.w-a.v.dot(b.v)};
}
Rotation<float> normalized(Rotation<float> q) {
    const float inv=reciprocal(rootOf(q.w*q.w+q.v.dot(q.v)));
    return {inv*q.v,inv*q.w};
}
F3 forward(Rotation<float> q,F3 v) {
    const auto t=q.v.cross(v);
    const auto d=q.w*t+q.v.cross(t);
    return v+(d+d);
}
// Одна поправка Ньютона к I(ω₂−ω₁) + h ω₂×Iω₂ = 0 в главных осях.
F3 gyro(F3 w,F3 i,float h) {
    const F3 iw{i.x*w.x,i.y*w.y,i.z*w.z}, rhs=h*w.cross(iw);
    const F3 x{i.x,h*(i.x-i.z)*w.z,h*(i.y-i.x)*w.y};
    const F3 y{h*(i.z-i.y)*w.z,i.y,h*(i.y-i.x)*w.x};
    const F3 z{h*(i.z-i.y)*w.y,h*(i.x-i.z)*w.x,i.z};
    const float det=x.dot(y.cross(z));
    if (det==0) return w;
    const F3 correction{rhs.dot(y.cross(z)),x.dot(rhs.cross(z)),x.dot(y.cross(rhs))};
    return w-(1.0f/det)*correction;
}
F3 capped(F3 v,float maxSpeed) {
    const float squared=v.dot(v);
    return squared>maxSpeed*maxSpeed ? (maxSpeed/rootOf(squared))*v : v;
}
} // namespace

BodyData properties(const Body& b, Vector3 gravity,float h) {
    BodyData d{};
    d.dynamic=!b.isStatic(), d.moving=d.dynamic || isDriven(b);
    if (!d.dynamic) { d.dampV=d.dampW=1.0f; return d; }
    d.invMass=float(b.mass.inverseMass);
    const auto m=inverseInertiaInWorld(b);
    d.inertia={float(m.rows[0].x),float(m.rows[0].y),float(m.rows[0].z),float(m.rows[1].y),float(m.rows[1].z),float(m.rows[2].z)};
    d.dv=(h*d.invMass)*narrow(b.force)+h*narrow(gravity), d.dw=h*d.inertia.apply(narrow(b.torque));
    d.dampV=1.0f/(1.0f+h*float(b.linearDamping)), d.dampW=1.0f/(1.0f+h*float(b.angularDamping));
    const F3 inverse=narrow(b.mass.inverseInertia);
    d.principal={reciprocal(inverse.x),reciprocal(inverse.y),reciprocal(inverse.z)};
    const float mean=(d.principal.x+d.principal.y+d.principal.z)/3.0f;
    const F3 deviation=d.principal-F3{mean,mean,mean};
    d.gyro=2.0f*deviation.dot(deviation)>3.0f*0.2f*0.2f*mean*mean;
    return d;
}
void integrateVelocity(FState& s,const BodyData& d,const Body& b,float h) {
    s.v=d.dv+d.dampV*s.v, s.w=d.dw+d.dampW*s.w;
    if (d.gyro) {
        const auto q=product(s.dq,rotation(b.orientation));
        s.w=forward(q,gyro(q.inverse(s.w),d.principal,h));
    }
}
void integratePosition(FState& s,float h,float maxSpin) {
    s.v=capped(s.v,400.0f), s.w=capped(s.w,maxSpin);
    s.dp=s.dp+h*s.v;
    const auto change=product({(0.5f*h)*s.w,0},s.dq);
    s.dq=normalized({s.dq.v+change.v,s.dq.w+change.w});
}

void restrictMotion(FState& state, float fraction, F3 gravityDt) {
    state.dp = fraction*state.dp;
    auto q = state.dq;
    if (q.w < 0) q = {-1.0f*q.v,-q.w};
    state.dq = normalized({fraction*q.v,1.0f+fraction*(q.w-1.0f)});
    state.v = state.v-(1.0f-fraction)*gravityDt;
}
void publish(Body& b,const FState& state) {
    const auto q=normalized(product(state.dq,rotation(b.orientation)));
    b.orientation={q.w,q.v.x,q.v.y,q.v.z};
    b.position+=real(state.dp);
    if (!b.isStatic()) {
        b.linearMomentum=(1/b.mass.inverseMass)*real(state.v);
        const auto w=b.orientation.rotateInverse(real(state.w)), i=b.mass.inverseInertia;
        const Vector3 local{i.x>0 ? w.x/i.x : 0,i.y>0 ? w.y/i.y : 0,i.z>0 ? w.z/i.z : 0};
        b.angularMomentum=b.orientation.rotate(local);
    }
}
} // namespace kp::boxstep
