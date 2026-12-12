#pragma once
#include "ContactMath.h"

namespace kp::boxstep {
template<class T> inline Rotation<T> product(Rotation<T> a,Rotation<T> b) {
    return {a.w*b.v+b.w*a.v+a.v.cross(b.v),a.w*b.w-a.v.dot(b.v)};
}
template<class T> inline Rotation<T> normalized(Rotation<T> q) {
    const T inv=inversePositive(squareRoot(q.w*q.w+q.v.dot(q.v)));
    return {inv*q.v,inv*q.w};
}

template<class T> inline bool capSpeed(Vec<T>& v,float limit) {
    const T squared=v.dot(v);
    const auto over=squared>splat<T>(limit*limit);
    if (!anyLane(over)) return false;
    // Неподвижной полосе не нужен масштаб. Единица исключает деление на ноль.
    const T scale=splat<T>(limit)/squareRoot(choose(over,squared,splat<T>(1)));
    v={choose(over,scale*v.x,v.x),choose(over,scale*v.y,v.y),choose(over,scale*v.z,v.z)};
    return true;
}

// За подшаг h [с] прибавляем h v [м] и нормируем q + h (0,ω) q / 2.
// Возвращаем, менялись ли скорости из-за пределов в м/с и рад/с.
template<class T> inline bool advancePose(State<T>& s,float h,float maxSpin) {
    const bool linear=capSpeed(s.v,400.0f);
    const bool angular=capSpeed(s.w,maxSpin);
    s.dp=s.dp+splat<T>(h)*s.v;
    const auto change=product<T>({splat<T>(0.5f*h)*s.w,T{}},s.dq);
    s.dq=normalized<T>({s.dq.v+change.v,s.dq.w+change.w});
    return linear || angular;
}
} // namespace kp::boxstep
