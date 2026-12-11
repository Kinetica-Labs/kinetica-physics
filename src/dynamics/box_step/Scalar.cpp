#include "ContactKernel.h"

namespace kp::boxstep {
void scalarPass(Constraint& c, StepArray<FState>& states, const Step& step, Pass pass) {
    auto a=states[c.a], b=states[c.b];
    switch(pass) {
    case Pass::warm: kernel<Pass::warm>(c.patch,c.load,a,b,step,c.count); break;
    case Pass::push: kernel<Pass::push>(c.patch,c.load,a,b,step,c.count); break;
    case Pass::relax: kernel<Pass::relax>(c.patch,c.load,a,b,step,c.count); break;
    case Pass::bounce: kernel<Pass::bounce>(c.patch,c.load,a,b,step,c.count); break;
    }
    if (c.patch.ma>0) states[c.a].v=a.v, states[c.a].w=a.w;
    if (c.patch.mb>0) states[c.b].v=b.v, states[c.b].w=b.w;
}
} // namespace kp::boxstep
