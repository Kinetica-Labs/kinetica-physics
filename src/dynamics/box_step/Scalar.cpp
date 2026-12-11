#include "ContactKernel.h"
#include "ContactMasses.h"

namespace kp::boxstep {
void prepareScalar(Constraint& c) { prepareMasses(c.patch, float(c.count), c.count); }

void scalarPass(Constraint& c, StepArray<FState>& states, const Step& step, Pass pass) {
    switch(pass) {
    case Pass::warm: scalarKernel<Pass::warm>(c,states,step); break;
    case Pass::push: scalarKernel<Pass::push>(c,states,step); break;
    case Pass::relax: scalarKernel<Pass::relax>(c,states,step); break;
    case Pass::bounce: scalarKernel<Pass::bounce>(c,states,step); break;
    }
}
} // namespace kp::boxstep
