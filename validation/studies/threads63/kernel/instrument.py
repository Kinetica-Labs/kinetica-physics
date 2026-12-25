"""Раздельные интервалы на N=1. Все подстановки делаются только в каталоге сборки."""
from pathlib import Path

out = Path('build/detail')
out.mkdir(exist_ok=True)
box = Path('research/refs/box3d/src')


def edit(src, rules):
    code = src.read_text()
    for key, value in rules:
        assert code.count(key) == 1, key
        code = code.replace(key, value)
    (out/src.name).write_text(code)


def before(key, name):
    return key, 'detail::mark(detail::'+name+');\n        '+key


def after(key, name):
    return key, key+'\n        detail::mark(detail::'+name+');'


def kinetica():
    src = Path('src/dynamics/box_step')
    edit(Path('src/world/World.cpp'), [
        ('void World::step(Real dt) {', 'void World::step(Real dt) {\n    detail::Step timer;'),
        before('boxStep_.runFrame(', 'world')])
    edit(src/'ShapePairs.cpp', [
        before('blocked_ = excluded(joints);', 'pairs'),
        after('search.run(pairs);', 'collide')])
    edit(src/'Continuous.cpp', [
        ('const Sweep sweep{', 'detail::Continuous watch;\n    const Sweep sweep{')])
    edit(src/'Frame.cpp', [
        before('geometry_.collect(', 'world'),
        before('prepare(frame.list,', 'setup'),
        before('frame.advance(', 'prepare'),
        before('notify(observer,StepStage::Forces);', 'velocities'),
        before('notify(observer,StepStage::WarmStart);', 'warm'),
        before('notify(observer,StepStage::Normals);', 'push'),
        before('notify(observer,StepStage::Motion);', 'positions'),
        before('notify(observer,StepStage::Friction);', 'relax'),
        before('if (frame.wide) frame.wide->finish', 'bounce'),
        before('frame.finish(geometry_', 'store'),
        after('frame.finish(geometry_,bodies,gravity,dt);', 'finalize')])


def reference():
    call = 'b3SolveContinuous( world, simIndex, taskContext, timeStep );'
    edit(box/'solver.c', [
        ('static void b3FinalizeBodiesTask(', 'double ccdTime;\nstatic void b3FinalizeBodiesTask('),
        (call, 'uint64_t cc = b3GetTicks();\n'+call+'\nccdTime += b3GetMilliseconds(cc);')])
    fields = ['step','pairs','collide','solve','solverSetup','prepareConstraints','integrateVelocities',
              'warmStart','solveImpulses','integratePositions','relaxImpulses','restitution','storeImpulses',
              'transforms','refit','bullets']
    output = 'std::printf("PROFILE,'+','.join(fields)+',continuous,sat,hits,awake,recycled\\n");\n'
    output += 'for (size_t i=0; i<stages.size(); ++i) { const auto& p=stages[i]; const auto& c=counters[i];\n'
    output += 'std::printf("PROFILE,'+'%.9g,'*len(fields)+'%.9g,%d,%d,%d,%d\\n",'
    output += ','.join('p.'+k for k in fields)
    output += ',sweeps[i],c.satCallCount,c.satCacheHitCount,c.awakeContactCount,c.recycledContactCount); }'
    edit(Path('input/validation/engines/box3d.cpp'), [
        ('int main(int argc,', 'extern "C" double ccdTime;\nint main(int argc,'),
        ('std::vector<b3Profile> stages;', 'std::vector<b3Profile> stages; std::vector<double> sweeps;'),
        ('b3Profile frame{};', 'b3Profile frame{}; ccdTime=0;'),
        ('stages.push_back(frame),', 'sweeps.push_back(ccdTime), stages.push_back(frame),'),
        ('if (!stages.empty()) printStages(stages), printCounters(counters);', output)])


kinetica()
reference()
