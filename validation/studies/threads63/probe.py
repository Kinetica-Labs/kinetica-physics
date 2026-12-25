"""Вставляет часы в копии единиц трансляции. Не изменяет исходники или Release."""
from pathlib import Path


def instrument(source, rules):
    data = Path('src', source).read_text()
    for needle, replacement in rules:
        assert data.count(needle)==1, (source, needle)
        data = data.replace(needle, replacement)
    Path('build/probe', Path(source).name).write_text('#include "Probe.h"\n'+data)


def before(line, phase):
    return line, 'probe::mark(probe::'+phase+');\n    '+line


def after(line, phase):
    return line, line+'\n    probe::mark(probe::'+phase+');'


Path('build/probe').mkdir(exist_ok=True)
box = 'dynamics/box_step/'
instrument('world/World.cpp', [
    ('void World::step(Real dt) {', 'void World::step(Real dt) {\n    probe::Step timer;'),
    before('boxStep_.runFrame(', 'world')])
instrument(box+'ShapeTree.cpp', [
    before('const bool marked=', 'tree'),
    before('selfPairs(fresh,task);', 'leaves'),
    before('std::sort(fresh.begin()', 'queries'),
    before('if (matched==', 'sort')])
instrument(box+'ShapePairs.cpp', [
    after('const bool newGeometry = updateShapes(bodies,task);', 'shapes'),
    ('if (!tree_.findPairs(task)) return;', 'const bool changed=tree_.findPairs(task); probe::mark(probe::tree); if (!changed) return;'),
    before('search.run(pairs);', 'candidates'),
    before('scan(0,count,far,pairs,nullptr);', 'blocks'),
    after('scan(0,count,far,pairs,nullptr);', 'narrow'),
    before('round.jobs(FrameStage::search,blocks.size()+rebuild,[&]', 'blocks'),
    before('merge(blocks,pairs);', 'narrow'),
    before('if (empty && (newPose', 'publish'),
    after('search.run(pairs);', 'merge')])
instrument(box+'Prepare.cpp', [
    before('const auto result=plan.fill<false>', 'slots'),
    before('out.sameTopology=result.same', 'prepare'),
    before('if (count) ColorPass{out.task}', 'slots'),
    before('bool dropped=false;', 'prepare')])
instrument(box+'Frame.cpp', [
    before('geometry_.collect(', 'gaps'),
    before('prepare(frame.list,', 'properties'),
    before('updateSchedule(schedule_', 'compact'),
    after('updateSchedule(schedule_,frame.list,frame.data,last_);', 'color'),
    ('probe::mark(probe::color);', 'probe::mark(probe::color); probe::plan(schedule_,frame.list,frame.data);'),
    before('frame.advance(', 'pack'),
    before('if (frame.wide) frame.wide->finish', 'solve'),
    before('store(frame.list,last_);', 'unpack'),
    before('frame.finish(geometry_', 'store'),
    before('started_=true;', 'finish')])
instrument(box+'SolverTask.cpp', [
    ('for (long spins=0;', 'const auto t=probe::Clock::now();\n        for (long spins=0;'),
    ('stage.completionCount.store(0,', 'probe::waited(t); stage.completionCount.store(0,')])
instrument(box+'Wide.cpp', [])
