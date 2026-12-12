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
instrument('collision/CandidateMemory.cpp', [
    before('moved_.assign(bodies.size(), 0);', 'tree'),
    before('queryMoved(moved,jobs,fresh);', 'leaves'),
    before('std::sort(fresh.begin()', 'queries'),
    after('fresh.end(), candidates_.begin());', 'sort')])
instrument(box+'ShapePairs.cpp', [
    after('const bool newGeometry = updateShapes(bodies);', 'shapes'),
    after('tree_.update(shapes_,reach,bounds,&changed,jobs);', 'tree'),
    before('search.run(pairs);', 'candidates'),
    before('scan(0,count,far,pairs,nullptr);', 'blocks'),
    after('scan(0,count,far,pairs,nullptr);', 'narrow'),
    before('boxstep::dispatch(blocks.size(),[&]', 'blocks'),
    before('merge(blocks,pairs);', 'narrow'),
    before('if (empty && (newPose', 'publish'),
    after('search.run(pairs);', 'merge')])
instrument(box+'Prepare.cpp', [
    before('if (count) ranges(count,kParallelContacts', 'slots'),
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
instrument(box+'ColorPass.h', [
    ('for (long spins=0;', 'const auto t=probe::Clock::now();\n        for (long spins=0;'),
    ('++spins) relax(spins);', '++spins) relax(spins);\n        probe::waited(t);')])
instrument(box+'Wide.cpp', [])
