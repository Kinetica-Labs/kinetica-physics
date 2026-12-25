"""P11. Удалить пары частей одного тела до первой сортировки. Только для копии P9."""
import fcntl
from pathlib import Path
import signal
import subprocess
import measure as m
import identical

OUT=Path('p9/build/owners')
FLAGS=['taskset','-c','10,11,22,23','g++','-O3','-DNDEBUG','-ffp-contract=off','-std=c++17',
       '-Iengines','-Ip9/include','-Ip9/src/dynamics/box_step']
HEADER='''#include <collision/CandidateMemory.h>
namespace kp {
struct PartBounds {
    const std::vector<Body>& shapes;
    const std::vector<CandidateMemory::Pair>& owners;
    Bounds operator()(int i,Real slack) const;
};
}
'''


def build():
    def call(*cmd):
        subprocess.run(list(map(str,cmd)),check=True)
    def source(path,changes):
        data=Path('p9/src',path).read_text()
        for a,b in changes:
            assert data.count(a)==1,a
            data=data.replace(a,b)
        dest=OUT/Path(path).name
        dest.write_text(HEADER+data)
        obj=str(dest)+'.o'
        call(*FLAGS,'-c',dest,'-o',obj)
        return obj
    OUT.mkdir(exist_ok=True)
    pairs=source('dynamics/box_step/ShapePairs.cpp',[
        ('void ShapePairSearch::updateCandidates() {',
         '''Bounds PartBounds::operator()(int i,Real slack) const {
    return shapeBounds(shapes[i],kSpeculation + kContactDistance + slack);
}

void ShapePairSearch::updateCandidates() {'''),
        ('    const auto bounds = [&](int i, Real slack) { return shapeBounds(shapes_[i],kSpeculation + kContactDistance + slack); };',
         '    const PartBounds bounds{shapes_,owners_};')])
    memory=source('collision/CandidateMemory.cpp',[
        ('    tree_.queryPairs([&](int a, int b) { candidates_.emplace_back(std::min(a, b), std::max(a, b)); });',
         '''    const auto* parts=fat.target<PartBounds>();
    tree_.queryPairs([&](int a, int b) {
        if (!parts || parts->owners[a].first!=parts->owners[b].first)
            candidates_.emplace_back(std::min(a,b),std::max(a,b));
    });'''),
        ('    StepArray<Pair> fresh;', '    const auto* parts=fat.target<PartBounds>();\n    StepArray<Pair> fresh;'),
        ('if (j != i && (!moved_[size_t(j)] || i < j)) fresh.emplace_back',
         '''if (j != i && (!moved_[size_t(j)] || i < j) && (!parts || parts->owners[i].first!=parts->owners[j].first))
                fresh.emplace_back''')])
    call('cp','bin/P9.a','bin/P11.a')
    call('ar','rcs','bin/P11.a',pairs,memory)
    call(*FLAGS,'-DKP_EQUAL_PRIVATE','-DKP_EQUAL_MODE','p9/build/parity.cpp','bin/P11.a','-lpthread','-o','bin/P11')


def run():
    signal.signal(signal.SIGCONT,m.resume)
    scenes=['editor-scene','heap-64']
    for s in scenes:
        assert identical.check('P11','P9',s)
    with (m.ROOT/'cpu8.lock').open('a') as lock:
        for s in scenes:
            for i in range(1,6):
                d=m.ROOT/'owners'/s/str(i)
                fcntl.flock(lock,fcntl.LOCK_EX)
                for e in (['P11','P9'] if i%2 else ['P9','P11']):
                    m.measure(e,s,32,d/e,True,lock)
                fcntl.flock(lock,fcntl.LOCK_UN)
                def trace(e):
                    return [l for l in (d/e/'log').read_bytes().splitlines() if l.startswith(b'{"frame":')]
                assert trace('P11')==trace('P9')


if __name__=='__main__':
    if not Path('bin/P11').exists():
        build()
    run()
