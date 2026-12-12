"""Парные часы P10. Изменяется только расчёт четырёх зазоров на копии исходника."""
import fcntl
from pathlib import Path
import signal
import subprocess
import measure as m

V=Path('validation/studies/parity63')
BUILD=Path('p9/build')
CPP=['taskset','-c','10,11,22,23','g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off',
     '-Ip9/include','-Ip9/src/dynamics/box_step','-Iengines','-I'+str(V)]


def build():
    def call(*cmd):
        subprocess.run(list(map(str,cmd)),check=True)
    call(*CPP,V/'GapChecks.cpp','bin/P9.a','-lpthread','-o','bin/gapChecks')
    call('bin/gapChecks')
    src=Path('p9/src/dynamics/box_step/Recycle.cpp').read_text()
    key='    Real least=std::numeric_limits<Real>::infinity();'
    fast='''    if (gaps && entry.count==4) {
        out.distance=std::max(Real(0),fourGaps(e,qa,qb,dc,*gaps));
        return true;
    }
'''
    assert src.count(key)==1
    (BUILD/'Recycle-P10.cpp').write_text('#include "Gaps4.h"\n'+src.replace(key,fast+key))
    call(*CPP,'-c',BUILD/'Recycle-P10.cpp','-o',BUILD/'Recycle.cpp.o')
    call('cp','bin/P9.a','bin/P10.a')
    call('ar','rcs','bin/P10.a',BUILD/'Recycle.cpp.o')
    call(*CPP,'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE',BUILD/'parity.cpp','bin/P10.a','-lpthread','-o','bin/P10')


def run():
    signal.signal(signal.SIGCONT,m.resume)
    def trace(path):
        return [l for l in (path/'log').read_bytes().splitlines() if l.startswith(b'{"frame":')]
    with (m.ROOT/'cpu8.lock').open('a') as lock:
        for scene in ('stack-pyr385-j','heap-64'):
            for i in range(1,6):
                dest=m.ROOT/'gaps4'/scene/str(i)
                fcntl.flock(lock,fcntl.LOCK_EX)
                for e in (('P10','P9') if i%2 else ('P9','P10')):
                    m.measure(e,scene,4,dest/e,True,lock)
                fcntl.flock(lock,fcntl.LOCK_UN)
                assert trace(dest/'P10')==trace(dest/'P9')


if __name__=='__main__':
    if not Path('bin/P10').exists():
        build()
    run()
