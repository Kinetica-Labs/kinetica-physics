"""Стоимость упорядочения. Запуск в подкаталоге p6 после instrument.py P6."""
from pathlib import Path
import subprocess
import instrument as lab

OUT=Path('build/order')
DIAG=Path('build/diag')
FLAGS=lab.CPP+['-Iinclude','-I'+str(lab.STEP),'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE']


def build():
    OUT.mkdir(exist_ok=True)
    lab.OUT=OUT
    pairs=lab.copy(Path('build/ShapePairs-P8.cpp'),[], '')
    obj=OUT/'ShapePairs.cpp.o'
    subprocess.run(FLAGS+['-c',pairs,'-o',str(obj)],check=True)
    subprocess.run(['cp','bin/P6.a','bin/P8.a'],check=True)
    subprocess.run(['ar','rcs','bin/P8.a',str(obj)],check=True)
    subprocess.run(FLAGS+['build/parity.cpp','bin/P8.a','-lpthread','-o','bin/P8'],check=True)
    main=lab.copy(DIAG/'parity.cpp',[
        ('    Stages stages;', '    Stages stages; Output detail;'),
        ('    watch.report(stages,world);','    watch.report(stages,world); detail.write();')
    ],'#include "ProbeOutput.h"\n')
    for engine in ('P6','P8'):
        source=lab.STEP/'ShapePairs.cpp' if engine=='P6' else Path('build/ShapePairs-P8.cpp')
        pairs=lab.copy(source,[
            ('    updateCandidates();','    updateCandidates();\n    ::candidates=int(candidates_.size());'),
            ('{ pair.reach = kSpeculation; continue;', '{ ++::recovered; pair.reach = kSpeculation; continue;'),
            ('    const auto& neighbors = tree_.update','    KP_TIMER(tree,Tree);\n    const auto& neighbors = tree_.update')
        ],lab.EXTERN+'#include "Probe.h"\n')
        subprocess.run(FLAGS+[main,pairs,'build/diag/Continuous.cpp','build/diag/Gjk.cpp','bin/'+engine+'.a',
                   '-lpthread','-o','bin/fine-'+engine],check=True)


if __name__=='__main__':
    build()
