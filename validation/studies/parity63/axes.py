"""Две независимые пробы SAT на общем двоичном файле, только для измерений."""
from pathlib import Path
import os
import subprocess
import instrument as lab
import replay

D = Path('build/axes')


def build():
    D.mkdir(exist_ok=True)
    lab.OUT=D
    src=Path('build/fine')
    flag='extern int trial;\n'
    main = lab.copy(src/'parity.cpp',[], '#include <cstdlib>\nint trial=std::atoi(std::getenv("P5"));\n')
    pairs=lab.copy(src/'ShapePairs.cpp',[
        ('    pairs.clear();','''    const SeparationMemory::Entry* old=nullptr;
    const SeparationMemory::Entry* end=nullptr;
    int first=-1,second=-1;
    pairs.clear();'''),
        ('if (reusable && empty && empty->recover(key,bodies,recycleExtent_)) continue;',
         '''if (reusable && empty && empty->recover(key,bodies,recycleExtent_)) {
            if (trial==1 && apart_.size()) {
                if (key[0]!=first || key[1]!=second) {
                    first=key[0]; second=key[1];
                    const auto range=apart_.range(first,second);
                    old=range.first; end=range.second;
                }
                while (old!=end && old->key<key) ++old;
                if (old!=end && old->key==key) far.kept.push_back(old);
            }
            continue;
        }''')],flag)
    hull=lab.copy(src/'HullVsHullAlgorithm.cpp',[
        ('sat::faceAxis(a, b, tie)', 'trial==2 ? probe5::faces(a,b,tie) : sat::faceAxis(a,b,tie)'),
        ('sat::faceAxis(b, a, tie)', 'trial==2 ? probe5::faces(b,a,tie) : sat::faceAxis(b,a,tie)')],flag+'#include "Axes.h"\n')
    flags=['-Iinclude','-I'+str(lab.STEP),'-DKP_EQUAL_MODE','-DKP_EQUAL_PRIVATE']
    subprocess.run(lab.CPP+flags+['-mavx2','-c',hull,'-o',str(D/'axis.o')],check=True)
    subprocess.run(lab.CPP+flags+[main,pairs,str(D/'axis.o'),'build/fine/Prepare.cpp','build/diag/Gjk.cpp',
                   'build/diag/Continuous.cpp','bin/P1.a','-lpthread','-o','bin/probe5'],check=True)


if __name__ == '__main__':
    build()
    os.environ['RUN_GROUP']='axes'
    replay.main(['control','keep','wide'])
