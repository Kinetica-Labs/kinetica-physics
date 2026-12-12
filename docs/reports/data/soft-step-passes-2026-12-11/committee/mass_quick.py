"""Хэши массового режима на процессоре (то же, что ctest mass-mode-hash → gpu_gate.py --quick), но при KP_THREADS=2:
на двух логических ядрах, отведённых под проверки, пул в 24 потока с ожиданием без сна не укладывается в предел времени.
Хэш от числа потоков не зависит (ворота сверяют 1, 4 и 12).

  python mass_quick.py путь/gpu-cubes.exe [ещё путь…]
"""
import os
import sys

sys.path.insert(0, os.path.join(os.getcwd(), 'validation'))
import gpu_gate  # noqa: E402

os.environ['KP_DEVICE'] = 'cpu'
reference = dict(line.rsplit(' ', 1) for line in gpu_gate.REFERENCE.read_text(encoding='utf-8').splitlines())
for program in sys.argv[1:]:
    gpu_gate.CUBES = program
    for scene in gpu_gate.QUICK:
        found = gpu_gate.cubes(scene, KP_THREADS=2)[1]
        print(('SAME ' if found == reference[scene] else 'DIFFER ') + program[-40:] + ' | ' + scene + ' | ' + found + ' | эталон ' + reference[scene], flush=True)
