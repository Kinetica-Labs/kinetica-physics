"""Короткое сравнение двух снимков при настройке, без вывода по одному кругу."""
from pathlib import Path
import hashlib
import json
import signal
import sys
import measure as m


def main():
    signal.signal(signal.SIGCONT, m.resume)
    m.ROOT.mkdir(parents=True, exist_ok=True)
    binaries = ['bin/M', 'bin/equal', 'bin/Btime', 'bin/M0', 'bin/equal0', 'bin/previous', 'bin/previous-equal']
    hashes = {f: hashlib.sha256(Path(f).read_bytes()).hexdigest() for f in binaries}
    saved = m.ROOT/'binaries.json'
    if saved.exists():
        assert hashes == json.loads(saved.read_text())
    saved.write_text(json.dumps(hashes, indent=2))
    todo = []
    for cycle in range(1, int(sys.argv[2])+1):
        for scene in ('rain1000', 'heap-64'):
            for n in (1, 8, 12):
                engines = ('M0', 'previous', 'M', 'B') if n == 1 else ('previous', 'M', 'B')
                for engine in engines if cycle % 2 else engines[::-1]:
                    key = scene, n, cycle, engine
                    if not m.ROOT.joinpath(*map(str, key), 'ok').exists():
                        todo.append(key)
    while todo:
        key, cores, before, load, window = m.ready(todo)
        m.record(key, cores, before, load, window)
        if m.ROOT.joinpath(*map(str, key), 'ok').exists():
            todo.remove(key)
    (m.ROOT/'done').touch()


if __name__ == '__main__':
    main()
