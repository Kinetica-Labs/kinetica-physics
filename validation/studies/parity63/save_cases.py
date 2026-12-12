"""Сохранить исходные строки case_table.py --check до удаления его временного каталога."""
import ctypes
import os
from pathlib import Path
import select
import time

# Только отдельный TMPDIR этого опыта. Прибор открывает файл после последней клетки.
tmp=Path('raw/case-temp')
for _ in range(3600):
    dirs=[p for p in tmp.glob('tmp*') if p.is_dir()]
    if dirs:
        break
    time.sleep(2)
else:
    raise RuntimeError('Проверка не запустилась')
assert len(dirs)==1
lib=ctypes.CDLL(None,use_errno=True)
fd=lib.inotify_init1(0)
assert fd>=0
assert lib.inotify_add_watch(fd,os.fsencode(dirs[0]),0x100)>=0  # IN_CREATE
rows=dirs[0]/'rows.jsonl'
while not rows.exists():
    if not select.select([fd],[],[],7200)[0]:
        raise RuntimeError('Нет таблицы случаев')
    os.read(fd,4096)
os.link(rows,'raw/case-rows.jsonl')
os.close(fd)
