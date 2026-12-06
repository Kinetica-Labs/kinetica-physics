---
name: verify
description: Run kinetica-physics on the free Windows stand to observe a change at its surface (studies, gpu probes, the viewer window) — never on the local machine.
---

# Проверка на свободной машине

Всё, что собирается и запускается, — только на стенде `PC@192.168.1.2` (ключ SSH, без пароля; адрес меняется — переменная
`KP_STAND`, тот же ли стенд — по ключу ED25519 `SHA256:S2RW5Z…Zra0Q`, имя DESKTOP-N3RC7NA); рабочая машина
пользователя занята. Сценарии связи — `build/remote/` (вне git): `rrun.sh '<PowerShell>'` выполняет команду в
`C:\Users\sshuser\CODE\kinetica-gpu`, `sync.sh [цели…]` передаёт дерево (файлы git и новые) и собирает их там.
Дерево `C:\Users\sshuser\CODE\kinetica-physics` принадлежит воротам (`gate.py`) — не трогать.

- Сборка: `build/remote/sync.sh` (всё) или `sync.sh gpu-probe` (одна цель); итог — строка `BUILD_EXIT=` в
  `build/remote/last-build.txt`. Отказ без строки `error` бывал от пересоздания проекта — повторить сборку цели.
- Ответ физики: `.\build\validation\studies\study-state-hash.exe 60` против сборки до правки на той же машине и против эталона
  `docs/reports/data/state-hash.txt` (переписан 2026-12-04 по ответу стенда). Перед отправкой — весь `ctest --test-dir build`:
  29 из 31, два теста `no-libm*` — сценарий `sh`, на Windows не запускаются (сверять `llvm-nm -u` вручную).
  То же в сборке без видеокарты `build-gcc` (g++, `KP_GPU=OFF`): `ctest --test-dir build-gcc` — тоже 29 из 31 (в обеих идут
  `mass-mode-hash` — массовый режим на процессоре против эталона карты — `mass-mode-joints` — сочленения роботов — `mass-mode-bodies` — силы извне и ведомые тела — и `mass-mode-sleep` — сон островов); упавшую программу
  запускать с пределом времени (окно ошибки Windows держит процесс), например `subprocess.run(..., timeout=…)`.
- Ворота `gate.py --remote` в этом каталоге до итога не доходят: программ `ref` нет, мерки падают
  (`KeyError: 'scene'`). Вместо них — хэш против сборки до правки (clang при 1 и 12 потоках, `KP_STEP_MEMORY=check`, g++ —
  каталог `build-gcc`, компилятор `..\kinetica-physics\tools\gcc\mingw64\bin`), `case_table.py --check`,
  `code_metrics.py --check` в копии с `git init` (здесь нет git), скорость — попеременно с `..\kinetica-head` (сборка
  `git archive HEAD`), `BENCH=14 compare-ours realtime 8` одним потоком на закреплённом ядре.
- Карта: `.\build\gpu\gpu-probe.exe` (Э1, G1, G2 бит в бит с CPU; float), `gpu-spheres.exe N кадров подшагов проходов ω
  масштаб усреднять слоёв` (массовый режим), время — наименьшее из прогонов, одним потоком на ядре — `start /affinity 0x100`.
- Окно: виден только процесс, запущенный в сеансе пользователя — задача планировщика `kp-viewer` (`schtasks /Run`),
  она запускает `run-viewer.cmd`. Без монитора кадр OpenGL на экран не доходит — ключ окна `--present gdi`. Проверять
  глазами: задача `kp-shot` пишет `desktop.png` (снимок рабочего стола), забрать `scp` и посмотреть.
- Окну и приборам нужны `libc++.dll` и `libunwind.dll` из `tools\llvm-mingw-*\bin` рядом с exe, если их запускают не
  из `rrun.sh` (там путь добавлен).
