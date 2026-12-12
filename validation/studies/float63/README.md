# Проверка смешанной точности

Компилировать и запускать на стенде Ubuntu в своём каталоге. У `rounds.py` фиксированы место входов `~/CODE/kp-scenes`, ядро 9 для измерения, HT-сосед 21 и ядро 10 для управления. До независимого повтора зарезервировать свою пару и подставить её номера. Убедиться, что входы совпадают с `results/sources.sha256` из [архива](../../../docs/reports/data/float63-2026-12-12/raw.tar.xz). В архиве копии исходных 16 файлов лежат в `inputs`. Для другого пути заменить путь чтения данных во всех сценариях, не перезаписывая общие входы.

## Сборки

Сначала перенести исходную ревизию `60ce3d504e12966881d0df594f4767a869ce3159` через `build/remote/lsync.sh` с указанием своего `KP_LDIR`. Сборка Release, `-DKP_GPU=OFF`, g++ 11.4. В независимом каталоге повторить команды с нуля. В каталоге стенда сохранить исполняемый файл и библиотеку исходной ревизии.

```bash
mkdir -p bin results
cp build/validation/engines/compare-ours bin/K
cp build/src/libkinetica-physics.a bin/base.a
cp build/validation/studies/study-overlap-spread bin/
```

Перенести ревизию эксперимента в тот же каталог стенда. Отдельно передать исходники Box3D `be8c7318901dbb14b9fbb26fe0a7a48850f53b0e` в `research/refs/box3d`. Команды ниже запускаются из корня снимка. Сборки и функциональные проверки ограничены процессорами 10, 11, 22, 23.

```bash
export KP_THREADS=1
taskset -c 10,11,22,23 cmake --build build -j 4
cp build/validation/engines/compare-ours bin/N
taskset -c 10,11,22,23 cmake -S research/refs/box3d -B build/box3d -DCMAKE_BUILD_TYPE=Release \
    -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DBOX3D_BENCHMARKS=OFF
taskset -c 10,11,22,23 cmake --build build/box3d --target box3d -j 4
taskset -c 10,11,22,23 g++ -O3 -DNDEBUG -std=c++17 -ffp-contract=off -Iresearch/refs/box3d/include \
    validation/engines/box3d.cpp build/box3d/src/libbox3d.a -lpthread -o bin/B
sha256sum bin/K bin/B bin/N ../kp-scenes/*.txt > results/sources.sha256
```

Для анализа из нового рабочего каталога также скопировать в нём 16 исходных текстовых файлов сцен в `inputs/`.

Для базового отпечатка дополнительной пирамиды надо связать обновлённый `StateHash.cpp.o` с `bin/base.a`. Это сделано в `verify.sh` архива. В `check5.sh` отдельно собран тот же модуль пружин без `-mavx2` и поставлен в строку связывания перед библиотекой N. В обычной сборке отключить AVX2 можно через `-DKP_HOST_AVX2=OFF`.

## Запуск и восстановление после обрыва

```bash
v=validation/studies/float63
python3 "$v/rounds.py" quality long KB
python3 "$v/rounds.py" window window K
python3 "$v/rounds.py" time time KNB
python3 "$v/rounds.py" quality long N
python3 "$v/rounds.py" window window N
python3 "$v/extra.py"
```

После съёма качества и хэшей можно отдельно запустить хронометраж в фоне из каталога снимка. Команда продолжает измерения с первой незавершённой программы, сверяя сохранённые контрольные суммы.

```bash
nohup taskset -c 10 nice -n 19 ionice -c3 bash validation/studies/float63/dispatch.sh </dev/null >>dispatch.log 2>&1 &
```

Текущие пробы записываются в `raw/time/load.jsonl` и `raw/time/system.jsonl`. При занятости хотя бы одного из CPU9 и CPU21 выше 25 % или load1 от 12 диспетчер спит до следующей минутной пробы. Перед каждым запуском на свободном стенде он делает секундную проверку. Если во время программы средняя загрузка CPU21 выше 25 % либо по завершении load1 от 12, вся тройка откладывается. Файлы `raw/time/RESTORED` и `raw/stages/DONE` отмечают готовность кругов и стадий. Флаг `results5/timing.done` появляется после успешной записи `results5/timing.json`.

Первичные строки каждого запуска в `raw`, рядом журнал секундных проб загрузки `load.jsonl`. Блокировка `bin/bench.lock` исключает наложение запусков в каталоге. Можно повторить команду после потери SSH. Завершённый запуск используется повторно только при совпадении параметров и SHA-256 входа, программы, stdout и stderr. Новая серия с другими входами требует нового каталога. Включён `TRACE`, сон выключен. В основной серии перед измерением дополнительно требуется минутная средняя нагрузка машины ниже 12. Пока стенд перегружен, временные измерения приостановлены. На первом этапе ожидания требовалось десять свободных секунд подряд. Журнал `wait.log` и `wait-quiet.py` находятся в архиве. После распоряжения комитета от 04:56 диспетчер перешёл к опросу раз в минуту на занятом стенде, с новым условием load1 < 12. Для финального кандидата счёт ответа и окна идёт на 10, 11, 22, 23 с `nice -n 19`. Первоначальные K и B для этих проверок были записаны на свободной паре 9/21. Для прогонов ответа время никогда не учитывается. Суффикс последней цифры у тройки — попытка с нуля. Если в серии из пяти попыток все загрязнены, `extra.py` восполняет пропуск с номера 5, сохраняя порядок двигателей. Затем идут отдельные пары по стадиям. Время запусков с пересчётом перекрытий или диагностическим счётчиком не входит в сравнение кадра.

```bash
taskset -c 10,11,22,23 build/tests/unit-tests
taskset -c 10,11,22,23 ctest --test-dir build --output-on-failure
taskset -c 10,11,22,23 env KP_REALTIME=1 build/validation/studies/study-standard-scenes results/Nstandard.jsonl 600
taskset -c 10,11,22,23 python3 validation/case_table.py --check
taskset -c 10,11,22,23 python3 validation/code_metrics.py --check
for n in 1 4 12; do
    taskset -c 10,11,22,23 env KP_THREADS="$n" build/validation/studies/study-state-hash 60 > "results/N60-t$n"
    diff docs/reports/data/state-hash.txt "results/N60-t$n"
    taskset -c 10,11,22,23 env KP_THREADS="$n" build/validation/studies/study-state-hash 600 realtime > "results/N600-t$n"
done
taskset -c 10,11,22,23 env KP_STEP_MEMORY=check build/validation/studies/study-state-hash 60 > results/N60-mem
taskset -c 10,11,22,23 g++ -O3 -DNDEBUG -ffp-contract=off -std=c++17 -Iinclude "$v/Galilean.cpp" build/src/libkinetica-physics.a -lpthread -o bin/galilean
taskset -c 10,11,22,23 bin/galilean
taskset -c 10,11,22,23 python3 "$v/stress.py"
taskset -c 10,11,22,23 python3 "$v/determinism.py"
taskset -c 10,11,22,23 bash "$v/precise.sh"
taskset -c 10,11,22,23 bash "$v/replay.sh"
taskset -c 10,11,22,23 bash "$v/peaks.sh" > raw/replay/peaks.txt
for exe in bin/study-overlap-spread build/validation/studies/study-overlap-spread; do
    taskset -c 10,11,22,23 "$exe" pile 5 16
done
```

В опыте N5 перегрузка стенда потребовала ограничить нагрузку на процессор и диск через `nice -n 19 ionice -c3`. Для `case_table.py --check` выполнялся `taskset -c 10 nice -n 19 ionice -c3 bash single.sh` из архива. Временный прибор использует один рабочий поток. Программа проверки, набор клеток, число проб и пороги не меняются. Полученные JSONL сохранены в `results5/cells.jsonl`. Для воспроизведения только проверки при свободном стенде достаточно обычной команды выше.

У `code_metrics.py` проверка ссылок требует списка файлов в Git. В снимке rsync на стенде для этого использовался локальный технический индекс. `stress.py` и `determinism.py` собирают отдельные приборы из копий исходных файлов в `raw`. Продуктовые исходники и измеряемые программы не меняются. Ключи вида `N1`, `N4`, `N12` в каталоге `raw/states` обозначают число потоков финальной N. В ранних каталогах `pilot1`, `quality1` и `window1` имя N1 означает пилот без порога ширины.

## Повтор анализа

Из распакованного сырья или каталога завершённого опыта выполнить следующую команду, указав путь к каталогу с `raw` и `results`. Нужен Python 3.10 или новее. Режим `--quality` работает независимо от таймера. Вторую команду можно выполнить после завершения пяти кругов и серий по стадиям. Полная сводка сохраняет парные интервалы N/K, N/B и K/B по всем трём показаниям, а также среднее время кадра. Дополнительный `column400@2048` учитывается отдельной строкой.

```bash
python3 validation/studies/float63/summarize.py /путь/к/данным --quality > quality.json
python3 validation/studies/float63/summarize.py /путь/к/данным > summary.json
```

У `Galilean.cpp` столбцы — общая скорость в м/с, признак смешанного решения, число пар в Fast, импульс первой опоры в Н·с, максимальная абсолютная ошибка в Н·с и остаточное сближение в м/с.

В `results` есть промежуточные запуски. Для окончательной N5 использовать `results5`, а также `results/unit5.log`, `results/galilean.log` и `results/sources.sha256`. Вспомогательные программы `remaining.py`, `mandatory.sh` и `ctest5.sh` документируют возобновление после остановки из-за нагрузки. Прерванный CTest был начат заново. Показания первой незавершённой серии N4 (`first4/raw/time`) разбирает `pilot-table.py` с аргументом пути к архиву и `PYTHONPATH=validation/studies/float63`. Время N4 нельзя добавлять к времени N5.

В архиве остаются покадровые отпечатки, строки измерений перекрытий с индексами тел и частей, SHA-256 всех файлов поз и сами позы кадров пиков. Полные `*.poses` хранятся отдельно в каталоге опыта на стенде и могут быть восстановлены через `replay.sh` в новом каталоге. Итоги и ограничения приведены в [отчёте](../../../docs/reports/float63-2026-12-12.md).
