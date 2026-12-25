# Проверка потоков в BoxStep

Команды выполняются на Linux-стенде в своём каталоге. Нужны g++ 11.4,
CMake, Python 3.10, GNU ld и рабочий снимок с этими приборами.
Все сборки и проверки ответа идут под `taskset -c 10,11,22,23 nice -n 10 bash`.
Сборка Release, `-j 4`, GPU выключен. В CMake движка уже задан
`-ffp-contract=off`. Ни один скрипт не управляет чужими процессами.

## Задания на весь шаг и дерево Box3D

[Отчёт о планировщике](../../../docs/reports/boxstep-solver-linux-2026-12-12.md)
и [архив](../../../raw/box3d-linux/2026-12-12/threads63/solver.tar.gz)
относятся к одному опыту. В нём `previous` основной контрольной серии
означает `4ec81d4`. У M0 ревизия `9b2a28c`. В таблицах M используется
дерево исходников `7552c12d4adfada99a1bfb8fd2709cae19788118`.

### Пересчёт без запуска физики

Из корня этой ревизии на стенде, в новом пустом каталоге для данных,
под оболочкой сборки выполняется следующая последовательность.

```bash
root=$PWD
out=$(mktemp -d)
tar -xzf raw/box3d-linux/2026-12-12/threads63/solver.tar.gz -C "$out"
cd "$out"
ln -s "$root/validation" validation
ln -s "$root/docs" docs
bash validation/studies/threads63/audit.sh
```

Скрипт сравнивает хэши, проверяет выбор запусков по файлам `ok`,
показания физической линейки, число участников и хвосты, заново вычисляет
таблицы в `raw/final`, `raw/control`, `raw/diagnostic` и `raw/verified`.
Измерения сохраняются в исходных каталогах. Пустой файл `done` у серии
создаётся только после последнего запуска. Проверка интервалов охватывает
в том числе предварительные серии `screen` и `combined`. В `combined`
отдельный файл `run.py` подставляет вместо `previous` снимок `screen`.
Каталог `raw/rejected` содержит остановленную серию со старой пометкой
узлов. Она исключена из всех таблиц.

### Повтор со сборкой

Для точного снимка в чистой копии `4ec81d4` применить один патч
`raw/source-patches/retest.patch` из архива с помощью `git apply --index`
и сверить `git write-tree` с `retest.tree`. Другие патчи в этом же каталоге
применяются по отдельности к тому же родителю. Итоговые скрипты анализа
и проверки взять из текущей ревизии. Сверить `include`, `src`, `tests`
по `raw/verified/sources.sha256`. Архив и новый опыт держать раздельно.

Подготовить M0, оболочки, B, M и общие сцены по общему рецепту ниже
вплоть до `bash "$study/trace.sh"` включительно. Собрать `4ec81d4` в другой
чистой копии со своим `build` по тому же рецепту с `equal.sh`.
Из неё перенести `bin/M` и `bin/equal` в каталог нового опыта как
`bin/previous` и `bin/previous-equal`. Затем в новом опыте запустить
под оболочкой сборки с `set -euo pipefail` следующее.

```bash
study=validation/studies/threads63
mkdir -p raw/verified raw/probe
touch raw/{pool,equal}/done
bash "$study/reset.sh"
bash "$study/probe.sh" >raw/verified/probe.sha256
for n in 1 8; do
    PHASES_OUT=raw/probe/$n-phases.csv KP_THREADS=$n STRESS_PASS=verify STRESS_SCENE=rain1000 \
        bin/probe realtime 1 --box3d --hertz=7.5 >raw/probe/$n.csv
    cmp raw/probe/$n.csv raw/base/rain1000.csv
    spec=input/kp-scenes-canon/heap-64.txt
    PHASES_OUT=raw/probe/$n-heap-phases.csv KP_THREADS=$n FRAMES=120 EDITOR_SCENE="$spec" \
        KP_TOLERANCES="$spec.tol" bin/probe-equal hash >raw/probe/$n-heap
    cmp raw/equal/heap-64/base raw/probe/$n-heap
done
bash "$study/chain.sh"
touch raw/probe/done
for check in first viewer scalar race; do bash "$study/$check.sh"; done
bash "$study/check.sh" raw/verified raw/base
touch raw/verified/done
python3 validation/case_table.py --check
```

После снятия паузы и проверки загрузки выполнить замеры по одному
из корня опыта в отдельной оболочке. Привязку исполняемых файлов
к процессорам выбирает сам прибор. Повторный вызов с теми же файлами
продолжает серию, сохраняя уже готовые результаты.

```bash
set -euo pipefail
study=validation/studies/threads63
mkdir -p raw/{final,control,diagnostic}
exec 6>raw/timer.lock
flock -n 6
touch raw/{final,control,diagnostic}/adaptive raw/diagnostic/solver-task
python3 "$study/measure.py" final full
python3 "$study/summary.py" final
python3 "$study/landing.py" final
python3 "$study/solver_results.py" final
python3 "$study/measure.py" diagnostic stages
python3 "$study/phase_summary.py" diagnostic
python3 "$study/screen.py" control 5
python3 "$study/control.py" control
python3 "$study/solver_results.py" audit final diagnostic control
python3 "$study/physics.py"
```

Файл `solver-task` указывает, что `wait_main` измеряет время ведущего
после обхода блоков. При исходном запуске маски N=1/2/4/8 шли
с файлом `checking`, исключающим 10 и 11. Между основной частью
и N=12 проведены замеры стадий. После завершения проверок в исходной
серии `checking` снят. В повторе выше все замеры идут уже после проверок.
У `raw/log` в архиве сохранены команды, коды готовности и журналы.

После освобождения ядер таймера вернуться в оболочку сборки. Для полной
проверки стандартных сцен взять из распакованного архива только команды
`standard.sh`, `slope.sh` и `longM.sh` в каталоге `raw/log`. Переменная
`archive` ниже обозначает абсолютный путь к каталогу распаковки.

```bash
test -f raw/control/done
mkdir -p raw/log
touch raw/log/control.done
for check in standard slope longM; do
    bash "$archive/raw/log/$check.sh" >"raw/log/$check.log" 2>&1
done
python3 validation/studies/threads63/standard.py
```

Для каждой сборки проверяются все поля JSON, кроме двух показаний
часов, и отдельные файлы очертаний. Для K проверяется N=4, для M
проверяются N=1/4/12 против исходного N=1. В файлах без расширения
`M-1`, `M-4`, `M-12` и `K-4` записаны показания счётчика памяти.

## Предыдущие серии и общий рецепт сборки

Для повторения старых опытов целиком использовать приборы из `4ec81d4`.
В частности, у прежнего прибора `wait_sum` охватывает всех участников.

У итоговой сборки порог 16 однородных пачек в решателе и 32 при
отдельной упаковке. Архив `threads63/step16.tar.gz` содержит её
сырые измерения. Архив `threads63.tar.gz` содержит предыдущую серию
с порогом 32. Распаковывать архивы нужно в разные каталоги.

Чтобы получить более ранний вариант, подготовить отдельную чистую
копию итоговых исходников. Из корня этой копии до сборки выполнить
`git apply` с одним патчем из соответствующего архива.

* `raw/verified/m32.patch` из первого опыта возвращает вариант
  с порогом 32 и прежней очередностью модульных тестов.
* `raw/before/reproduce.patch` из итогового архива возвращает вариант
  с 16 пачками и прежней инициализацией пула. Для воспроизведения
  отказа после сборки запустить `bash validation/studies/threads63/first.sh`.
  В этом варианте скрипт должен остановиться на 121 контакте, если
  процессор поддерживает AVX2 и пул создал дополнительные потоки.

На стенде в двух отдельных копиях после применения патчей проверены
обе ведомости по 262 файла. Журнал находится в `raw/verified/patches.log`
итогового архива.

В дереве с историей Git подготовить входы, перенести их вместе со снимком.
Для базовой библиотеки нужны исходные заголовки, для расширенного отчёта
хэшей в обеих сборках нужен один и тот же StateHash.cpp.

```bash
mkdir -p input/base
git archive 9b2a28cdaf8dc459f3ec036938fdebc329cadd6c | tar -xf - -C input/base
git archive d971ad12eaed8198acb9f30f677c63701439bcab validation/engines | tar -xf - -C input
git show d971ad1:docs/reports/data/equal-conditions-linux-2026-12-12/scenes.zip >input/scenes.zip
unzip -q input/scenes.zip -d input
cp validation/studies/StateHash.cpp input/base/validation/studies/
```

Содержимое `research/refs/box3d` ревизии
`be8c7318901dbb14b9fbb26fe0a7a48850f53b0e` передаётся отдельно через
rsync. На стенде сверить наличие `input/kp-scenes-canon/*.txt` и
парных `.txt.tol`. Сборка в новом, пустом каталоге опыта исключает
повторное использование объектов с другим размером World.

```bash
mkdir -p bin raw/base raw/full raw/pool
cp ~/CODE/kinetica-float63/bin/B bin/B
cmake -S input/base -B input/base/build -DCMAKE_BUILD_TYPE=Release -DKP_GPU=OFF
cmake --build input/base/build -j 4 --target study-state-hash compare-ours
cp input/base/build/validation/engines/compare-ours bin/M0
cp input/base/build/src/libkinetica-physics.a bin/M0.a
cp input/base/build/validation/studies/study-state-hash bin/hash0
KP_THREADS=1 bin/hash0 60 box3d-all >raw/base/box3d-all
for scene in rain1000 pyramid1000; do
    KP_THREADS=1 STRESS_PASS=verify STRESS_SCENE=$scene bin/M0 realtime 1 --box3d --hertz=7.5 >raw/base/$scene.csv
done
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DKP_GPU=OFF
cmake --build build -j 4
cp build/validation/engines/compare-ours bin/M
study=validation/studies/threads63
bash "$study/box.sh"
bash "$study/equal.sh"
bash "$study/pool.sh"
bash "$study/trace.sh"
bash "$study/probe.sh"
bash "$study/chain.sh"
bash "$study/viewer.sh"
bash "$study/scalar.sh"
bash "$study/first.sh"
bash "$study/check.sh" raw/verified raw/base
python3 validation/case_table.py --check
```

`code_metrics.py` использует индекс Git для проверки ссылок.
В копии без истории нужно создать отдельный индекс из перечня файлов
снимка, включая отслеживаемые исходные данные под `raw/`.
Маркер `box3d-all` добавляет 21 сцену при 32 подшагах, 240/480 Гц.
Обычный аргумент `box3d` по-прежнему выдаёт одну строку пирамиды CI.
`pool.sh` оборачивает вызовы WorkerPool через GNU ld. Число участников
считается по первому заданию потока за весь процесс. Часы с обёрткой
не используются. В архиве итоговые результаты `pool.sh` находятся в
`raw/participants`, а результаты `trace.sh` в `raw/last/equal`.
`probe.sh` собирает дополнительные двоичные файлы из копий исходников
с часами. События измеряются без установки наблюдателя мира.
`viewer.sh` связывает исходники шага окна с двумя библиотеками
и запускает сцену 44 без графики. У проверочной копии исключена
панель ImGui посторонней сцены. Открытые окна не используются.
`scalar.sh` оставляет процессор и остальные объекты прежними, но
повторно собирает `Frame.cpp` без `KP_BOX_W8` и связывает этот объект
перед библиотекой каждого снимка. В этом запуске скалярный путь
проверяется на той же машине без переключателя алгоритма в ядре.
`first.sh` на стенде x86-64 начинает каждый опыт с новым пулом.
После касания пола 120, 121, 128, 249, 255 и 256 телами проверяются
биты FTZ и DAZ в следующих внешних заданиях. Дополнительно в одном
процессе после 121 контакта идёт StateHash для K без смены потоков.

## Замеры

Только после освобождения ядер 0–11 и соседей 12–23 выйти из режима
сборки и запустить из корня снимка в обычном окружении.

```bash
python3 -u validation/studies/threads63/measure.py final full
python3 validation/studies/threads63/summary.py final
python3 validation/studies/threads63/landing.py final
python3 -u validation/studies/threads63/measure.py diagnostic stages
python3 validation/studies/threads63/phase_summary.py diagnostic
python3 validation/studies/threads63/chain.py chain run
python3 -u validation/studies/threads63/measure.py repeat repeat
python3 validation/studies/threads63/summary.py repeat
python3 validation/studies/threads63/landing.py repeat
```

Первый процесс проверяет загрузку через `/proc/stat`, сам задаёт маску
дочернего процесса и откладывает запуск при нагрузке любого назначенного
ядра или его соседа выше 25%. Ожидание расширяет окно наблюдения от 1 до 45 с.
При возобновлении 12 декабря в 13:40 добавлена также проба за последнюю
секунду. Для допуска вся маска должна пройти в одном и том же окне.
При N=8 используются первые восемь свободных физических ядер в порядке
7, 6, 5, 4, 3, 2, 1, 0, 8, 9, 10, 11. В протоколе указана фактическая маска.
При наличии файла `adaptive` в каталоге допуска это правило действует
также для N=2 и 4. В измерениях оно включено с 14:01 после сильного
роста фоновой нагрузки. При N=1 всегда используется CPU 7.
Пять кругов на каждую пару, в чётных порядок движков обратный.
Когда доступны несколько масок, сначала используется самая широкая.
На время проверок на 10,11,22,23 файл `checking` в каталоге серии
исключает эти ядра и маску 12. Остальные запуски получают отметку
`checking` в протоколе. После завершения проверок снять свой маркер.
Времена процессов включают инициализацию и вывод. Времена кадров берутся
из прибора и содержат только вызовы шага. Сон отключён.

У повтора `repeat` отдельный каталог. На двух входах из 1000 кубов
и `heap-64` выполняются только N=1 и N=8. Круг с нечётным номером
начинается с одного потока, чётный с восьми. Запуски идут строго
по плану внутри каждого круга, без приоритета широкой маски.

При появлении `raw/final/pause` процесс завершится перед следующим
запуском. После снятия паузы удалить свой маркер и повторить команду.
Смена хэшей исполнимых файлов требует другого имени опыта.
Файл `ok` указывает подкаталог с принятым запуском. Прерванные записи
сохраняются отдельно, их нельзя считать кругами. Каждому запуску
соответствуют `run.json`, `log`, `err` и, кроме двух сцен stress, `ms.csv`.
Для разбора архива достаточно распаковать каталог `raw` и запустить
три команды с `summary.py`, `landing.py` и `phase_summary.py` без измерителей.
`summary.py` сверяет индексы кадров, итоговые хэши
двух куч у M, маски, нагрузку перед стартом и статистику с сырыми строками.

В `groups.csv` находятся медианы пяти p50, p99 и максимумов, худший
кадр всех кругов и медиана CPU с / с реального времени за процесс.
В `ratios.csv` даны отношения времён M к указанному основанию. Значение
меньше единицы означает ускорение. Интервал по логарифмам отношений
характеризует разброс пяти кругов. В столбцы `clean` попадают только
запуски или пары с загрузкой соседей не выше 25% за весь запуск.

В `scaling.csv` ускорение S равно отношению медиан p50 одного движка
при одном и N потоках. Эффективность равна S/N. Доля по Карпу–Флатту
`(N/S−1)/(N−1)` включает накладные расходы и шум. Для N=1 она
не определена. Отдельно показаны геометрическое среднее парных ускорений
и интервал Стьюдента 95% по логарифмам пяти отношений. `landing.csv`
делит решётку на два окна по первой положительной глубине в полу в verify.

В `P-phases.csv` и `B-phases.csv` для N=1 и 8 указаны медианы трёх
средних времён на кадр в мс. У P показания ожидания `wait_sum` суммируются
по всем потокам, а `serial_observed` описывает долю времени на известных
последовательных участках. У B источником служит `b3World_GetProfile`.
Участки решателя B входят в его полное время и могут пересекаться.

В итоговом опыте отдельный прибор `chain.sh` использует объектные
файлы `probe.sh` и новую копию `Frame.cpp`. Только в этом приборе
столбец `solve` включает исключительно время вызовов `Frame::solve`.
Сдвиг и остальное время подшагов прибавлены к `pack`, сумма прежняя.
При N=1 эти интервалы не пересекаются. Совпадение 120 покадровых
хэшей `heap-64` проверяется перед тремя запусками по 600 кадров на ядре 7.
Для повторного разбора `raw/chain` используйте
`python3 validation/studies/threads63/chain.py chain read`.
Измерения и прогноз для N=8 разделены в `result.csv`.

В окончательной серии после 270 запусков маска 12 ещё ожидала
освобождения ядер сборки. Основной прибор приостановлен между
запусками через свой файл `pause`. В этот интервал на свободных
ядрах выполнены `chain` и `diagnostic`. Затем на том же наборе
программ нужно продолжить `final full` без удаления записей `ok`.
Файлы двух серий с общим именем `raw/final` находятся в разных архивах.

## Дополнительные опыты с исходным порогом 32

В архиве `raw/trees/trees.patch` меняет только копию
`CandidateMemory.cpp`. Скрипт `raw/trees/prepare.sh` запускается на
ядрах сборки после создания отдельной чистой сборки в `verified` с
тем же исходным деревом, каталогом `verified/build` и результатами
`trace.sh` в `raw/last/equal`. Для нового опыта сначала взять
из архива только патч и скрипты. В корне снимка после освобождения
ядер выполнить `python3 raw/trees/pairs.py trees`, для перерасчёта
сохранённых данных использовать `python3 raw/trees/pairs.py trees read`.
Обозначение Q относится только к этому опыту.

Для повторного разбора тех же двоичных файлов Q на другом фоне
предусмотрена команда `python3 raw/tree-repeat/pairs.py tree-repeat read`.
Проба с заменой только порога цветового прохода с 32 на 16
выполнялась из `raw/short/build.sh`, её результаты читает
`python3 raw/short/pairs.py short read`. В пробе программа сравнения
задавала размер пула до физики, для проверки первого шага понадобился
отдельный процесс. Эти опыты и очередь ниже находятся в первом архиве.

С 13:53 одновременный запрос свободных ядер у трёх серий выполнял
`raw/queue/schedule.py`. Он выбирал ровно один следующий процесс.
Индивидуальные команды измерения выше восстанавливают серии по
отдельности. В общей очереди файлы `pause` и `adaptive` проверяются
в `raw/queue`, а `checking` ставится также в каталоге каждой серии.
При повторном запуске с тем же набором файлов `ok` и хэшами программ
команда `python3 raw/queue/schedule.py queue full` пропускает
завершённые запуски и обрабатывает оставшиеся.
