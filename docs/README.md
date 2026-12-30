# Как устроен движок: математика и код

Физический движок шестьдесят раз в секунду отвечает на три вопроса: **кто рядом, где касаются, с какой силой**. Эта книга выводит
каждый ответ из начала и показывает строки, которые его считают.

**Никогда не учили физику?** Начните с [нулевой главы](0-newton-and-euler.md): законы Ньютона и шаги Эйлера с кубиками, санками и мячом.
Во всех главах есть опыты «**Попробуй**»: их можно читать вслух ребёнку и сразу делать руками.

В главах 1–9 почти один порядок, от простого к трудному:

1. **Попробуй и простыми словами** — опыт с мячом, монетами или скрепками и мысль, понятная без формул.
2. **Игрушечный случай** — самая маленькая задача, в которой уже видно всё главное.
3. **Теорема** — точное утверждение; доказательство раскрывается по щелчку.
4. **Код** — настоящий отрывок движка, он раскрывается по щелчку. Проверка `book-code` сверяет каждый
   отрывок с движком и каждую ссылку между главами: книга, разошедшаяся с кодом, не проходит тесты.
5. **Где это ломается** — что будет, если убрать условие.

Торопитесь — читайте первые два пункта. Не верите на слово — третий. Собираетесь править движок — четвёртый и пятый.

## Путь одного кадра

```mermaid
flowchart TD
    A["Тела: место, поворот, импульсы"] --> B["Кто рядом?<br/>глава 2"]
    B --> C["Где касаются?<br/>глава 3"]
    C --> D["Кто с кем связан: острова<br/>глава 8"]
    D --> E["С какой силой?<br/>главы 4, 5, 6"]
    E --> F["Сдвинуть и повернуть<br/>глава 1"]
    F --> G["Не проскочил ли кто сквозь стену?<br/>главы 3 и 7"]
    G --> A
```

## Главы

| | Глава | Вопрос | Главный результат |
|---|---|---|---|
| 0 | [Ньютон и Эйлер с нуля](0-newton-and-euler.md) | почему мяч падает и как это считает компьютер? | поменяли местами две строчки, и пружина перестала взрываться |
| 1 | [Тело и движение](1-motion.md) | куда полетит брошенная книга? | три неточных шага складываются в один очень точный |
| 2 | [Кто рядом](2-neighbours.md) | как не сравнивать каждого с каждым? | высота дерева точного шага не больше 1,44 log₂ n |
| 3 | [Где касаются](3-contact.md) | далеко ли от тела до тела? | два тела превращаются в одно и точку |
| 4 | [Закон касания](4-contact-law.md) | какой силой отвечает пол? | что может стоять, то стоит |
| 5 | [Как найти силы](5-solvers.md) | как решить всё сразу и быстро? | почему высокий столбик нельзя решать по одному касанию |
| 6 | [Сочленения](6-joints.md) | как держатся маятник и цепь? | цепь решается за время, пропорциональное её длине |
| 7 | [Удары](7-impacts.md) | что происходит в миг удара? | в каком порядке считать удары и почему их бывает бесконечно много |
| 8 | [Один ответ до бита](8-repeatability.md) | почему ответ не меняется от числа потоков? | порядок действий задают номера тел, а не потоки |
| 9 | [Повороты и перемещения](9-rotations.md) | как пройти от колеса к миру и обратно? | повороты и перемещения — группа; её законы проверяет машина |

Каждая глава опирается только на предыдущие:

```mermaid
flowchart LR
    Z["0. Ньютон и Эйлер"] --> M["1. Движение"]
    Z --> N
    M --> L["4. Закон касания"]
    N["2. Кто рядом"] --> C["3. Где касаются"]
    C --> L
    L --> S["5. Решатели"]
    S --> J["6. Сочленения"]
    C --> I["7. Удары"]
    L --> I
    S --> R["8. Повторяемость"]
    M --> Q["9. Повороты"]
```

## Чьи это идеи

В одном кадре движка работают люди, которые жили в разные века. У каждой главы есть рассказ об одном из них.

| Что | Кто | Когда | Глава |
|---|---|---|---|
| три закона движения | [Исаак Ньютон](https://en.wikipedia.org/wiki/Philosophiae_Naturalis_Principia_Mathematica) | 1687 | [0](0-newton-and-euler.md) |
| шаг Эйлера | [Леонард Эйлер](https://mathshistory.st-andrews.ac.uk/Biographies/Euler/) | 1768 | [0](0-newton-and-euler.md) |
| две половинки толчка | [Жан Батист Деламбр, Карл Штёрмер, Лу Верле: каждый нашёл заново](https://en.wikipedia.org/wiki/Verlet_integration) | 1791, 1907, 1967 | [0](0-newton-and-euler.md) |
| кувырок книги | [Луи Пуансо](https://en.wikipedia.org/wiki/Tennis_racket_theorem) | 1834 | [1](1-motion.md) |
| дерево, которое само держит равновесие | [Георгий Адельсон-Вельский и Евгений Ландис](https://en.wikipedia.org/wiki/AVL_tree) | 1962 | [2](2-neighbours.md) |
| сложение и разделение выпуклых тел | [Герман Минковский](https://mathshistory.st-andrews.ac.uk/Biographies/Minkowski/) | около 1900 | [3](3-contact.md) |
| GJK, расстояние между телами | [Элмер Гилберт, Дэниел Джонсон, Сатия Кирти](https://en.wikipedia.org/wiki/Gilbert%E2%80%93Johnson%E2%80%93Keerthi_distance_algorithm) | 1988 | [3](3-contact.md) |
| обрезка грани гранью | [Айвен Сазерленд и Гэри Ходжман](https://en.wikipedia.org/wiki/Sutherland%E2%80%93Hodgman_algorithm) | 1974 | [3](3-contact.md) |
| законы трения | [Гийом Амонтон и Шарль Кулон](https://en.wikipedia.org/wiki/Friction) | 1699, 1781 | [4](4-contact-law.md) |
| механика с «либо — либо» | [Жан Жак Моро](https://en.wikipedia.org/wiki/Jean_Jacques_Moreau) | 1963 | [4](4-contact-law.md) |
| проходы | [Карл Гаусс и Людвиг Зейдель](https://en.wikipedia.org/wiki/Gauss%E2%80%93Seidel_method) | 1823, 1874 | [5](5-solvers.md) |
| точное решение, $LL^T$ | [Андре-Луи Холецкий](https://mathshistory.st-andrews.ac.uk/Biographies/Cholesky/) | 1924, посмертно | [5](5-solvers.md) |
| работа связей и множитель $\lambda$ | [Иоганн Бернулли и Жозеф Луи Лагранж](https://en.wikipedia.org/wiki/Virtual_work) | 1710-е, 1788 | [6](6-joints.md) |
| отскок | [Исаак Ньютон](https://en.wikipedia.org/wiki/Coefficient_of_restitution) | 1687 | [7](7-impacts.md) |
| маленькая ошибка, которая растёт | [Эдвард Лоренц](https://en.wikipedia.org/wiki/Edward_Norton_Lorenz) | 1961 | [8](8-repeatability.md) |
| округление до бита, IEEE 754 | [комитет, где главным был Уильям Кэхэн](https://en.wikipedia.org/wiki/IEEE_754) | 1985 | [8](8-repeatability.md) |
| повороты и кватернионы | [Олинд Родриг и Уильям Гамильтон](https://mathshistory.st-andrews.ac.uk/Biographies/Hamilton/) | 1840, 1843 | [9](9-rotations.md) |

## Кадр по кускам

Дональд Кнут предлагал писать программу как рассказ для человека: в том порядке, в каком её легче понять, и по частям, у каждой из
которых есть имя. Попробуем на главной функции основного шага, [`solveFrame`](../src/dynamics/realtime/RealtimeStep.cpp). К её началу
соседи и точки касания уже найдены. Она целиком — это шесть фраз:

> ⟨Кто с кем связан⟩ → ⟨Кто стоит⟩ → ⟨Удары⟩ → ⟨Кому какой решатель⟩ → ⟨Толчки и сдвиги⟩ → ⟨Запомнить и остановиться⟩

<details><summary>⟨Кто с кем связан⟩ и ⟨Кто стоит⟩ — глава 8</summary>

Тела, которые касаются, живут на одном острове; чужие острова друг другу не мешают ([острова](8-repeatability.md#острова)). Остров, где ничего
не меняется, считать незачем ([покой](8-repeatability.md#покой--это-неподвижная-точка)).

[`src/dynamics/realtime/RealtimeStep.cpp`](../src/dynamics/realtime/RealtimeStep.cpp)

```cpp
// Разбить тела на острова. Остров, который стоит на месте, решать не нужно.
const Islands islands(frame.bodies, m_now.edges, frame.joints);
const RestingIslands::FrameContext context{frame.bodies, frame.joints, m_now.edges, islands, m_contactSearch};
m_resting.findResting(context, m_last.edges, frame.gravity, frame.step.h);
```

</details>
<details><summary>⟨Удары⟩ — глава 7</summary>

Отскок случается в свой миг, а не в конце кадра, поэтому он считается раньше обычных толчков
([приём](7-impacts.md#приём-удар-внутри-кадра-которого-решатель-не-заметит)).

[`src/dynamics/realtime/RealtimeStep.cpp`](../src/dynamics/realtime/RealtimeStep.cpp)

```cpp
// Упругие удары — до подшагов, каждый в свой миг.
ElasticImpacts impacts(frame);
if (frame.contacts.hasRestitution) impacts.strike();
```

</details>
<details><summary>⟨Кому какой решатель⟩ — главы 5 и 6</summary>

Небольшой остров решается точно, большая куча — проходами, цепь — своим способом
([три цены](5-solvers.md#три-цены-за-одно-и-то-же), [кто чем решается](6-joints.md#кто-чем-решается)).

[`src/dynamics/realtime/RealtimeStep.cpp`](../src/dynamics/realtime/RealtimeStep.cpp)

```cpp
// Решить, какой решатель берёт какое касание и какое сочленение.
JointSolver jointSolver(frame.joints, frame.bodies, frame.bodyData, m_jointImpulses, frame.step.h);
FrameSolver solver(frame, m_schedule, m_resting);
const ContactPlan& plan = solver.planContacts(islands, jointSolver.pointLocks(), runner);
```

</details>
<details><summary>⟨Толчки и сдвиги⟩ — главы 0, 1 и 4</summary>

Восемь раз за кадр: силы толкают, касания отвечают, тела сдвигаются. Это те самые [толчок и сдвиг](0-newton-and-euler.md#компьютер-рисует-мультик)
Эйлера, а между ними — [закон касания](4-contact-law.md#закон).

[`src/dynamics/realtime/RealtimeStep.cpp`](../src/dynamics/realtime/RealtimeStep.cpp)

```cpp
// Подшаги: силы, импульсы касаний и сочленений, сдвиг тел.
solver.runSubsteps(jointSolver, runner);
```

</details>
<details><summary>⟨Запомнить и остановиться⟩ — главы 3 и 5</summary>

Найденные толчки пригодятся в следующем кадре: он почти такой же. И последнее дело — проверить, не проскочил ли кто сквозь стену
([когда они встретятся](3-contact.md#когда-они-встретятся)).

[`src/dynamics/realtime/RealtimeStep.cpp`](../src/dynamics/realtime/RealtimeStep.cpp)

```cpp
// Запомнить импульсы: с них начнётся следующий кадр.
jointSolver.finishFrame(frame.states, m_reactions, frame.substeps);
solver.storeImpulses(runner);
impacts.restoreFrameStart();
```

</details>

## Где что объяснено

| Слово | Где |
|---|---|
| ускорение, сила, масса | [второй закон](0-newton-and-euler.md#второй-чем-тяжелее-тем-труднее-разогнать) |
| импульс | [третий закон](0-newton-and-euler.md#третий-толкнул--толкнули-тебя), [что помнит тело](1-motion.md#что-помнит-тело) |
| кадр, шаг, метод Эйлера | [мультик](0-newton-and-euler.md#компьютер-рисует-мультик) |
| порядок точности | [короткий кадр](0-newton-and-euler.md#насколько-короткий-кадр-нужен), [три шага](1-motion.md#теорема-из-трёх-шагов-получается-один-очень-точный) |
| момент инерции, вращение | [двойники](0-newton-and-euler.md#вращение-те-же-законы-другие-буквы), [книга](1-motion.md#игрушечный-случай-почему-книга-переворачивается) |
| тензор, запись Эйнштейна, Грам — Шмидт | [тензор без страха](1-motion.md#тензор-без-страха) |
| дерево коробок | [как не сравнивать всех](2-neighbours.md#простыми-словами) |
| GJK, расстояние между телами | [идти к нулю](3-contact.md#gjk-идти-к-нулю-и-знать-сколько-осталось) |
| разделяющая ось | [если перекрылись](3-contact.md#если-уже-перекрылись-теорема-о-разделяющей-оси) |
| трение, конус Кулона | [закон касания](4-contact-law.md#закон), [проекция](4-contact-law.md#проекция-на-конус) |
| проходы, метод Ньютона | [быстро](5-solvers.md#проходы-быстро-и-приближённо), [точно](5-solvers.md#внутри-круга-метод-ньютона) |
| маятник, цепь | [игрушечный случай](6-joints.md#игрушечный-случай-маятник), [длинная цепь](6-joints.md#длинная-цепь) |
| отскок | [закон удара](7-impacts.md#закон-удара) |
| остров, покой, сон | [острова](8-repeatability.md#острова), [покой](8-repeatability.md#покой--это-неподвижная-точка) |
| кватернион, группа | [теорема](9-rotations.md#теорема) |

<details><summary>Какой файл движка в какой главе показан</summary>

<!-- указатель кода -->

| Файл | Глава |
|---|---|
| [`examples/Euler.cpp`](../examples/Euler.cpp) | [0](0-newton-and-euler.md) |
| [`src/body/Body.hpp`](../src/body/Body.hpp) | [1](1-motion.md), [9](9-rotations.md) |
| [`src/body/BodyState.cpp`](../src/body/BodyState.cpp) | [0](0-newton-and-euler.md) |
| [`src/body/FreeFlight.hpp`](../src/body/FreeFlight.hpp) | [7](7-impacts.md) |
| [`src/body/MassFrame.cpp`](../src/body/MassFrame.cpp) | [1](1-motion.md) |
| [`src/body/MotionState.hpp`](../src/body/MotionState.hpp) | [1](1-motion.md) |
| [`src/body/PoseIntegration.hpp`](../src/body/PoseIntegration.hpp) | [1](1-motion.md) |
| [`src/collision/DynamicTree.hpp`](../src/collision/DynamicTree.hpp) | [2](2-neighbours.md) |
| [`src/collision/ShapeTree.hpp`](../src/collision/ShapeTree.hpp) | [2](2-neighbours.md) |
| [`src/collision/contact_patch/ReducePatch.hpp`](../src/collision/contact_patch/ReducePatch.hpp) | [3](3-contact.md) |
| [`src/collision/narrowphase/Gjk.hpp`](../src/collision/narrowphase/Gjk.hpp) | [3](3-contact.md) |
| [`src/collision/narrowphase/HullClip.hpp`](../src/collision/narrowphase/HullClip.hpp) | [3](3-contact.md) |
| [`src/collision/narrowphase/Sat.cpp`](../src/collision/narrowphase/Sat.cpp) | [1](1-motion.md), [3](3-contact.md) |
| [`src/collision/narrowphase/TimeOfImpact.hpp`](../src/collision/narrowphase/TimeOfImpact.hpp) | [3](3-contact.md) |
| [`src/dynamics/Integrator.cpp`](../src/dynamics/Integrator.cpp) | [1](1-motion.md) |
| [`src/dynamics/Integrator.hpp`](../src/dynamics/Integrator.hpp) | [0](0-newton-and-euler.md) |
| [`src/dynamics/Islands.cpp`](../src/dynamics/Islands.cpp) | [8](8-repeatability.md) |
| [`src/dynamics/RestingIslands.hpp`](../src/dynamics/RestingIslands.hpp) | [8](8-repeatability.md) |
| [`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp) | [4](4-contact-law.md) |
| [`src/dynamics/cone_solver/ConeRounds.cpp`](../src/dynamics/cone_solver/ConeRounds.cpp) | [5](5-solvers.md) |
| [`src/dynamics/cone_solver/ProximalRound.cpp`](../src/dynamics/cone_solver/ProximalRound.cpp) | [5](5-solvers.md) |
| [`src/dynamics/exact/ExactStep.cpp`](../src/dynamics/exact/ExactStep.cpp) | [6](6-joints.md), [7](7-impacts.md) |
| [`src/dynamics/impacts/ImpactGroup.cpp`](../src/dynamics/impacts/ImpactGroup.cpp) | [7](7-impacts.md) |
| [`src/dynamics/impacts/ImpactSequence.cpp`](../src/dynamics/impacts/ImpactSequence.cpp) | [7](7-impacts.md) |
| [`src/dynamics/impacts/StruckPoint.cpp`](../src/dynamics/impacts/StruckPoint.cpp) | [7](7-impacts.md) |
| [`src/dynamics/linkage/Linkage.cpp`](../src/dynamics/linkage/Linkage.cpp) | [6](6-joints.md) |
| [`src/dynamics/linkage/LinkageMatrix.cpp`](../src/dynamics/linkage/LinkageMatrix.cpp) | [6](6-joints.md) |
| [`src/dynamics/realtime/Softness.hpp`](../src/dynamics/realtime/Softness.hpp) | [5](5-solvers.md) |
| [`src/dynamics/sequential_impulse/ContactKernel.hpp`](../src/dynamics/sequential_impulse/ContactKernel.hpp) | [5](5-solvers.md) |
| [`src/dynamics/sequential_impulse/ContactSchedule.hpp`](../src/dynamics/sequential_impulse/ContactSchedule.hpp) | [8](8-repeatability.md) |
| [`src/joints/CardanJoint.cpp`](../src/joints/CardanJoint.cpp) | [1](1-motion.md) |
| [`src/math/AndersonMixing.cpp`](../src/math/AndersonMixing.cpp) | [1](1-motion.md) |
| [`src/math/DisjointSets.hpp`](../src/math/DisjointSets.hpp) | [8](8-repeatability.md) |
| [`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp) | [9](9-rotations.md) |
| [`src/math/Transform.hpp`](../src/math/Transform.hpp) | [9](9-rotations.md) |
| [`src/math/math_functions.hpp`](../src/math/math_functions.hpp) | [8](8-repeatability.md) |
| [`tests/PropertyTests.cpp`](../tests/PropertyTests.cpp) | [9](9-rotations.md) |

<!-- конец указателя -->

</details>

## Обозначения

| Знак | Что это | Единицы |
|---|---|---|
| $x$, $q$ | место центра масс и поворот тела (кватернион) | м, — |
| $p$, $L$ | импульс и момент импульса | кг·м/с, кг·м²/с |
| $v$, $\omega$ | скорость и угловая скорость | м/с, рад/с |
| $m$, $I$ | масса и тензор инерции | кг, кг·м² |
| $M$ | массы и инерции всех тел, поставленные на диагональ | |
| $n$ | нормаль касания: единичный вектор от тела $a$ к телу $b$ | — |
| $u$ | скорость, с которой точки касания двух тел расходятся | м/с |
| $J$ | матрица, которая из скоростей тел делает скорости точек: $u = Jv + b$ | |
| $\lambda$ | импульс в точке касания: сила, умноженная на время её действия | Н·с |
| $\mu$ | коэффициент трения | — |
| $h$ | длина шага по времени | с |

Числа — в [BENCHMARK.md](../BENCHMARK.md): точность, скорость и проигрыши. Как собрать и запустить — в [README](../README.md).

**Дальше:** [0. Ньютон и Эйлер с нуля](0-newton-and-euler.md)
