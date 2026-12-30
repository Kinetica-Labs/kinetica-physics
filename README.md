<div align="center">

# Kinetica Physics

**Открытый движок твёрдых тел на C++17 — для игр, роботов и учёбы**

[![build](https://github.com/Kinetica-Labs/kinetica-physics/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/Kinetica-Labs/kinetica-physics/actions/workflows/build.yml)
[![PyPI](https://img.shields.io/pypi/v/kphysics)](https://pypi.org/project/kphysics/)
[![MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)

![Шар пробивает стенку из кубиков](docs/figures/python-wall.gif)

[Первый куб](#первый-куб) · [Примеры](#примеры) · [Книга о движке](docs/README.md) · [Python](#python-и-другие-языки) ·
[Рядом с другими движками](BENCHMARK.md) · [Окно со сценами](#окно)

</div>

Один и тот же мир даёт один и тот же ответ бит в бит — на любом числе потоков, у g++ и clang++, на процессорах x86-64 с AVX2
и ARM. Нужен только процессор и стандартная библиотека.

Сцена с картинки запускается двумя командами (Linux):

```sh
pip install kphysics
python3 -m kphysics
```

## Что умеет

- **Формы:** шар, капсула, цилиндр со скруглением, брусок, выпуклый многогранник, составное тело, разбиение сетки на выпуклые части.
- **Сочленения:** шаровое с пределом наклона, шарнир и ползун с пределами, приводом скорости и мотором, который держит положение,
  сварка жёсткая и упругая (гнущиеся балки), кардан, шестерни, рейка, тяга, привязь, движение по кривой.
- **Силы наружу:** `contactForces(world)` — сколько давит каждая точка касания, `reaction(world, joint)` — что держит сочленение;
  у привязи есть наибольшая сила.
- **События:** наследник `EventListener` узнаёт, кто кого коснулся, где и с какой скоростью (`onTouchBegin`) и кто разошёлся
  (`onTouchEnd`). Мир зовёт его после шага, поэтому в нём можно менять мир; без слушателя мир за событиями не следит.
- **Датчики:** тело с `filter.isSensor = true` никого не толкает, а слушатель узнаёт, кто в него вошёл (`onSensorEnter`) и кто
  вышел (`onSensorLeave`): дверь, финиш, захват робота. Тело, пролетевшее тонкий датчик за один шаг, он не заметит.
- **Вопросы к миру:** `castRay` — что на пути луча, `castShape` — докуда доедет форма, не поворачиваясь, `overlapShape` — кто
  стоит в этой области. Каждый перебирает все тела, поэтому в мире из ста тысяч тел спрашивать часто дорого.
- **Убрать лишнее на ходу:** `world.removeBody(id)` и `world.removeJoint(joint)`; память возвращается, соседи просыпаются,
  номера остальных тел прежние.
- **Воздух** — `body.airDrag`, сила растёт как квадрат скорости. Кубик, пролетевший 9,4 м, расходится с точной формулой на
  2·10⁻¹⁵ м в точном шаге и на 30 мкм в основном. По умолчанию воздуха нет.
- **Машина** на четырёх колёсах с подвеской, луч, взрыв (сила — по поверхности тела) и толчки, сон покоящихся тел, фильтр столкновений.

## Первый куб

```cpp
#include <kphysics.hpp>

#include <cstdio>

using namespace kp;

int main() {
    World world;
    world.gravity = {0, -9.81, 0}; // м/с²: ось Y смотрит вверх, тяжесть тянет вниз

    // Размеры бруска — половины сторон в метрах, дальше плотность в кг/м³ и место центра.
    world.addBody(Body::box({10, 0.5, 10}, 0, {0, -0.5, 0})); // пол: тело без плотности неподвижно
    const BodyId cube = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {0, 3, 0}));

    for (int frame = 0; frame < 120; ++frame) world.step(1.0 / 60);
    std::printf("высота центра куба %.4f м\n", world.body(cube).position.y); // 0.5001: куб лежит на полу
}
```

```sh
cmake -B build && cmake --build build --parallel
./build/examples/FirstCube
```

Сборка берёт эту программу прямо с этой страницы. К своей программе движок подключается так:

```cmake
add_subdirectory(kinetica-physics/src kinetica-build)
target_link_libraries(my_program PRIVATE kinetica-physics)
```

**Сила тяжести** — обычное поле мира, вектор в м/с². Если его не задать, он равен `{0, -9.81, 0}`: это Земля, ось Y вверх.
Невесомость — `{}`, Луна — `{0, -1.62, 0}`, ось Z вверх — `{0, 0, -9.81}`. Менять его можно и на ходу.

## Примеры

Каждый — одна короткая программа, ответ которой известен заранее: сборка запускает их как проверки.

| Пример | Что показывает |
|---|---|
| [`FallingBox`](examples/FallingBox.cpp) | куб падает на пол: мир, тела, шаг, чтение ответа. Начинать с него |
| [`Euler`](examples/Euler.cpp) | три способа посчитать падение по кадрам и сам движок рядом |
| [`Pendulum`](examples/Pendulum.cpp) | стержень на шарнире; период сходится с формулой |
| [`Platform`](examples/Platform.cpp) | ящик на плите, которую двигает программа: так делают двери и конвейеры |
| [`Slope`](examples/Slope.cpp) | ящик на горке: стоит или едет, путь сходится с формулой |
| [`Explosion`](examples/Explosion.cpp) | взрыв толкает и закручивает тела |
| [`FloatingBox`](examples/FloatingBox.cpp) | куб качается на воде: своя сила на каждом шаге |

```sh
./build/examples/Pendulum
```

Почему ответ именно такой, объясняет [книга о движке](docs/README.md).

## Python и другие языки

```python
from kphysics import World

world = World()
world.add_box(size=(20, 1, 20), mass=0, position=(0, -0.5, 0))  # пол: масса 0 — неподвижен
ball = world.add_sphere(radius=0.5, mass=1, position=(0, 3, 0))
for frame in range(120):
    world.step(1 / 60)
print(ball.position)  # y — около 0.5: мяч лежит на полу
world.show()  # что будет дальше — в браузере
```

Ставится командой `pip install kphysics`. Готовый пакет есть для Linux на x86-64 (с AVX2) и ARM64. На других системах его пока
никто не проверял; собрать самому — `pip install .` в этой папке. Ответ тот же, что из C++, до последнего бита: это проверяет сборка.

Сам движок на C++ собирается и на Windows — clang (llvm-mingw) и g++ (MinGW): его проверки проходят, ответ тот же, что на Linux, до бита.
Python на Windows тоже работает, но готового пакета пока нет: соберите движок сами, с `-DKP_BINDINGS=ON` в папку `build`, и добавьте
`bindings/python` в `PYTHONPATH`. Библиотеку `kphysics.dll` Python найдёт сам.

Другим языкам служит тот же фасад на Си — [`bindings/kphysics.h`](bindings/kphysics.h). Почти каждый язык умеет звать функции Си,
а образец обвязки — [`kphysics`](bindings/python/kphysics/__init__.py). В фасаде есть простые формы, толчки и силы, четыре сочленения с
мотором и пределами. Остального, что умеет движок, — составных тел, событий, луча, сна — в нём пока нет.

## Своя математика

Программе со своим вектором переводить его руками не нужно. Один раз описываете свой тип — дальше движок принимает и отдаёт его сам:

```cpp
template<> struct kp::UserMath<glm::vec3> {
    static Vector3 read(const glm::vec3& v) { return {v.x, v.y, v.z}; }
    static glm::vec3 write(const Vector3& v) { return {float(v.x), float(v.y), float(v.z)}; }
};

body.position = glm::vec3(0, 3, 0);
glm::vec3 seen = body.position;
```

Так же описываются кватернион (`Quaternion`) и матрица 4 × 4 (`Transform`): [`tests/UserMathTests.cpp`](tests/UserMathTests.cpp).
Внутри движок считает на своих типах, поэтому ответ от чужой математики не зависит. Складывать свой вектор с нашим в одной
формуле нельзя: программа не соберётся.

## Чем шагает мир

| `world.method` | Для чего | Чем платит |
|---|---|---|
| `StepMethod::Exact` (по умолчанию) | эталон: кадр режется в моменты ударов, силы опоры и трения находятся одной системой | цена кадра растёт с числом ударов |
| `StepMethod::Realtime` | окно, игры, роботы: столбики, цепи и небольшие кучи решаются точно, вместе с трением | большие кучи считаются проходами, приближённо |

## Как это работает внутри

[Книга о движке](docs/README.md): десять глав. Нулевая объясняет законы Ньютона и шаги Эйлера с нуля. В каждой — мысль простыми
словами, рисунок, теорема с доказательством и строки кода, которые это считают.

## Карта папок

Программе нужен один файл — [`include/kphysics.hpp`](include/kphysics.hpp). Сам движок лежит в `src/`, заголовок рядом со своим
кодом. Папки не глубже двух уровней.

| Папка в `src/` | Что внутри |
|---|---|
| [`world`](src/world) | мир: тела, сочленения и `World::step`. Отсюда начинается чтение |
| [`body`](src/body) | тело: поза, масса, импульс |
| [`joints`](src/joints) | сочленения |
| [`collision`](src/collision) | какие тела рядом и где касаются |
| [`dynamics`](src/dynamics) | шаг времени и решатели |
| [`math`](src/math), [`memory`](src/memory), [`threads`](src/threads) | векторы и матрицы, память кадра, потоки |

| Внутри `collision/` и `dynamics/` | Что делает |
|---|---|
| [`shapes`](src/collision/shapes) | формы |
| [`narrowphase`](src/collision/narrowphase), [`contact_patch`](src/collision/contact_patch) | касание двух форм; площадка касания для основного шага |
| [`realtime`](src/dynamics/realtime) | основной шаг; [кадр сверху вниз](src/dynamics/realtime/RealtimeStep.cpp) |
| [`impacts`](src/dynamics/impacts) | упругие удары |
| [`cone_solver`](src/dynamics/cone_solver) | точное решение небольшого острова касаний |
| [`linkage`](src/dynamics/linkage) | точное решение цепочки сочленений |
| [`sequential_impulse`](src/dynamics/sequential_impulse) | большие кучи: проходы по касаниям |
| [`exact`](src/dynamics/exact) | точный шаг, от удара до удара |

**Как читать точный решатель.** Файлы `cone_solver` идут сверху вниз, каждый зовёт только тех, кто ниже:

| Ступень | Файлы | Что решается |
|---|---|---|
| кадр | [`ConePlan`](src/dynamics/cone_solver/ConePlan.cpp), [`ConeIslands`](src/dynamics/cone_solver/ConeIslands.hpp), [`Pillars`](src/dynamics/cone_solver/Pillars.hpp) | какие острова считать точно и каким потоком |
| кусок острова | [`ConePiece`](src/dynamics/cone_solver/ConePiece.hpp), [`IslandGraph`](src/dynamics/cone_solver/IslandGraph.hpp) | ход по толчкам кадра: сдвинуть тела, взять в задачу сошедшиеся точки |
| запись задачи | [`PieceProblem`](src/dynamics/cone_solver/PieceProblem.hpp), `JointPatch`, `LinePatch` | касания и сочленения становятся площадками, ответ возвращается в них |
| один толчок | [`ConeSolver`](src/dynamics/cone_solver/ConeSolver.hpp) | сама задача и три способа её решить; **начинать отсюда** |
| три способа | `ConeCoast`, `HoldSubstitution`, `ConeRounds` | накат, подстановка, круги — от дешёвого к дорогому |
| один круг | [`ProximalRound`](src/dynamics/cone_solver/ProximalRound.hpp), `SingleBodySolver` | метод Ньютона |
| основа | [`ConeSystem`](src/dynamics/cone_solver/ConeSystem.hpp), [`ConeMath`](src/dynamics/cone_solver/ConeMath.hpp) | матрица острова и закон Кулона |

Остальные файлы папки — помощники одной из ступеней; какой, сказано в первых строках каждого.

Слова: **толчок** — мгновенная прибавка скорости от сил и касаний, между толчками тела летят; **площадка** — до четырёх точек
касания одной пары тел; точка **держит**, **скользит** или **открыта**.

Рядом с движком: [`examples`](examples) — семь примеров, начинать с [`FallingBox`](examples/FallingBox.cpp); [`scenes`](scenes) —
сцены, общие для окна и проверок; [`tests`](tests) — проверки; [`viewer`](viewer) — окно; [`bindings`](bindings) — фасад на Си и Python.

## Окно

```sh
git submodule update --init                     # панель окна: Dear ImGui
sudo apt install libglfw3-dev libgl1-mesa-dev   # Ubuntu
cmake -B build -DKP_VIEWER=ON && cmake --build build --parallel
./build/viewer/viewer --scene vehicle           # имя или номер; остальные — в панели слева
```

Левая кнопка мыши тянет тело, правая вращает камеру, колесо приближает, E — взрыв под курсором, Delete убирает
тело — то, что держит мышь, или то, что под курсором. Галочка «воздух и сон»
выключена — сцена считается так же строго, как в проверках.

## Чем проверено

Точность и скорость рядом с шестью другими движками, вместе с проигрышами, — [BENCHMARK.md](BENCHMARK.md).

```sh
ctest --test-dir build --output-on-failure      # все, минуты две; одна: -R grip-limit; список: -N
```

- **50 тысяч модульных проверок** — против формул и точных решений.
- **Отпечаток состояния** сцен сверяется с эталоном до бита.
- **7 425 случаев касания** двух тел: каждая форма каждым элементом, от покоя до удара 10 км/с.
- **Захват на пределе трения**, вёдра, которые тянут мышью, робот с регулятором, все сцены основным шагом.

## Чего ещё не умеет

- **Крутящийся куб**, который решают проходами, останавливается мимо на 5,2 % пути при допуске 5 %.
- **Симметрии основного шага** ([`tests/SymmetryTests.cpp`](tests/SymmetryTests.cpp)). После столкновений в невесомости момент
  импульса уходит на 8·10⁻⁴ доли, импульс — на 10⁻⁸. Стена, пробитая ровно посередине, рушится не зеркально: через секунду
  кирпичи расходятся с отражением на 0,73 м. Поворот, прокрученный назад во времени, возвращается с ошибкой 2·10⁻⁵.

  Эти отказы модульных проверок названы в [`tests/Check.hpp`](tests/Check.hpp) и печатаются в каждом прогоне.
- **Тесная куча.** Падают 30 тел разной формы — за падение примерно два раза тело на миг входит в соседа глубже 1 см.
- **Энергия** в 574 случаях касания из 7 425 растёт больше чем на 10⁻⁴ своей величины.
- **Пять сцен** не проходят свой строгий допуск основным шагом, большей частью на миллиметр: список — в
  [`tests/scenes/StepModes.cpp`](tests/scenes/StepModes.cpp).

## Как править движок

- **Объём не растёт.** Новый код даёт измеренный выигрыш и по возможности заменяет старый, а не ложится рядом.
- **Физика до бита.** Если правка не меняет физику, проверки `state-hash-exact` и `state-hash-realtime` проходят у g++ и clang++
  при любом числе потоков (`KP_THREADS`). Намеренное изменение переписывает эталон в `tests/data` тем же коммитом.
- **Повторяемость.** Без FMA и без `sin`, `exp` и прочих функций libm (свои — в `math/`). Порядок обхода не зависит от адресов
  и числа потоков; потоки — только через `threads/WorkerPool` и `threads/FrameScheduler`.
- **Шаг не дробится.** Ошибку лечит метод, а не меньший шаг внутри движка.
- **Память.** Рабочие массивы шага — `StepArray`, пережить шаг могут только `std::vector`. `KP_STEP_MEMORY=check` затирает отданное.
- **Слои зависят только вниз:** `memory` → `math` → `threads` → `collision/shapes` → `collision/narrowphase` →
  `collision/contact_patch` → `body` → `joints` → `collision` → `dynamics` → `dynamics/sequential_impulse` → `dynamics/impacts` →
  `dynamics/linkage` → `dynamics/cone_solver` → `dynamics/realtime` и `dynamics/exact` → `world`. Новый `.cpp` вписывается в
  `src/CMakeLists.txt`.
- **Форма.** Функция до 40 строк, класс до 300, строка до 120 знаков, одна команда на строку. Имена целыми словами, у чисел —
  имя и единица. Комментарии редкие: формула, источник, неочевидная причина. Длиннее нормы пока несколько функций и классы
  `PieceProblem`, `ExactStep`, `ConePiece`; новых не добавлять.
- **Списки известных отказов** только сокращаются: `tests/Check.hpp`, `tests/scenes/StepModes.cpp`, `tests/scenes/CaseTable.cpp`.
- **Чужой код** — только с разрешительной лицензией и записью в [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).

[Заимствования и лицензии](THIRD_PARTY_NOTICES.md) · [Лицензия MIT](LICENSE)
