# Устройство шага как Box3D (M): что есть и каким ему быть

2026-12-13. Цель — код, который человек и агент читают без провожатого: имена говорят сами, файл объясняет себя
в первых строках, каталог — карта механизмов. Поведение не меняется: каждый шаг — хэш и `step-modes` бит в бит.

## Кадр M одной картинкой

```mermaid
flowchart LR
    A[Тела Body] --> B[Свойства на кадр<br/>Motion.cpp]
    A --> C[Поиск пар<br/>ShapeTree, ShapePairs]
    C --> D[Перенос площадок<br/>Recycle, EmptyMemory]
    C --> E[Отбор 4 точек<br/>ReducePatch.h]
    D --> F[Подготовка касаний<br/>Prepare.cpp, ContactMasses.h]
    E --> F
    F --> G[Раскраска и пачки<br/>ContactSchedule, Islands]
    G --> H[Подшаги: решатель<br/>Wide.cpp, Scalar.cpp, ContactKernel.h, PointJoints]
    B --> H
    H --> I[Непрерывное столкновение<br/>Continuous.cpp]
    I --> J[Итог в Body<br/>Motion.cpp publish]
    K[Планировщик потоков<br/>SolverTask, ColorPass] -.-> C
    K -.-> H
```

## Где болит

| Место | Что не так | Цена для читателя |
|---|---|---|
| 30 файлов в одном каталоге | поиск пар, решатель, потоки и память касаний лежат вперемешку | не видно, где кончается геометрия и начинается решатель |
| `ContactData.h` | в одном файле векторы, тело, касание, настройки кадра и объявления функций из шести файлов | «куда смотреть» — всегда сюда, а здесь всё |
| `Frame.cpp` | кадр, раздача сочленений, выбор AVX2 и вход `BoxStep::run` в одном файле | главный ход шага не читается сверху вниз |
| Приставка `Box` | `BoxShapePairs`, `BoxEmptyMemory`, `BoxContactMemory`… — «Box» значит «как Box3D», а читается «ящик» | ложный смысл в каждом имени |
| Один предмет — четыре слова | площадка, patch, manifold, constraint, contact — об одном и том же | читатель ищет различие, которого нет |
| Имена файлов | `Wide`, `Scalar`, `Prepare`, `Frame` — что именно? | имя файла не говорит, что внутри |
| Сокращения | `FState`, `F3`, `Eight`, `ia`, `ib`, `ma`, `mb` | нужен словарь |

## Каким быть

Образец — разбиение Box3D (`body.c`, `contact_solver.c`, `constraint_graph.c`, `solver.c`, `dynamic_tree.c`,
`island.c`) и имена Jolt. Каталог — механизм, файл — одна мысль:

```
box_step/
  body/        BodyState, свойства тела на кадр, сдвиг позы, итог в Body        (Motion, PoseIntegration)
  collision/   дерево фигур, поиск пар, отбор точек, непрерывное столкновение   (ShapeTree, TreeRebuild, ShapePairs, ShapeExtent, ReducePatch, Continuous)
  contact/     память касаний между кадрами, перенос площадок, точки для приборов (Recycle, EmptyMemory, ContactGaps)
  solver/      ограничение касания, подготовка, формулы, решатели по одному и по восемь, сочленения
               (Prepare, ContactMasses, ContactKernel, Scalar → ContactSolverScalar, Wide → ContactSolverWide, PointJoints)
  graph/       раскраска, пачки, острова                                         (ContactSchedule → ConstraintGraph, Islands, PacketOrder)
  threads/     планировщик стадий кадра, режим чисел потоков                     (SolverTask, ColorPass, Parallel, FloatEnvironment)
  lanes/       векторы и операции на 1 и 8 числах, память шага без обнуления     (из ContactData.h: Vec, Symmetric, Rotation; ContactMath, RawArray)
  Step.cpp     ход кадра сверху вниз                                             (Frame.cpp)
```

Словарь — одно слово на предмет:

| Предмет | Имя в коде | В комментарии |
|---|---|---|
| точки касания пары фигур | `Manifold` | площадка |
| ограничение решателя на площадке | `ContactConstraint` | касание |
| скорость и сдвиг тела в подшаге | `BodyState` (как `b3BodyState`) | состояние тела |
| свойства тела на кадр | `BodySolverData` | — |
| память касания между кадрами | `ContactMemory` (без `Box`) | память касания |
| восемь чисел AVX2 | `FloatLane8` | восьмёрка |

## Порядок работы

Каждый шаг — отдельный коммит, проверка бит в бит (хэш 1/4/12 потоков, `step-modes`, модульные проверки,
`code_metrics --check`), скорость — попеременными кругами на шагах, которые трогают решатель.

1. Имена типов по словарю (без переноса файлов): самое дешёвое и самое заметное.
2. `ContactData.h` — разнести по смыслу: векторы, тело, касание, кадр.
3. `Frame.cpp` — ход кадра сверху вниз, раздача сочленений и выбор AVX2 — в свои места.
4. Каталоги по механизмам; `LAYERS` в `validation/code_metrics.py` следит, чтобы слои зависели только вниз.
5. Крупные файлы изнутри: `Prepare`, `Wide`, `ShapePairs`, `ShapeTree` — функции по одной мысли.

## Не проверено

- Что разбиение по каталогам не замедлит сборку и не потребует правки приборов вне `src/` — узнаем на шаге 4.
- Имена `BodySolverData` и `FloatLane8` — кандидаты; окончательное слово за пользователем.
