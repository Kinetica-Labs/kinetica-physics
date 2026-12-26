# Чужой код

Библиотека написана на C++17. Переносы из сторонних проектов перечислены ниже.

| Что | Где используется | Версия | Лицензия | Как попадает |
|---|---|---|---|---|
| [GLFW](https://www.glfw.org) — окно и ввод | только `viewer/` | 3.3 и новее | zlib/libpng | установленная в системе (на рабочей машине — пакет `libglfw3-dev` 3.3.6), иначе скачивается версия 3.4 с проверкой SHA-256 (`viewer/CMakeLists.txt`) |
| [Dear ImGui](https://github.com/ocornut/imgui) — панель окна | только `viewer/` | 1.92.7 | MIT | субрепозиторий `external/imgui` |

Правило: код берётся только из проектов с разрешительной лицензией и записывается сюда; идеи и
алгоритмы из остальных источников переписываются заново по статье.

Для жёсткой тяги, реечной передачи и стенда подвески источником постановки служит Jolt Physics 5.3.0, автор Jorrit Rouwe и участники проекта, лицензия MIT. В Kinetica строки связей выведены для собственного `Bond`. Стенд колеса использует линейную подвеску и собственную модель скольжения с эллиптическим пределом сцепления. [Исходные ограничения Jolt](https://github.com/jrouwe/JoltPhysics/tree/v5.3.0/Jolt/Physics/Constraints) · [Колёсный модуль Jolt](https://github.com/jrouwe/JoltPhysics/tree/v5.3.0/Jolt/Physics/Vehicle) · [Лицензия MIT](https://github.com/jrouwe/JoltPhysics/blob/v5.3.0/LICENSE)

Образец четырёхколёсного шасси опирается на идею виртуальных колёс Jolt 5.3.0. В Kinetica её реализуют собственные `castRay`, `WheelContact` и привод с заданной скоростью обода. [VehicleConstraint в Jolt](https://github.com/jrouwe/JoltPhysics/blob/v5.3.0/Jolt/Physics/Vehicle/VehicleConstraint.cpp)

При выборе обхода дерева пар изучен Box3D Эрина Катто (`be8c73189`, MIT). Обход Kinetica выводится из свойства ближайшего общего предка двух листьев и реализован для существующего двоичного дерева проекта. [Исходный обход Box3D](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/broad_phase.c) · [Лицензия](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/LICENSE)

Отсев осей в поиске разделяющей оси (`src/collision/narrowphase/SeparatingAxis.hpp`: `arcReaches`, `edgeMayBeat`) перенесён из Box3D
Эрина Катто (`be8c73189`, MIT): проверка дуги ребра по вписанному шару (`b3TestEdgeCandidateSorted`, по работам Cairn Overturf и
Dirk Gregorius). Формула записана заново в обозначениях Kinetica; выбор оси остаётся прежним полным перебором среди рёбер, прошедших
отсев. [Исходный поиск оси Box3D](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/convex_manifold_wide.inl)

Встреча вписанных шаров двух частей за кадр (`addMeeting` в `src/collision/ContactSearch.cpp`) следует идее `createPredictiveContactsInternal` из Bullet Physics, Copyright (c) 2003-2006 Erwin Coumans, лицензия zlib; код написан заново. [Исходный текст](https://github.com/bulletphysics/bullet3/blob/master/src/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp)

Привод положения (`holdPosition` в `src/joints/SingleFreedomJoint.hpp`: цель, наибольшая скорость и сила) по постановке следует серводвигателю `btGeneric6DofSpring2Constraint` из Bullet Physics, лицензия zlib; код свой. [Исходный текст](https://github.com/bulletphysics/bullet3/blob/master/src/BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.cpp)

Слияние треугольников оболочки в грани (`src/collision/shapes/QuickHull.cpp`) сделано по образцу построителя оболочки ReactPhysics3D, Copyright (c) 2010-2024 Daniel Chappuis, лицензия zlib. [Исходный текст](https://github.com/DanielChappuis/reactphysics3d/tree/master/src/utils/quickhull)

Предел наклона шарового сочленения (`BallAndSocketJoint::coneHalfAngle`) поставлен как в ReactPhysics3D: ось предела — произведение главных осей тел, импульс только в одну сторону (`SolveBallAndSocketJointSystem.cpp`, та же лицензия zlib). Кода оттуда нет.

### На кого ссылаются комментарии

Имена авторов, методов и движков, по которым выведены решения. Перенесённый код перечислен отдельно, выше и ниже. При
уборке комментариев ссылка на источник остаётся рядом с формулой.

Blender, Box3D, Bullet, CoACD, Houdini, Jolt, Maya, PhysX, ReactPhysics3D, Unity, Unreal, Cinema 4D, arXiv:2110.10107,
Alart, Alder, Amato, Andersen, Anderson, Barber, Berendsen, Bergen, Boor, Bridson, Cairn, Castro, Catto, Ciccotti,
Cody, Curnier, Cutkosky, Dijkstra, Dobkin, Ericson, Fedkiw, Felzenszwalb, Feng, Ghorbel, Gilbert, Gill, Golub,
Gottschalk, Goyal, Gregorius, Guendelman, Hairer, Hannaford, Hanson, Haslinger, Hof, Howe, Huhdanpaa, Huttenlocher,
Johnson, Júdice, Jüttler, Keerthi, Lawson, Lien, Lin, Liu, Lubich, Lubachevsky, Mamou, Manocha, Mirtich, Moré, Murray,
Overturf, Papadopoulos, Pires, Pratt, Rockafellar, Ruina, Ryckaert, Ryu, Saunders, Saxcé, Shepperd, Solodov, Sorensen,
Svaiter, Tarjan, Tonge, Van Loan, Wainwright, Waite, Walker, Wang, Wanner, Wei, Yoshida, Zheng, Андерсон, Безье,
Верле, Вороной, Вудбери, Гаусс, Зейдель, Катмулл, Кейн, Крамер, Кулон, Кэли, Минковский, Моро, Ньютон, Ньюэлл,
Ром, Симпсон, Тейлор, Треска, Ходжман, Холецкий, Штейнер, Штёрмер, Эйлер, Эйткен, Якоби.

Функции Box3D, с которыми сравнивается наш код: `b3AllocateArenaItem`, `b3ApplyRestitutionW`, `b3BodyDef`, `b3BodyState`, `b3Collide`, `b3CollideHullsAtWidth`,
`b3ComputeSeparatingAxis`, `b3ComputeShapeMargin`, `b3DebugDraw`, `b3DeltaQuatToRotation`,
`b3DynamicTree_MarkProxyMoved`, `b3DynamicTree_Rebuild`, `b3Filter`, `b3FilterEdgeCandidates`, `b3FinalizeBodiesTask`,
`b3FindIncidentFace`, `b3GatherBodies`, `b3GetFaceDots`, `b3GetSupportWide`, `b3IntegrateVelocitiesTask`,
`b3Joint_GetConstraintForce`, `b3MakeSoft`, `b3PartitionMid`, `b3ReduceManifoldPoints`, `b3SATCache`,
`b3ScatterBodies`, `b3SimplexCache`, `b3Softness`, `b3Solve`, `b3SolveContacts_Overflow`, `b3SolveContinuous`,
`b3SolvePointConstraint`, `b3SolverStageType`, `b3SolverTask`, `b3TestEdgeCandidateSorted`, `b3UpdateBroadPhasePairs`,
`b3UpdateShapeAABBs`, `b3WarmStartContactsW`, `b3WorldDef`.

### Шаг в реальном времени (`RealtimeStep`)

В `src/threads/FrameScheduler.cpp` и `src/threads/FrameScheduler.hpp` перенесён планировщик из [solver.c](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/solver.c) Box3D, ревизия `be8c7318901dbb14b9fbb26fe0a7a48850f53b0e`, MIT, Copyright (c) 2026 Erin Catto. Разбиение на блоки, стадии цветов, захват по кольцу, ведущий поток и ожидание адаптированы из `b3ComputeBlockCount`–`b3SolverTask` и `b3Solve`. Номера участников выдаёт `threads/WorkerPool`. Уведомление MIT приведено ниже.

В `src/collision` файлы `ShapeTree.cpp`, `ShapeTreeRebuild.cpp` и `PartPlacement.cpp`, а в `src/dynamics/realtime` — `RealtimeStep.cpp` адаптируют отметки перемещений из `b3FinalizeBodiesTask`, поиск по соседним поддеревьям и задание перестройки из [broad_phase.c](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/broad_phase.c), обновление предков и частичную перестройку из [dynamic_tree.c](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/dynamic_tree.c) той же ревизии. Геометрия и запас бруска в метрах сохранены из Kinetica.

В `src/dynamics/sequential_impulse` адаптированы подготовка масс точек и площадки, прогрев, коррекция, релаксация, трение, качение, кручение и отскок из `contact_solver.c` и `contact_solver_wide.inl`. Файл `ContactMasses.hpp` адаптирует из `b3PrepareConstraintW` вычисление масс точек, взвешенного центра и касательной матрицы одновременно для восьми площадок разной длины. Дерево рамок (`ShapeTree.cpp`, `ShapeTreeRebuild.cpp`) адаптировано из `dynamic_tree.c`, `broad_phase.c` и `shape.c`; планировщик потоков (`FrameScheduler.cpp`, `FrameScheduler.hpp`) — перенос `b3SolverTask` и его стадий из `solver.c`; решение запертых сочленений (`src/dynamics/realtime/PointLockSolver.cpp`) следует `revolute_joint.c` и `weld_joint.c`. Раскраска использует порядок цветов из `constraint_graph.c`, сдвиг и фазы кадра — из `solver.c`, транспонирование регистров — из `simd_avx2.h`. В `ContinuousCollision.cpp` и `BodyState.cpp` условие быстрого движения выпуклой формы, интерполяция до момента удара и поправка гравитации адаптированы из `b3IsShapeFast` и `b3SolveContinuous` в `solver.c`. Целевой зазор между ядрами и его допуск взяты из `b3TimeOfImpact` в `distance.c`; продвижение вдоль траектории использует GJK Kinetica. Построение обращённой грани, проверка её минимального зазора и отбор до четырёх точек в сравнительном режиме адаптированы из `b3BuildFaceAContact`, `b3ReduceManifoldPoints` в `convex_manifold.c` и `b3ArbitraryPerp` в `math_internal.h`; соответствующие файлы Kinetica — `HullClip.hpp`, `ContactPair.cpp`, `HullVsHullAlgorithm.cpp` и `ReducePatch.hpp`. Источник всех переносов — Box3D, commit be8c7318901dbb14b9fbb26fe0a7a48850f53b0e, лицензия MIT. [Исходные тексты](https://github.com/erincatto/box3d/tree/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src) Определение быстрого движения по скорости или смещению следует `b3FinalizeBodiesTask` той же ревизии.

`HullVsHullAlgorithm.cpp` переносит выбор между обрезанной гранью и конечными рёбрами из `b3CollideHullsAtWidth` и `b3BuildEdgeContact`. Проверка обеих долей длины в `HullClip.hpp` следует контракту `b3LineDistance` и `b3IsWithinSegments` из этой же версии Box3D (MIT, copyright 2026 Erin Catto). [Выбор площадки](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/convex_manifold.c)

Для этого же шага в `collision/narrowphase/WideHullAxes.cpp` и `ContactPair.cpp` адаптированы восьмиполосная опора, выбор начальной грани, фильтр дуг и проверка рёбер из [convex_manifold_wide.inl, строки 67–825](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/convex_manifold_wide.inl#L67-L825) и повторная проверка признаков [b3CollideHullsAtWidth](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/convex_manifold.c#L1271-L1598). В `ContactSearch.cpp` признак хранится у пары частей по образцу [contact.c](https://github.com/erincatto/box3d/blob/be8c7318901dbb14b9fbb26fe0a7a48850f53b0e/src/contact.c#L488-L535). В опыте P3 размер запаса дерева выбран по `b3ComputeShapeMargin` из `shape.c`. В спорных случаях Kinetica повторяет сравнение в двойной точности. Исходник Box3D be8c7318901dbb14b9fbb26fe0a7a48850f53b0e, Copyright (c) 2026 Erin Catto, MIT.

```text
MIT License

Copyright (c) 2026 Erin Catto

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
