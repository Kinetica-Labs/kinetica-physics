#pragma once
// Весь движок одним заголовком. С чего начать — пример в начале world/World.h.
//
// Папка include/ — ровно то, что тянет этот файл: этим пользуется программа. Устройство движка — в src/.

// Мир
#include <world/World.h>             // тела, сочленения, шаг времени
#include <world/WorldJoints.h>       // шарнир, ползун, сварка и другие сочленения одной строкой
#include <world/VehicleConstraint.h> // машина на четырёх колёсах
#include <world/AreaImpulse.h>       // взрыв и толчок всем телам в шаре
#include <world/StepObserver.h>      // прибор, который смотрит на шаг снаружи
#include <debug/DebugGeometry.h>     // мир точками и отрезками — для отрисовки

// Из чего строить тела
#include <body/CompoundBodyBuilder.h> // тело из нескольких выпуклых частей, рельеф
#include <body/MassFrame.h>           // масса, центр масс и главные оси многогранника
#include <body/PrincipalAxes.h>       // главные оси тензора инерции
#include <collision/shapes/Meshes.h>  // сетки: тело вращения, тор, ведро, карта высот

// Отдельные вопросы, для которых мир не нужен
#include <collision/PairFinder.h>                      // какие тела касаются и где
#include <collision/narrowphase/ClosestPoints.h>       // расстояние между двумя телами
#include <collision/narrowphase/HullVsHullAlgorithm.h> // точки касания двух многогранников
#include <collision/narrowphase/TimeOfImpact.h>        // когда два тела столкнутся
#include <dynamics/Integrator.h>                       // полёт одного тела, которого ничто не касается
#include <dynamics/WheelContact.h>                     // сила дороги на колесо

#include <math/WorkerPool.h> // сколькими потоками считать
