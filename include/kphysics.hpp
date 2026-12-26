#pragma once
// Весь движок одним заголовком. С чего начать — пример в начале world/World.hpp.
//
// Программе нужен только этот файл. Всё, что он подключает, — открытая часть движка; остальное в src/ — его устройство.

// Мир
#include "world/World.hpp"             // тела, сочленения, шаг времени
#include "world/WorldJoints.hpp"       // шарнир, ползун, сварка и другие сочленения одной строкой
#include "world/VehicleConstraint.hpp" // машина на четырёх колёсах
#include "world/AreaImpulse.hpp"       // взрыв и толчок всем телам в шаре
#include "world/StepObserver.hpp"      // прибор, который смотрит на шаг снаружи
#include "world/DebugGeometry.hpp"     // мир точками и отрезками — для отрисовки

// Из чего строить тела
#include "body/CompoundBodyBuilder.hpp" // тело из нескольких выпуклых частей, рельеф
#include "body/MassFrame.hpp"           // масса, центр масс и главные оси многогранника
#include "body/PrincipalAxes.hpp"       // главные оси тензора инерции
#include "collision/shapes/Meshes.hpp"  // сетки: тело вращения, тор, ведро, карта высот

// Отдельные вопросы, для которых мир не нужен
#include "collision/PairFinder.hpp"                      // какие тела касаются и где
#include "collision/narrowphase/ClosestPoints.hpp"       // расстояние между двумя телами
#include "collision/narrowphase/HullVsHullAlgorithm.hpp" // точки касания двух многогранников
#include "collision/narrowphase/TimeOfImpact.hpp"        // когда два тела столкнутся
#include "dynamics/Integrator.hpp"                       // полёт одного тела, которого ничто не касается
#include "dynamics/WheelContact.hpp"                     // сила дороги на колесо

#include "threads/WorkerPool.hpp" // сколькими потоками считать
