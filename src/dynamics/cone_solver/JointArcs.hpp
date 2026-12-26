#pragma once
// Дуги, по которым плечи сочленений поворачиваются за подшаг, и место на дуге, к которому приложен импульс.
//
// Обычно импульс приложен к плечам начала подшага, а точки обязаны сойтись в его конце. У лёгких звеньев под тяжёлым
// грузом такого ответа бывает, что нет (MidpointPush.hpp); с плечами середины подшага он есть всегда.

#include "ConeSystem.hpp"

namespace kp {

// Скорость, которая вместе с J v сводит точки сочленения к концу подшага, м/с.
Lanes3 arcVelocityOf(const ConeSystem& system, size_t patchIndex);
// Доля этой дуги от предела наклона (ConePatch::tiltAxisA), м/с; у прочих полос 0.
Lanes tiltArcVelocity(const ConeSystem& system, const ConePatch& patch);

// Плечи запертых точек — в середину дуг, по которым их повернут скорости system.velocity.
void moveArmsToMiddle(ConeSystem& system);
void returnArmsToStart(ConeSystem& system);

// Поворот натянутого звена сдвигает и плечо, к которому приложен импульс, а тот тянет звено обратно. Без этой жёсткости
// ответ под тяжёлым грузом от решения к решению раскачивается. Она прибавляется к инерции тел, а скорости start
// поправляются так, чтобы у вращения system.velocity момента не прибавилось: у сошедшегося ответа поправки нет.
void stiffenByTension(ConeSystem& system, Real share, StepArray<ConeSystem::Twist>& start);

} // namespace kp
