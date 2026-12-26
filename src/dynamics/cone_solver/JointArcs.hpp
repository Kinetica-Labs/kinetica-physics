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

// Подбор дуг: они зависят от скоростей, которых толчок ещё не нашёл, поэтому он решается несколько раз. Первое решение
// берёт дуги по своим скоростям, следующие — по поправке Эйткена (1926), x + θ r, где r — расхождение дуг,
// θ = −θ′ r′ · (r − r′) / |r − r′|², штрих — прошлый раз. Без неё у тела, которое легко вдоль связи и тяжело поперёк,
// дуги от раза к разу раскачивались бы.
class ArcSearch {
public:
    void restart();
    // Дуга, с которой площадка войдёт в следующее решение, м/с.
    Lanes3 next(const ConeSystem& system, size_t patchIndex) const;
    // Насколько дуги решения расходятся с дугами по найденным скоростям system.velocity, м/с.
    Real measureError(const ConeSystem& system);
    // Подбирает следующие дуги по последним двум расхождениям.
    void improve(const ConeSystem& system);

private:
    StepArray<Lanes3> m_error, m_lastError, m_next; // по площадкам, м/с
    Real m_share = 1;                               // θ
    int m_solves = 0;
    bool m_hasNext = false;
};

// Плечи запертых точек — в середину дуг, по которым их повернут скорости system.velocity.
void moveArmsToMiddle(ConeSystem& system);
void returnArmsToStart(ConeSystem& system);

// Поворот натянутого звена сдвигает и плечо, к которому приложен импульс, а тот тянет звено обратно. Без этой жёсткости
// ответ под тяжёлым грузом от решения к решению раскачивается. Она прибавляется к инерции тел, а скорости start
// поправляются так, чтобы у вращения system.velocity момента не прибавилось: у сошедшегося ответа поправки нет.
void stiffenByTension(ConeSystem& system, Real share, StepArray<ConeSystem::Twist>& start);

} // namespace kp
