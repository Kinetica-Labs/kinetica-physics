#pragma once
// Движущиеся опоры куска: тела без массы, которым скорость задана извне, — лента, лифт, рука робота.
//
// Решатель видит от такой опоры только скорость, которую она даёт точкам касаний. Сдвиг её за кадр кусок считает
// сам, на копии: настоящее состояние опоры тем временем двигает общий подшаг.

#include "ConeSystem.hpp"
#include "body/BodyState.hpp"

namespace kp {

// Опоры площадки: номера копий тел A и B; −1 — тело с массой или стоит.
struct PatchSupports {
    int a = -1, b = -1;
    bool any() const { return a >= 0 || b >= 0; }
};

class DrivenSupports {
public:
    void clear() { m_states.clear(), m_bodies.clear(); }
    bool empty() const { return m_states.empty(); }
    // Номер копии тела index или −1, если скорость тела не задана извне. Копия у тела одна на весь кадр: когда касания
    // ищутся заново посреди кадра, опора остаётся там, куда уже доехала.
    int add(int index, const Body& body);
    const BodyState& operator[](int index) const { return m_states[index]; }

    // Сдвигает опоры на подшаг h, с.
    void advance(Real h);
    // Даёт точкам площадки скорость и ускорение её опор. Плечи точек — в осях мира, live — занятые полосы.
    void movePoints(const PatchSupports& supports, const Lanes& live, const Lanes3& armA, const Lanes3& armB,
                    ConePatch& patch) const;

private:
    StepArray<BodyState> m_states; // скорости опор и сдвиг от начала кадра
    StepArray<int> m_bodies;       // какому телу принадлежит копия
};

} // namespace kp
