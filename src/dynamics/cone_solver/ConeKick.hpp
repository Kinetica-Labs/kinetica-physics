#pragma once
// Что решатель острова знает о толчке, который решает, и о том, что было до него. Эти числа нужны сразу
// решателю (ConeSolver), накату (ConeCoast) и кругам (ConeRounds), поэтому лежат отдельно от каждого из них.
// Здесь же — подготовка толчка: что решение берёт от прошлых импульсов.

#include "ConeSystem.hpp"
#include "JointArcs.hpp"

#include <algorithm>

namespace kp {

// Допуски решателя. Скорости меряются долями наибольшей скорости, которую телу за подшаг дают внешние силы
// (forceSpeed) или импульсы касаний (contactSpeed).
constexpr Real kStillShare = Real(1e-4);    // держащая точка, которая ползёт медленнее этой доли, стоит
constexpr Real kBalancedShare = Real(1e-7); // остров, тела которого движутся медленнее, уравновешен: решать нечего
// Точка, которая до толчка шла быстрее этой доли, скользит. С такой же точностью решается последний толчок:
// грубее — и держащая точка в следующем кадре сошла бы за скользящую.
constexpr Real kSlideShare = Real(5e-3);
// Во столько раз быстрее скорости от внешних сил за подшаг ходят точки друг относительно друга или тела при
// решении, когда это удар, а не покой.
constexpr Real kImpactSpeedRatio = 12;

struct ConeKick {
    using Twist = ConeSystem::Twist;

    Real share = 1;         // доля подшага у толчка: ½ у первого и последнего толчка кадра, 1 у прочих
    bool bodiesMove = true; // после толчка тела идут подшаг; у последнего толчка кадра — нет

    Real contactSpeed = 0; // м/с: наибольшая скорость, которую телу за подшаг дают импульсы касаний
    Real forceSpeed = 0;   // м/с: и внешние силы

    StepArray<Twist> contactGain; // по телам: прибавка скорости за целый подшаг от импульсов прошлого толчка, M⁻¹ Jᵀ λ
    bool isWarm = false;          // contactGain посчитана по нынешним импульсам и плечам

    bool isCalm = true;         // ни одна точка не скользит
    bool hasHoldAnswer = false; // hold уже решил этот толчок, и круг начинается с его ответа
    bool isTurning = false;     // в скоростях точек есть дуга поворота плеч
    ArcSearch arcs;             // дуги сочленений, с которыми толчок решается

    Real slack = 0;          // м/с: столько точкам можно пройти до смены состояния; пока он есть, идёт накат
    Real maxPointTravel = 0; // м: путь самой быстрой точки за последний вызов решателя
    // По телам: сумма скоростей за подшаги, на которые тела сдвинуты накатом или выталкиванием, м/с.
    StepArray<Twist> summedVelocity;

    // Начало кадра: что решатель знал о прошлом острове, забыто.
    void startFrame();
    // Скорость, м/с, медленнее которой держащая точка стоит. Меряется по тяжести, а не по удару: рывки в одну
    // сторону складываются, и доля удара, прибавляясь каждый раз, уводила бы постройку. В невесомости
    // меряется по скорости от импульсов.
    Real standingSpeed() const { return std::max(kStillShare * forceSpeed, kBalancedShare * contactSpeed); }
    void measureForceSpeed(const ConeSystem& system);
    void measureContactSpeed();

    // Всё, с чего начинается решение толчка: импульсы прошлого, скорости тел с ними и дуги плеч.
    void begin(ConeSystem& system);
    // Тёплый старт: прибавка скорости contactGain от импульсов прошлого толчка, если её ещё нет.
    void warmStart(const ConeSystem& system);
    // Скорости тел до решения: свободный полёт за долю подшага ofShare и прибавка от импульсов прошлого толчка.
    void startVelocities(ConeSystem& system, Real ofShare) const;
    // Включает или выключает дугу поворота плеч в скоростях точек.
    void turnArms(ConeSystem& system, bool turning);

private:
    // Уменьшает импульсы прошлого толчка, если с ними хуже, чем без них.
    void shrinkWarmStart(ConeSystem& system);
};

} // namespace kp
