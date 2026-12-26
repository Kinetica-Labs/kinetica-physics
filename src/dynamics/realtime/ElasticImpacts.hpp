#pragma once
// Упругие удары кадра — до подшагов: каждый в свой миг, там, где тела встретились, с отскоком и трением
// (impacts/ImpactSequence). Проход отскока после подшагов, как b3ApplyRestitutionW у Box3D, терял трение удара и
// порой прибавлял энергию.
//
// Решатель касаний об ударах не знает. Он получает кадр, в котором ударенные тела с самого начала летят со
// скоростями после удара, но из другого места — из того, откуда к мигу удара пришли бы на своё (FreeFlight). После
// решателя сдвиг тел снова считается от настоящего начала кадра.

#include "FrameData.hpp"

namespace kp {

class ImpactSequence;

class ElasticImpacts {
public:
    explicit ElasticImpacts(FrameData& frame) : m_frame(frame) {}

    // Бьёт упругие пары и переставляет ударенные тела, их инерцию и точки касания в новое начало кадра.
    void strike();
    // Возвращает телам и касаниям настоящее начало кадра.
    void restoreFrameStart();

private:
    struct MovedBody {
        size_t index;
        Vector3 position; // настоящее начало кадра
        Quaternion orientation;
        Float3 shift; // насколько новое начало отстоит от него, м
        Rotation<float> turn;
    };
    struct MovedContact {
        size_t index;
        std::array<PointInput<float>, 4> points; // в настоящем начале кадра
    };

    bool isMoved(size_t body) const { return !m_isMoved.empty() && m_isMoved[body]; }
    void moveContacts(const ImpactSequence& impacts);
    void moveBodies(const ImpactSequence& impacts);

    FrameData& m_frame;
    StepArray<unsigned char> m_isMoved; // по телам
    StepArray<MovedBody> m_bodies;
    StepArray<MovedContact> m_contacts;
};

} // namespace kp
