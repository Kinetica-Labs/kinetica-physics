#pragma once
// Тела массового режима со стороны процессора — всё, что меняет их между шагами: зеркало поз и скоростей (читается с карты
// после шага и правится вместе с ней), запись скорости и позы, импульс, ведомое движение и внешние сила и момент на один шаг
// (kernels/BodyKernels.cu). Тела — в номерах сцены, векторы — в мировых осях, поза тела — центр масс и главные оси.
// Ведомое тело — тело без массы, которому скорость задают снаружи (CubeSystem: led): идёт с ней, сил не слушается.

#include "CubeSystem.h"

namespace kp::gpu {

class CubeBodies {
public:
    // Сила и момент относительно центра масс, Н и Н·м, — или импульс и угловой импульс, Н·с и кг·м²/с.
    struct Wrench {
        Vector3 linear, angular;
    };
    // Массивы тел на карте: центр масс (3 числа на тело), главные оси (4), запись решателя (kStateFloats, FloatData.h); сон
    // (CubeSleep) — счёт покоя и признак сна тел ряда подвижных, без сна — пусто.
    struct Arrays {
        DeviceArray<float> &position, &orientation, &state;
        DeviceArray<float>* rest;
        DeviceArray<int>* asleep;
    };
    // rigid — аргумент ядер с массивами тел (RigidArrays); bodies — тела сцены, order — их места на карте, dynamic — сколько
    // из них в ряду подвижных (с массой и ведомые).
    CubeBodies(const Device& device, Arrays arrays, void* rigid, const std::vector<Body>& bodies, const std::vector<int>& order, int dynamic);
    // Состояния тел в порядке сцены: читаются с карты после шага, дальше — из памяти процессора.
    const std::vector<CubeSystem::State>& states();
    // Всё, что меняет тело, будит его спящий остров (перенос неподвижного тела — все острова): на ближайшем шаге.
    // Скорость центра масс и вращение, м/с и рад/с, — телу с массой или ведомому; неподвижному — отказ.
    void setVelocity(int body, Vector3 velocity, Vector3 spin);
    // Поза — любому телу, и неподвижному. Скорость остаётся; контакты найдутся на новом месте.
    void setPose(int body, Vector3 position, Quaternion orientation);
    // Ведомому телу — скорость, с которой оно за время dt, с, придёт в позу (Box3D b3Body_SetTargetTransform).
    void leadTo(int body, Vector3 position, Quaternion orientation, Real dt);
    // Сила (или импульс) linear, приложенная в точке point мира: момент — (point − центр масс) × linear.
    Wrench wrenchAt(int body, Vector3 linear, Vector3 point);
    // Сила и момент на ближайший шаг: складываются с уже приложенными, после шага обнуляются (как Body::force, torque).
    // Телу без массы — ничего.
    void applyForce(int body, const Wrench& wrench);
    // Импульс и угловой импульс — скорость меняется сразу: Δv = J / m, Δω = I⁻¹ L. Телу без массы — ничего.
    void applyImpulse(int body, const Wrench& wrench);
    // Взрыв в точке center, м: телам с массой ближе radius — прибавка скорости до speed, м/с, от центра и вверх.
    void blast(Vector3 center, Real radius, Real speed);

    // Дальше — для шага системы (CubeSystem::step). Начало шага: силы уходят на карту; ответ — меняли ли позы с прошлого
    // шага (кускам нужны новые места).
    bool begin();
    // Остров тела под силой — большой: малый считает подшаги сам и силы не видит. Вызывается, как CubeJoints::pinIslands.
    void pinIslands(void* parent, void* touched, void* pairsIn, int limit);
    // Сила и момент за подшаг h, с, — перед тяжестью.
    void push(float h);
    // Конец шага: силы сняты, зеркало устарело.
    void end();

private:
    CubeSystem::State& mirror(int body) { return states(), states_.at(size_t(body)); }
    void disturb(int body);

    const Device& device_;
    Arrays arrays_;
    void* rigid_;
    Function apply_, pin_, blast_;
    std::vector<int> order_;                       // место тела сцены среди тел на карте
    std::vector<Real> inverseMass_;                // по телам сцены; у ведомых и неподвижных — 0
    std::vector<Vector3> inverseInertia_;          // диагональ в главных осях
    int dynamic_;
    std::vector<CubeSystem::State> states_;        // зеркало
    bool fresh_ = false;                           // зеркало совпадает с картой
    bool moved_ = false;                           // позы меняли после прошлого шага
    std::vector<float> wrench_;                    // сила и момент каждого тела ряда подвижных, шесть чисел; пусто, пока сил не было
    bool forced_ = false;                          // на ближайший шаг приложена сила
    std::unique_ptr<DeviceArray<float>> onDevice_; // они же на карте
};

} // namespace kp::gpu
