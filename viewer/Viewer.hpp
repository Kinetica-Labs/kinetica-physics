#pragma once
// Состояние окна просмотра: какая сцена идёт, её мир, камера и что показывать.

#include "Camera.hpp"
#include "ContactOverlay.hpp"
#include "FrameRate.hpp"
#include "Scenes.hpp"
#include "world/DebugGeometry.hpp"
#include "world/WorldJoints.hpp"

#include <string>

struct Viewer {
    size_t scene = 0;
    kp::World world;
    Camera camera;
    kp::VehicleInput drive;
    bool paused = false, stepOnce = false;
    kp::StepMethod method = kp::StepMethod::Realtime; // чем шагает мир (World::method)
    int substeps = 8;         // подшагов на кадр основного шага
    // Сопротивление среды и сон покоящихся тел. Без них сцена считается так же, как в проверках. У сцен с точным
    // ответом воздуха нет никогда: формула — без него.
    bool isCalm = true;
    static constexpr double kAir = 0.1; // 1/с: раскачанная цепь теряет 99 % энергии за 33 с
    double air() const { return isCalm && !scenes()[scene].exact ? kAir : 0; }
    bool showContacts = true; // точки и нормали касаний
    bool showNumbers = true;  // номера тел
    // Рёбра, номера и отметки касаний тысяч тел закрывают сами тела: в большой сцене они выключены, пока их не включат.
    static constexpr size_t kCrowd = 500; // тел
    bool isCrowded() const { return world.bodies().size() > kCrowd; }
    ContactOverlay contactOverlay;
    // Отрезков на кадр точного шага: дальше сцена отстаёт от часов, но окно не замирает.
    static constexpr int kMostSegments = 8;
    double lag = 0;                         // на сколько отстала, с

    // Захват тела мышью. Луч от курсора находит тело и точку на нём; к точке цепляется упругая
    // привязь (TetherJoint), другой её конец идёт за курсором в плоскости экрана на той же
    // глубине. Привязь у мира одна: отпущенная, она остаётся без жёсткости и ничего не держит.
    struct Grab {
        int body = -1; // −1 — ничего не держим
        kp::TetherJoint* tether = nullptr; // привязь мира; создаётся при первом захвате
        double depth = 0; // расстояние от глаза до точки захвата вдоль взгляда, м
    } grab;
    // Собственная частота тела на привязи, Гц. Жёсткость — масса × (2π · частота)²: при 8 Гц
    // привязь, растянутая на 10 см, тянет с силой в 25 весов тела — хватает, чтобы вытащить куб
    // из-под двух десятков таких же.
    static constexpr double kGrabFrequency = 8;
    bool grabAt(kp::Vector3 direction);
    void dragTo(kp::Vector3 direction);
    void release();
    void explode(kp::Vector3 direction); // взрыв в точке, на которую указывает луч
    // Убирает из мира тело, которое держит мышь, а если она ничего не держит — тело под лучом.
    void eraseAt(kp::Vector3 direction);
    // Из сцены что-то убрали: её управление, точный ответ и приговор рассчитаны на все тела и больше не спрашиваются.
    bool isEdited = false;
    int frame = 0;
    // Итог проверки стандартной сцены (StandardScene::verdict) в её момент проверки: пустая строка — как должно.
    bool judged = false;
    std::string verdict;
    double worstError = 0, worstGap = 0; // наибольшие ошибка величины с точным решением и разрыв сочленений, м
    double lastStep = 0, slowestStep = 0; // время счёта шага, мс
    FrameRate::Frame pace;                // скорость рисования и физики за последние полсекунды
    int mostSegments = 0;                 // наибольшее число отрезков в одном шаге

    static constexpr kp::Real kFrame = kp::Real(1) / 60; // шаг мира, с

    // Строит сцену заново и наводит на неё камеру.
    void load(size_t index);
    void look(size_t index); // камера на сцену, до смены scene
    // Продвигает мир на один шаг и замеряет, сколько это заняло.
    void step();
    void finishFrame(); // номер кадра, разрыв сочленений, проверка сцены и ошибка против точного ответа
    // Рёбра тел, отметки касаний и натянутая привязь.
    kp::DebugGeometry geometry();
};
