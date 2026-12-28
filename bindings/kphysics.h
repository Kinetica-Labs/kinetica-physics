#ifndef KPHYSICS_H
#define KPHYSICS_H
/* Движок для любого языка: тонкий фасад на Си.
 *
 *   kp_world* world = kp_world_create(KP_REALTIME);
 *   kp_add_box(world, (kp_vec3){10, 0.5, 10}, 0, (kp_vec3){0, -0.5, 0});               // пол: масса 0 — неподвижен
 *   kp_body cube = kp_add_box(world, (kp_vec3){0.5, 0.5, 0.5}, 1000, (kp_vec3){0, 3, 0}); // куб в 1 м, 1000 кг
 *   for (int frame = 0; frame < 120; ++frame) kp_step(world, 1.0 / 60);
 *   double height = kp_position(world, cube).y;
 *   kp_world_destroy(world);
 *
 * Единицы — метры, килограммы, секунды, радианы; ось y смотрит вверх. Физика та же, что из C++, до последнего бита.
 *
 * Ошибка программу не роняет. Неудачный вызов ничего в мире не меняет и отвечает нулём (0, NULL, пустой номер), а
 * kp_error() говорит словами, что не так. Удачный вызов делает kp_error() пустой строкой.
 *
 * С одним миром работает один поток за раз; разные миры друг другу не мешают.
 */

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) && defined(KP_BUILDING_LIBRARY)
#define KP_API __declspec(dllexport)
#elif defined(_WIN32)
#define KP_API __declspec(dllimport)
#else
#define KP_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct kp_world kp_world;
typedef struct { double x, y, z; } kp_vec3;
typedef struct { double w, x, y, z; } kp_quat;

/* Номера тела и сочленения. {0} — пустой номер: такого в мире нет. Номер убранного не достаётся никому другому. */
typedef struct { uint64_t id; } kp_body;
typedef struct { uint64_t id; } kp_joint;

typedef enum {
    KP_EXACT = 0,   /* точный шаг, эталон: цена кадра растёт с числом ударов */
    KP_REALTIME = 1 /* основной шаг: для окна, игр и роботов */
} kp_step_method;

/* Что не так с последним вызовом этого потока; пустая строка — всё хорошо. Живёт до следующего вызова. */
KP_API const char* kp_error(void);

/* Мир. Тяжесть, если её не задать, — 9,81 м/с² вниз по оси y. */
KP_API kp_world* kp_world_create(kp_step_method method);
KP_API void kp_world_destroy(kp_world* world); /* NULL разрешён */
KP_API int kp_set_gravity(kp_world* world, kp_vec3 gravity);
KP_API int kp_step(kp_world* world, double seconds);

/* Тела. Размеры — половины сторон и радиусы, м; масса — кг, ноль — тело неподвижно. Капсула и цилиндр вытянуты вдоль
 * своей оси y; half_length — половина прямой части капсулы. */
KP_API kp_body kp_add_box(kp_world* world, kp_vec3 half_extents, double mass, kp_vec3 position);
KP_API kp_body kp_add_sphere(kp_world* world, double radius, double mass, kp_vec3 position);
KP_API kp_body kp_add_capsule(kp_world* world, double half_length, double radius, double mass, kp_vec3 position);
KP_API kp_body kp_add_cylinder(kp_world* world, double half_height, double radius, double mass, kp_vec3 position);
/* Выпуклая оболочка точек; position — куда поставить начало их осей. kp_position тела — его центр масс. */
KP_API kp_body kp_add_hull(kp_world* world, const kp_vec3* points, size_t count, double mass, kp_vec3 position);
KP_API int kp_remove_body(kp_world* world, kp_body body); /* вместе с его сочленениями */
KP_API int kp_contains(const kp_world* world, kp_body body); /* 1 — такое тело в мире есть, 0 — нет; это не ошибка */

/* Где тело и как движется. Телу массы 0 скорость задаёт программа, и ничто его не остановит: так делают платформы. */
KP_API kp_vec3 kp_position(const kp_world* world, kp_body body);
KP_API kp_quat kp_orientation(const kp_world* world, kp_body body);
KP_API kp_vec3 kp_velocity(const kp_world* world, kp_body body); /* м/с */
KP_API kp_vec3 kp_spin(const kp_world* world, kp_body body);     /* рад/с, в осях мира */
KP_API int kp_set_pose(kp_world* world, kp_body body, kp_vec3 position, kp_quat orientation);
KP_API int kp_set_velocity(kp_world* world, kp_body body, kp_vec3 velocity, kp_vec3 spin);
KP_API int kp_set_surface(kp_world* world, kp_body body, double friction, double restitution); /* отскок от 0 до 1 */

/* Толчок (Н·с) и сила (Н) в точке мира, момент (Н·м). Сила и момент действуют один шаг. */
KP_API int kp_apply_impulse(kp_world* world, kp_body body, kp_vec3 impulse, kp_vec3 point);
KP_API int kp_apply_force(kp_world* world, kp_body body, kp_vec3 force, kp_vec3 point);
KP_API int kp_apply_torque(kp_world* world, kp_body body, kp_vec3 torque);

/* Сочленения двух разных тел в точке anchor мира, при нынешних позах: поставьте тела на места и соедините. */
KP_API kp_joint kp_add_ball_joint(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor);
KP_API kp_joint kp_add_hinge(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor, kp_vec3 axis);
KP_API kp_joint kp_add_slider(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor, kp_vec3 axis);
KP_API kp_joint kp_add_weld(kp_world* world, kp_body a, kp_body b, kp_vec3 anchor);
KP_API int kp_remove_joint(kp_world* world, kp_joint joint);

/* Шарнир и ползун: угол, рад, или ход, м; пределы хода; мотор, который держит скорость (рад/с или м/с) силой не больше
 * strength (Н·м или Н). Мотор силы 0 выключен. */
KP_API double kp_coordinate(const kp_world* world, kp_joint joint);
KP_API int kp_set_limits(kp_world* world, kp_joint joint, double lower, double upper);
KP_API int kp_set_motor(kp_world* world, kp_joint joint, double speed, double strength);

#ifdef __cplusplus
}
#endif
#endif
