"""Физический движок Kinetica для Python. Ничего, кроме самого Python, ставить не нужно.

    from kphysics import World

    world = World()
    world.add_box(size=(20, 1, 20), mass=0, position=(0, -0.5, 0))  # пол: масса 0 — неподвижен
    ball = world.add_sphere(radius=0.5, mass=1, position=(0, 3, 0))
    for frame in range(120):
        world.step(1 / 60)
    print(ball.position)
    world.show()  # что будет дальше — в браузере

Единицы — метры, килограммы, секунды, радианы; ось y смотрит вверх. Ответ тот же, что из C++, до последнего бита.
Неверный вызов бросает PhysicsError с объяснением и мира не меняет.
"""

import ctypes
import math
import os
import sys
from ctypes import POINTER, Structure, c_char_p, c_double, c_int, c_size_t, c_uint64, c_void_p
from pathlib import Path
from typing import NamedTuple

from kphysics import _show

__all__ = ["World", "Body", "Joint", "Vector", "Quaternion", "PhysicsError", "EXACT", "REALTIME"]

EXACT = 0  # точный шаг, эталон: цена кадра растёт с числом ударов
REALTIME = 1  # основной шаг: для окна, игр и роботов


class PhysicsError(ValueError):
    """Движок отказался выполнить вызов; текст говорит почему."""


class Vector(NamedTuple):
    x: float
    y: float
    z: float


class Quaternion(NamedTuple):
    w: float
    x: float
    y: float
    z: float


class _Vec3(Structure):
    _fields_ = [(name, c_double) for name in "xyz"]


class _Quat(Structure):
    _fields_ = [(name, c_double) for name in "wxyz"]


class _BodyId(Structure):
    _fields_ = [("id", c_uint64)]


class _JointId(Structure):
    _fields_ = [("id", c_uint64)]


# Функции kphysics.h: ответ и аргументы.
_WORLD = c_void_p
_FUNCTIONS = {
    "kp_error": (c_char_p,),
    "kp_world_create": (_WORLD, c_int),
    "kp_world_destroy": (None, _WORLD),
    "kp_set_gravity": (c_int, _WORLD, _Vec3),
    "kp_step": (c_int, _WORLD, c_double),
    "kp_add_box": (_BodyId, _WORLD, _Vec3, c_double, _Vec3),
    "kp_add_sphere": (_BodyId, _WORLD, c_double, c_double, _Vec3),
    "kp_add_capsule": (_BodyId, _WORLD, c_double, c_double, c_double, _Vec3),
    "kp_add_cylinder": (_BodyId, _WORLD, c_double, c_double, c_double, _Vec3),
    "kp_add_hull": (_BodyId, _WORLD, POINTER(_Vec3), c_size_t, c_double, _Vec3),
    "kp_remove_body": (c_int, _WORLD, _BodyId),
    "kp_contains": (c_int, _WORLD, _BodyId),
    "kp_position": (_Vec3, _WORLD, _BodyId),
    "kp_orientation": (_Quat, _WORLD, _BodyId),
    "kp_velocity": (_Vec3, _WORLD, _BodyId),
    "kp_spin": (_Vec3, _WORLD, _BodyId),
    "kp_set_pose": (c_int, _WORLD, _BodyId, _Vec3, _Quat),
    "kp_set_velocity": (c_int, _WORLD, _BodyId, _Vec3, _Vec3),
    "kp_set_surface": (c_int, _WORLD, _BodyId, c_double, c_double),
    "kp_apply_impulse": (c_int, _WORLD, _BodyId, _Vec3, _Vec3),
    "kp_apply_force": (c_int, _WORLD, _BodyId, _Vec3, _Vec3),
    "kp_apply_torque": (c_int, _WORLD, _BodyId, _Vec3),
    "kp_add_ball_joint": (_JointId, _WORLD, _BodyId, _BodyId, _Vec3),
    "kp_add_hinge": (_JointId, _WORLD, _BodyId, _BodyId, _Vec3, _Vec3),
    "kp_add_slider": (_JointId, _WORLD, _BodyId, _BodyId, _Vec3, _Vec3),
    "kp_add_weld": (_JointId, _WORLD, _BodyId, _BodyId, _Vec3),
    "kp_remove_joint": (c_int, _WORLD, _JointId),
    "kp_coordinate": (c_double, _WORLD, _JointId),
    "kp_set_limits": (c_int, _WORLD, _JointId, c_double, c_double),
    "kp_set_motor": (c_int, _WORLD, _JointId, c_double, c_double),
}


def _load():
    """Библиотека: где укажет KPHYSICS_LIBRARY, рядом с этим файлом или в каталоге сборки build/."""
    name = {"win32": "kphysics.dll", "darwin": "libkphysics.dylib"}.get(sys.platform, "libkphysics.so")
    here = Path(__file__).resolve().parent
    places = [here / name, here.parents[2] / "build" / "bindings" / name]
    if "KPHYSICS_LIBRARY" in os.environ:
        places = [Path(os.environ["KPHYSICS_LIBRARY"])]
    for place in places:
        if place.exists():
            library = ctypes.CDLL(str(place))
            for function, (answer, *arguments) in _FUNCTIONS.items():
                getattr(library, function).restype = answer
                getattr(library, function).argtypes = arguments
            return library
    raise ImportError(f"нет {name}: соберите движок (cmake -B build -DKP_BINDINGS=ON && cmake --build build)")


_library = _load()


def _call(function, *arguments):
    answer = getattr(_library, function)(*arguments)
    error = _library.kp_error()
    if error:
        raise PhysicsError(error.decode())
    return answer


def _vec3(values):
    x, y, z = values
    return _Vec3(x, y, z)


def _vector(v):
    return Vector(v.x, v.y, v.z)


class World:
    """Мир: тела, сочленения и шаг времени."""

    def __init__(self, method=EXACT, gravity=(0, -9.81, 0)):
        self._shapes = []  # (номер тела, его форма для показа)
        self._handle = None
        self._handle = _call("kp_world_create", method)
        self.set_gravity(gravity)

    def __del__(self, destroy=_library.kp_world_destroy):
        destroy(self._handle)

    def set_gravity(self, gravity):
        """Сила тяжести, м/с²."""
        _call("kp_set_gravity", self._handle, _vec3(gravity))

    def step(self, seconds):
        """Продвинуть мир на столько секунд; обычно 1/60."""
        _call("kp_step", self._handle, seconds)

    def show(self, seconds=5, file="scene.html", browser=True):
        """Посчитать столько секунд и показать движение в браузере. Мир после этого стоит в конце показанного.

        Страница ложится в file и заменяет прежнюю; browser=False — не открывать. Ответ — полный путь к ней.
        """
        shapes, bodies = [], []
        for body_id, shape in self._shapes:
            if _library.kp_contains(self._handle, body_id):
                shapes.append(shape)
                bodies.append(Body(self, body_id))
        frames = []
        for _ in range(round(seconds * 60) + 1):
            if frames:
                self.step(1 / 60)
            frames.append([[round(x, 5) for x in (*body.position, *body.orientation)] for body in bodies])
        page = _show.write_page(shapes, frames, file)
        if browser:
            _show.open_page(page)
        return page

    # Размеры — полные, как их меряют линейкой: стороны, высота. Масса — кг, ноль — тело неподвижно.

    def add_box(self, size, mass, position=(0, 0, 0)):
        half = [side / 2 for side in size]
        return self._added({"box": half}, mass, _call("kp_add_box", self._handle, _vec3(half), mass, _vec3(position)))

    def add_sphere(self, radius, mass, position=(0, 0, 0)):
        body_id = _call("kp_add_sphere", self._handle, radius, mass, _vec3(position))
        return self._added({"capsule": [0, radius]}, mass, body_id)

    def add_capsule(self, length, radius, mass, position=(0, 0, 0)):
        """Капсула вдоль оси y; length — прямая часть, без круглых концов."""
        body_id = _call("kp_add_capsule", self._handle, length / 2, radius, mass, _vec3(position))
        return self._added({"capsule": [length / 2, radius]}, mass, body_id)

    def add_cylinder(self, height, radius, mass, position=(0, 0, 0)):
        """Цилиндр вдоль оси y."""
        body_id = _call("kp_add_cylinder", self._handle, height / 2, radius, mass, _vec3(position))
        return self._added({"cylinder": [height / 2, radius]}, mass, body_id)

    def add_hull(self, points, mass, position=(0, 0, 0)):
        """Выпуклая оболочка точек; position — куда поставить начало их осей."""
        corners = [_vec3(point) for point in points]
        array = (_Vec3 * len(corners))(*corners)
        body = Body(self, _call("kp_add_hull", self._handle, array, len(corners), mass, _vec3(position)))
        shape = {"triangles": _show.hull_triangles(_show.to_body_axes(points, position, body))}
        return self._added(shape, mass, body._id)

    def _added(self, shape, mass, body_id):
        self._shapes.append((body_id, {**shape, "fixed": mass == 0}))
        return Body(self, body_id)

    # Сочленения: точка anchor и ось axis заданы в мире, при нынешних позах тел.

    def add_ball_joint(self, a, b, anchor):
        """Шаровое: общая точка, повороты свободны."""
        return self._connect("kp_add_ball_joint", a, b, anchor)

    def add_hinge(self, a, b, anchor, axis):
        """Шарнир: поворот вокруг оси, как у двери."""
        return self._connect("kp_add_hinge", a, b, anchor, axis)

    def add_slider(self, a, b, anchor, axis):
        """Ползун: движение вдоль оси, как у ящика стола."""
        return self._connect("kp_add_slider", a, b, anchor, axis)

    def add_weld(self, a, b, anchor):
        """Сварка: тела движутся как одно."""
        return self._connect("kp_add_weld", a, b, anchor)

    def _connect(self, function, a, b, *vectors):
        if a._world is not self or b._world is not self:
            raise PhysicsError("сочленение: тело из другого мира")
        return Joint(self, _call(function, self._handle, a._id, b._id, *map(_vec3, vectors)))


class Body:
    """Тело мира. Создаёт его мир: world.add_box, world.add_sphere и другие."""

    def __init__(self, world, body_id):
        self._world, self._id = world, body_id

    def _call(self, function, *arguments):
        return _call(function, self._world._handle, self._id, *arguments)

    @property
    def position(self):
        """Центр масс, м."""
        return _vector(self._call("kp_position"))

    @property
    def orientation(self):
        q = self._call("kp_orientation")
        return Quaternion(q.w, q.x, q.y, q.z)

    @property
    def velocity(self):
        """Скорость центра масс, м/с."""
        return _vector(self._call("kp_velocity"))

    @property
    def spin(self):
        """Угловая скорость в осях мира, рад/с."""
        return _vector(self._call("kp_spin"))

    def set_pose(self, position, orientation=(1, 0, 0, 0)):
        self._call("kp_set_pose", _vec3(position), _Quat(*orientation))

    def set_velocity(self, velocity, spin=(0, 0, 0)):
        """Телу массы 0 так задают движение платформы: ничто его не остановит."""
        self._call("kp_set_velocity", _vec3(velocity), _vec3(spin))

    def set_surface(self, friction=0.5, restitution=0):
        """Трение и отскок: 0 — прилипает, 1 — отскакивает с той же скоростью."""
        self._call("kp_set_surface", friction, restitution)

    def push(self, impulse, point=None):
        """Толчок, Н·с, в точке мира; без точки — в центр масс."""
        self._call("kp_apply_impulse", _vec3(impulse), _vec3(self.position if point is None else point))

    def apply_force(self, force, point=None):
        """Сила, Н, на следующий шаг; без точки — в центр масс."""
        self._call("kp_apply_force", _vec3(force), _vec3(self.position if point is None else point))

    def apply_torque(self, torque):
        """Момент, Н·м, на следующий шаг."""
        self._call("kp_apply_torque", _vec3(torque))

    def remove(self):
        """Убрать тело из мира вместе с его сочленениями."""
        self._call("kp_remove_body")


class Joint:
    """Сочленение двух тел. Координата, пределы и мотор есть у шарнира и ползуна."""

    def __init__(self, world, joint_id):
        self._world, self._id = world, joint_id

    def _call(self, function, *arguments):
        return _call(function, self._world._handle, self._id, *arguments)

    @property
    def coordinate(self):
        """Угол шарнира, рад, или ход ползуна, м."""
        return self._call("kp_coordinate")

    def set_limits(self, lower=-math.inf, upper=math.inf):
        self._call("kp_set_limits", lower, upper)

    def set_motor(self, speed, strength=math.inf):
        """Держать скорость, рад/с или м/с, силой не больше strength; strength=0 — мотор выключен."""
        self._call("kp_set_motor", speed, strength)

    def remove(self):
        self._call("kp_remove_joint")
