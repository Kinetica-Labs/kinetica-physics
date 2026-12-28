"""python3 -m kphysics — показать готовую сцену: шар бьёт точно в середину стенки из кубиков."""

from kphysics import REALTIME, World

world = World(REALTIME)
world.add_box(size=(24, 1, 24), mass=0, position=(0, -0.5, 0))
for row in range(6):
    bricks = 7 - row % 2  # короткий ряд целиком лежит на длинном: края стены ровные
    for brick in range(bricks):
        side = brick - (bricks - 1) / 2
        world.add_box(size=(0.5, 0.5, 0.98), mass=20, position=(0, 0.25 + 0.5 * row, side))
ball = world.add_sphere(radius=0.6, mass=300, position=(-9, 1.5, 0))
ball.set_velocity((14, 2, 0))
world.show(seconds=6)
