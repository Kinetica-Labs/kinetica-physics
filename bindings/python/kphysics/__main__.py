"""python3 -m kphysics — показать готовую сцену: шар разбивает стенку из кубиков."""

from kphysics import REALTIME, World

world = World(REALTIME)
world.add_box(size=(24, 1, 24), mass=0, position=(0, -0.5, 0))
for row in range(6):
    for column in range(7):
        shift = 0.5 * (row % 2)
        world.add_box(size=(0.5, 0.5, 0.98), mass=20, position=(0, 0.25 + 0.5 * row, column - 3 + shift))
ball = world.add_sphere(radius=0.6, mass=300, position=(-9, 1.5, 0.3))
ball.set_velocity((14, 2, 0))
world.show(seconds=6)
