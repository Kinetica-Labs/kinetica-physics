"""Мячик падает на пол и подскакивает."""

from kphysics import REALTIME, World

world = World(REALTIME)
floor = world.add_box(size=(20, 1, 20), mass=0, position=(0, -0.5, 0))
ball = world.add_sphere(radius=0.5, mass=1, position=(0, 3, 0))
floor.set_surface(restitution=0.8)
ball.set_surface(restitution=0.8)

for frame in range(121):
    if frame % 6 == 0:
        height = ball.position.y
        print(f"{frame / 60:.1f} с  {height:.2f} м  " + " " * round(20 * height) + "o")
    world.step(1 / 60)
