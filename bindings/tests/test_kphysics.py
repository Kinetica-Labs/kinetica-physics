"""Проверки обвязки. Аргумент — программа bindings-reference, та же сцена на C++; без него сверка с C++ пропускается."""

import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from kphysics import EXACT, REALTIME, PhysicsError, World

REFERENCE = sys.argv.pop(1) if len(sys.argv) > 1 else None
BROWSER = shutil.which("google-chrome")
# Кадры по 16 мс, первый — раньше загрузки страницы: так бывает в браузере, когда страница тяжёлая.
EARLY_FRAMES = """<!DOCTYPE html><meta charset="utf-8"><script>
{
  let time = performance.now() - 200;
  window.requestAnimationFrame = draw => { time += 16; if (time < 2000) setTimeout(draw, 0, time); };
}
</script>"""


def scene(method):
    """Сцена Reference.cpp, построенная из Python. Ответ — тела по порядку добавления."""
    world = World(method)
    bodies = [world.add_box((20, 1, 20), 0, (0, -0.5, 0))]
    bodies += [world.add_box((1, 1, 1), 1000, (0, height, 0)) for height in (0.5, 1.5, 2.5)]
    ball = world.add_sphere(0.3, 700, (-4, 2, 0.1))
    ball.set_velocity((9, 1, 0))
    ball.set_surface(restitution=0.5)
    bodies.append(ball)

    bodies.append(world.add_capsule(0.8, 0.2, 50, (3, 2, 3)))
    bodies.append(world.add_cylinder(1, 0.3, 80, (-3, 2, 3)))
    bodies.append(world.add_hull([(0, 1, 0), (0.5, 0, 0.5), (-0.5, 0, 0.5), (0, 0, -0.5)], 20, (3, 1, -3)))

    post = world.add_box((0.1, 2, 0.1), 0, (5, 3, 0))
    door = world.add_box((1, 1, 0.1), 10, (5.6, 3, 0))
    world.add_hinge(post, door, (5, 3, 0), (0, 1, 0)).set_motor(speed=2, strength=30)
    bodies += [post, door]

    for _ in range(120):
        world.step(1 / 60)
    return bodies


@unittest.skipUnless(REFERENCE, "нет программы bindings-reference")
class SameAnswer(unittest.TestCase):
    def compare(self, method, name):
        lines = subprocess.run([REFERENCE, name], capture_output=True, text=True, check=True).stdout.splitlines()
        expected = [[float.fromhex(number) for number in line.split()] for line in lines]
        found = [[*body.position, *body.orientation, *body.velocity, *body.spin] for body in scene(method)]
        self.assertEqual([[x.hex() for x in row] for row in found], [[x.hex() for x in row] for row in expected])
        self.assertGreater(abs(found[3][0]), 0.1, "шар не сдвинул верхний куб: сцена ничего не проверяет")

    def test_exact(self):
        self.compare(EXACT, "exact")

    def test_realtime(self):
        self.compare(REALTIME, "realtime")


class Laws(unittest.TestCase):
    def setUp(self):
        self.world = World(gravity=(0, 0, 0))
        self.box = self.world.add_box((1, 2, 3), 6)

    def test_velocity_comes_back(self):
        self.box.set_pose((1, 2, 3), (1, 2, 3, 4))
        self.box.set_velocity((1, 2, 3), (4, 5, 6))
        for found, given in zip((*self.box.velocity, *self.box.spin), (1, 2, 3, 4, 5, 6)):
            self.assertAlmostEqual(found, given, delta=1e-13)

    def test_push_force_and_torque(self):
        self.box.push((6, 0, 0))
        self.assertAlmostEqual(self.box.velocity.x, 1, delta=1e-15)  # J / m
        self.box.apply_force((0, 12, 0))
        self.box.apply_torque((0, 0, 2.5))
        self.world.step(0.5)
        self.assertAlmostEqual(self.box.velocity.y, 1, delta=1e-14)  # F t / m
        self.assertAlmostEqual(self.box.spin.z, 0.5, delta=1e-14)  # M t / I,  I = 6 (1² + 2²) / 12
        self.world.step(0.5)
        self.assertAlmostEqual(self.box.velocity.y, 1, delta=1e-14)  # сила действовала один шаг

    def test_platform_moves_by_itself(self):
        platform = self.world.add_box((1, 1, 1), 0, (9, 0, 0))
        platform.set_velocity((0, 2, 0))
        self.world.step(0.5)
        self.assertAlmostEqual(platform.position.y, 1, delta=1e-14)

    def test_slider_stops_at_its_limit(self):
        rail = self.world.add_box((1, 1, 1), 0, (0, 5, 0))
        slider = self.world.add_slider(rail, self.box, (0, 0, 0), (1, 0, 0))
        slider.set_limits(-1, 0.5)
        slider.set_motor(speed=1, strength=100)
        for _ in range(120):
            self.world.step(1 / 60)
        self.assertAlmostEqual(slider.coordinate, 0.5, delta=1e-3)
        self.assertAlmostEqual(self.box.position.x, 0.5, delta=1e-3)

    def test_ball_joint_and_weld_hold(self):
        for add in (World.add_ball_joint, World.add_weld):
            world = World(REALTIME)
            wall = world.add_box((1, 1, 1), 0)
            arm = world.add_box((1, 0.2, 0.2), 1, (1, 0, 0))
            add(world, wall, arm, (0.5, 0, 0))
            for _ in range(60):
                world.step(1 / 60)
            self.assertAlmostEqual(math.dist(arm.position, (0.5, 0, 0)), 0.5, delta=1e-3)


class Show(unittest.TestCase):
    def test_page_holds_the_motion(self):
        world = World()
        world.add_box((9, 1, 9), 0, (0, -0.5, 0))
        gone = world.add_sphere(1, 1, (0, 20, 0))
        tetrahedron = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, 0)]
        world.add_hull(tetrahedron, 1, (0, 5, 0))
        gone.remove()
        with tempfile.TemporaryDirectory() as folder:
            text = world.show(seconds=0.5, file=Path(folder) / "scene.html", browser=False).read_text(encoding="utf-8")
        scene = json.loads(text.split("const scene = ")[1].split(";\n")[0])
        self.assertEqual(len(scene["frames"]), 31)
        self.assertEqual(len(scene["shapes"]), 2)  # убранного тела нет
        self.assertEqual(len(scene["shapes"][1]["triangles"]), 4)
        fallen = scene["frames"][0][1][1] - scene["frames"][-1][1][1]
        self.assertAlmostEqual(fallen, 9.81 * 0.5**2 / 2, delta=1e-4)

    @unittest.skipUnless(BROWSER, "нет Chrome")
    def test_page_plays_by_itself(self):
        world = World()
        world.add_sphere(1, 1, (0, 5, 0))
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
            page = world.show(seconds=0.5, file=Path(folder) / "scene.html", browser=False)
            page.write_text(EARLY_FRAMES + page.read_text(encoding="utf-8"), encoding="utf-8")
            command = [BROWSER, "--headless", "--no-sandbox", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                       f"--user-data-dir={folder}/profile", "--virtual-time-budget=3000", "--dump-dom", page.as_uri()]
            text = subprocess.run(command, capture_output=True, text=True, timeout=60).stdout
        self.assertIn("0.50 с</output>", text, "страница не доиграла: остановилась на ошибке")


class Refusals(unittest.TestCase):
    """Неверный вызов объясняет ошибку и мира не портит."""

    def setUp(self):
        self.world = World()
        self.a = self.world.add_box((1, 1, 1), 1, (0, 5, 0))
        self.b = self.world.add_box((1, 1, 1), 1, (2, 5, 0))

    def refused(self, action, *arguments, **named):
        with self.assertRaises(PhysicsError) as caught:
            action(*arguments, **named)
        self.assertTrue(str(caught.exception))

    def test_numbers(self):
        nan, infinity = math.nan, math.inf
        self.refused(World, 7)
        self.refused(self.world.step, 0)
        self.refused(self.world.step, nan)
        self.refused(self.world.set_gravity, (0, infinity, 0))
        self.refused(self.world.add_box, (1, -1, 1), 1)
        self.refused(self.world.add_box, (1, 1, 1), -1)
        self.refused(self.world.add_box, (1e-200, 1e-200, 1e-200), 1)
        self.refused(self.world.add_sphere, nan, 1)
        self.refused(self.world.add_hull, [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)], 1)
        self.refused(self.world.add_hull, [], 1)
        self.refused(self.a.set_pose, (0, 0, 0), (0, 0, 0, 0))
        self.refused(self.a.set_velocity, (nan, 0, 0))
        self.refused(self.a.set_surface, restitution=2)
        self.assertEqual(self.a.position, (0, 5, 0))
        self.world.step(1 / 60)

    def test_joints(self):
        self.refused(self.world.add_hinge, self.a, self.b, (1, 5, 0), (0, 0, 0))
        self.refused(self.world.add_weld, self.a, self.a, (0, 5, 0))
        self.refused(self.world.add_weld, self.a, World().add_sphere(1, 1), (0, 5, 0))
        weld = self.world.add_weld(self.a, self.b, (1, 5, 0))
        self.refused(weld.set_motor, 1)
        self.refused(lambda: weld.coordinate)
        hinge = self.world.add_hinge(self.a, self.b, (1, 5, 0), (0, 1, 0))
        self.refused(hinge.set_limits, 1, -1)
        weld.remove()
        self.refused(weld.remove)
        self.assertEqual(hinge.coordinate, 0)

    def test_removed_body(self):
        hinge = self.world.add_hinge(self.a, self.b, (1, 5, 0), (0, 1, 0))
        self.a.remove()
        self.refused(lambda: self.a.position)
        self.refused(lambda: hinge.coordinate)  # ушло вместе с телом
        newcomer = self.world.add_sphere(1, 1, (0, 9, 0))  # занял то же место в мире
        self.refused(self.a.remove)
        self.assertEqual(newcomer.position, (0, 9, 0))
        self.world.step(1 / 60)


if __name__ == "__main__":
    unittest.main()
