# kphysics

Физический движок твёрдых тел [Kinetica Physics](https://github.com/Kinetica-Labs/kinetica-physics) для Python. Одна и та же
сцена даёт один и тот же ответ до последнего бита, на любом числе потоков.

```sh
pip install kphysics
python3 -m kphysics    # готовая сцена в браузере: шар разбивает стенку
```

![Шар пробивает стенку из кубиков](https://raw.githubusercontent.com/Kinetica-Labs/kinetica-physics/dev_clear/docs/figures/python-wall.gif)

```python
from kphysics import World

world = World()
world.add_box(size=(20, 1, 20), mass=0, position=(0, -0.5, 0))  # пол: масса 0 — неподвижен
ball = world.add_sphere(radius=0.5, mass=1, position=(0, 3, 0))
for frame in range(120):
    world.step(1 / 60)
print(ball.position)  # y — около 0.5: мяч лежит на полу

world.show()  # посчитать ещё пять секунд и показать в браузере
```

Метры, килограммы, секунды, радианы; ось y смотрит вверх. Кроме самого Python, ничего не нужно.

**Что есть:** коробка, шар, капсула, цилиндр, выпуклая оболочка; толчки, силы, моменты; шаровое сочленение, шарнир, ползун и
сварка, с пределами и мотором. `World()` считает точно, `World(REALTIME)` — быстрее, для больших сцен.

**Чего пока нет:** составных тел, событий касания и луча — они есть в движке на C++, но ещё не выведены в Python. Готовый пакет
собран для Linux: x86-64 с командами AVX2 и ARM64. Известные слабости движка перечислены
[честным списком](https://github.com/Kinetica-Labs/kinetica-physics/tree/dev_clear#чего-ещё-не-умеет).

Лицензия MIT.
