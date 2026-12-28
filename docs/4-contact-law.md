# 4. Закон касания

[3. Где касаются](3-contact.md) · [Оглавление](README.md) · дальше: [5. Как найти силы](5-solvers.md)

**Вопрос.** Ящик стоит на полу. С какой силой пол его держит — и откуда пол это знает?

**Опирается на:** [третий закон Ньютона](0-newton-and-euler.md#третий-толкнул--толкнули-тебя) и [точки касания](3-contact.md#от-оси-к-точкам). **Пригодится:** эту задачу решает [глава 5](5-solvers.md).

## Простыми словами

Пол ленив. Он толкает ровно столько, чтобы ящик в него не провалился, и ни каплей больше. Он никогда не тянет к себе. А вбок — трением — он
держит не сильнее, чем его прижали: бумажку на столе сдвинет палец, а из-под шкафа её не вытащить.

![Конус трения и ближайшая разрешённая сила](figures/friction-cone.svg)

Нарисуем все силы, которые полу разрешены. Прижали сильнее — вбок можно больше. Получается **конус**. Весь закон касания: ответ пола лежит
в этом конусе.

## Закон

Импульс касания разложим на часть вдоль нормали $\lambda_n$ и часть поперёк $\lambda_t$. Скорость расхождения точек — на $u_n$ и $u_t$.

```math
\lambda_n \ge 0, \qquad u_n \ge 0, \qquad \lambda_n u_n = 0, \qquad |\lambda_t| \le \mu \lambda_n .
```

Слева направо: пол не тянет; тела не входят друг в друга; давит только то, что касается; трение не больше $\mu$ от прижатия. И если точка
скользит, трение стоит на пределе и направлено против скольжения. Все разрешённые импульсы образуют множество $K$, **конус Кулона**.

Точка бывает в трёх состояниях: **держит** (внутри конуса), **скользит** (на его поверхности), **открыта** (ноль).

Связь с телами одна на всех. $J$ переводит скорости тел в скорости точек, а $J^T$ — импульсы точек в импульсы тел:

```math
u = Jv + b, \qquad M(v - v_0) = J^T \lambda .
```

Почему та же матрица, только повёрнутая? Работа не должна зависеть от того, где её считать: $\lambda \cdot (Jv) = (J^T\lambda) \cdot v$. Третий
закон Ньютона здесь — разные знаки у тел $a$ и $b$ в одной строке $J$.

<details><summary>Код: J: скорости тел → скорости точек</summary>

[`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp)

```cpp
// Скорость точек вдоль осей площадки при скоростях тел v: J v = (v_b − v_a) + (ω_b × r_b − ω_a × r_a).
inline Lanes3 relativePointVelocity(const ConePatch& p, const ConeSystem::Twist& a, const ConeSystem::Twist& b) {
    return toAxes(p, (wide(b.linear) - wide(a.linear)) +
                         (cross(wide(b.angular), p.armB) - cross(wide(a.angular), p.armA)));
}
```

</details>
<details><summary>Код: Jᵀ: импульсы точек → импульсы тел</summary>

[`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp)

```cpp
// Импульсы точек — телам: Jᵀ λ. Телу a достаётся минус то, что получает b.
inline void accumulateImpulses(const ConePatch& p, const Lanes3& impulse, ConeSystem::Twist* force) {
    const Lanes3 world = toWorld(p, impulse);
    const Lanes linear = sums(world);
    force[p.a].linear -= linear;
    force[p.a].angular -= sums(cross(p.armA, world));
    force[p.b].linear += linear;
    force[p.b].angular += sums(cross(p.armB, world));
}
```

</details>

## Игрушечный случай: шар падает на пол

Масса $m$, летит вниз: $v_0 < 0$. Закон говорит: либо шар уходит сам, либо $v = 0$. В этом «либо — либо» вся трудность: условие не
уравнение, производной у него нет.

Сделаем пол чуть-чуть мягким, с жёсткостью $\rho$, и спросим, какая скорость делает **меньше всего** такую сумму:

```math
\tfrac12 m (v - v_0)^2 + \tfrac12 \rho \min(v, 0)^2 .
```

Первое слагаемое говорит «не меняй движение без нужды», второе — «не лезь в пол». Приравняем производную к нулю:

```math
v = \frac{m}{m + \rho}\,v_0 = \frac{\varepsilon}{1 + \varepsilon}\,v_0, \qquad \varepsilon = \frac{m}{\rho} .
```

![Чаша с одним дном](figures/objective.svg)

Чем жёстче пол, тем ближе ответ к нулю. А «либо — либо» исчезло: у гладкой чаши одно дно, и найти его умеет любой школьник с калькулятором
производных.

Удивительно, что так можно поступить с **любым** числом тел и касаний сразу, вместе с трением.

## Главная теорема: силы — это дно чаши

Пусть $P$ — проекция на $K$, то есть ближайшая к данной разрешённая сила. $|x|_M^2 = x^T M x$ — удвоенная энергия.

**Теорема 1.** Функция

```math
f(v) = \tfrac12 |v - v_0|_M^2 + \frac{1}{2\rho} \left| P\big(\lambda_0 - \rho (Jv + b)\big) \right|^2
```

имеет ровно один минимум. В нём $M(v - v_0) = J^T \lambda$, где $\lambda = P(\lambda_0 - \rho(Jv + b))$ — разрешённые импульсы.

**Доказательство.** Сначала лемма: у функции $\varphi(y) = \frac12 |P(y)|^2$ градиент равен $P(y)$.

Конус обладает свойством, которого нет у произвольного множества: остаток $y - P(y)$ перпендикулярен $P(y)$ (иначе можно было бы
приблизиться к $y$, растянув или сжав $P(y)$, а конус это позволяет). По теореме Пифагора

```math
\varphi(y) = \tfrac12 |y|^2 - \tfrac12 |y - P(y)|^2 .
```

Второе слагаемое — половина квадрата расстояния до выпуклого множества, его градиент — $y - P(y)$. Вычитаем: $\nabla\varphi = P(y)$.

Эта функция ещё и выпукла: проекция монотонна, $(P(y) - P(z)) \cdot (y - z) \ge 0$. Значит, второе слагаемое $f$ выпукло, а первое —
строго выпукло и растёт во все стороны, потому что массы положительны. У такой функции ровно один минимум, и в нём градиент равен нулю:

```math
M(v - v_0) - J^T P\big(\lambda_0 - \rho(Jv + b)\big) = 0 . \qquad \blacksquare
```

Остановимся на том, что произошло. Мы не искали силы. Мы искали дно чаши — а силы оказались её наклоном. И дно **одно**: движок не
выбирает между ответами, их нет.

## Что может стоять, то стоит

Устойчиво ли решение? Поставим карточный домик. Если есть **хоть какой-нибудь** набор разрешённых сил, который уравновешивает вес, домик
обязан стоять. Решатель, который этого не гарантирует, домик уронит.

**Теорема 2** (по Моро). Рассмотрим абсолютно жёсткую задачу: из скоростей $v$, при которых $\lambda \cdot Jv \ge 0$ для всех
$\lambda \in K$, выбрать ближайшую к $v_0$ в норме $|\cdot|_M$. Если найдутся $\lambda \in K$ с $M v_0 + J^T \lambda = 0$, то ответ — $v = 0$.

**Доказательство.** Допустимые скорости образуют выпуклый конус $C$. Ближайшая к $v_0$ точка конуса — ноль тогда и только тогда, когда
$v_0$ смотрит прочь от всего конуса: $v_0^T M v \le 0$ для всех $v \in C$. Проверим: $v_0^T M v = -(J^T\lambda) \cdot v = -\lambda \cdot Jv \le 0$. ∎

Силы называть не потребовалось: достаточно, что они **существуют**. На рисунке слева ответ опоры лежит внутри конуса, и брусок стоит.
Условие для горки — $\mathrm{tg} \alpha \le \mu$.

## Проекция на конус

Осталась одна формула — ближайшая точка конуса. По рисунку справа: внутри — сама точка; под «обратным» конусом — ноль; иначе — на
поверхность. На поверхности всё происходит в плоскости (нормаль, направление скольжения), и там это проекция точки $(y_n, |y_t|)$ на луч
$(1, \mu)$:

```math
\lambda_n = \frac{y_n + \mu |y_t|}{1 + \mu^2}, \qquad \lambda_t = \mu \lambda_n \frac{y_t}{|y_t|} .
```

<details><summary>Код: кто держит, а кто открыт</summary>

[`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp)

```cpp
struct ConeRegions {
    LaneMask inside, open;
};

inline ConeRegions regionsOf(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    const Lanes zero{};
    const Lanes tangent = tangentSquared(y);
    const Lanes limit = pick(c.coneFriction > zero, friction * y.x, c.cylinderLimit);
    const LaneMask inside = ((y.x > zero) & (tangent <= limit * limit)) | c.isLocked;
    // Ближайшая сила — ноль, если y в конусе, двойственном разрешённому: y_n ≤ 0 и μ |y_t| ≤ |y_n|.
    // У скользящей точки с ненулевым пределом трения такого конуса нет: касательную часть она оставляет.
    const LaneMask hasPolarCone = (c.coneFriction > zero) | (c.cylinderLimit <= zero);
    const LaneMask open = (y.x <= zero) & hasPolarCone &
                          (c.coneFriction * c.coneFriction * tangent <= y.x * y.x) & ~c.isLocked;
    return {inside, open};
}
```

</details>
<details><summary>Код: проекция на поверхность</summary>

[`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp)

```cpp
inline ConeSurfacePoint projectOntoSurface(const ConePoints& c, Lanes normalPart, Lanes tangentLength,
                                           const Lanes& friction) {
    const Lanes zero{};
    const Lanes one = all(1);
    const Lanes normal = larger((normalPart + c.coneFriction * tangentLength) / (one + c.coneFriction * c.coneFriction),
                                zero);
    const Lanes frictionLimit = pick(c.coneFriction > zero, friction * normal, c.cylinderLimit);
    return {normal, smaller(frictionLimit / pick(tangentLength > zero, tangentLength, one), one)};
}
```

</details>
<details><summary>Код: закон целиком, для четырёх точек сразу</summary>

[`src/dynamics/cone_solver/ConeMath.hpp`](../src/dynamics/cone_solver/ConeMath.hpp)

```cpp
// Проекция y на разрешённые силы. Корень и деление нужны только тем, кто на поверхности.
inline Lanes3 projectOntoCoulomb(const ConePoints& c, const Lanes3& y, const Lanes& friction) {
    if (c.isLine) return projectOntoLine(c, y);
    const auto [inside, open] = regionsOf(c, y, friction);
    if (!any(~(inside | open))) return pick(inside, y, Lanes3{});
    const auto [normal, tangentScale] = projectOntoSurface(c, y.x, root(tangentSquared(y)), friction);
    return pick(inside, y, pick(open, Lanes3{}, Lanes3{normal, tangentScale * y.y, tangentScale * y.z}));
}
```

</details>

## Где это ломается

**Скользящая точка взлетает.** Условие теоремы 2, $\lambda \cdot u \ge 0$ для всего конуса, для скользящей точки означает
$u_n \ge \mu |u_t|$: чтобы скользить, она должна ещё и подниматься. У настоящего ящика такого нет. Чтобы увидеть, откуда это, возьмите
$\lambda = (1, -\mu u_t/|u_t|)$ — самую «тормозящую» силу конуса.

Красота выпуклой задачи куплена этой ценой, и её надо вернуть. У точек, которые скользят, конус заменяется **цилиндром**: трение
ограничено числом, взятым из прошлого приближения опоры, а не самой опорой. Отрыва тогда нет. Стоящие точки остаются на конусе, и теорема 2
для них в силе. Поэтому в коде два закона: `coneFriction` у стоящих и `cylinderLimit` у скользящих.

**Силы бывают не определены.** Стол на четырёх ножках: сколько веса на каждой? Добавьте паре ножек по диагонали и отнимите у другой пары —
столу всё равно. Теорема 1 обещает единственное **движение** $v$; импульсы $\lambda$ единственны только при данной мягкости $\rho$ и начале
$\lambda_0$. Стоящему столу это безразлично, а скользящему с поворотом — нет, поэтому у скользящей площадки давление нарочно выравнивается.

<details><summary>Проверьте себя: почему нельзя просто взять ρ равным миллиарду и не думать о мягкости?</summary>

Чаша станет ущельем: вдоль одних направлений пологим, поперёк — отвесным. Дно по-прежнему одно, но компьютер с семью знаками в числе его
не нащупает. Как получить жёсткий ответ с умеренным $\rho$ — в следующей главе.

</details>

[3. Где касаются](3-contact.md) · [Оглавление](README.md) · **Дальше:** [5. Как найти силы](5-solvers.md)
