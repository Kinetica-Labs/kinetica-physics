# 9. Повороты и перемещения: группа

[Оглавление](README.md) · назад: [8. Один ответ до бита](8-repeatability.md)

**Вопрос.** Колесо прикручено к машине, машина едет по миру. Где в мире болт на ободе колеса, и как вернуться от мира к
колесу, ничего не потеряв?

**Опирается на:** [шаг поворота](1-motion.md#шаг-поворота). **Пригодится:** всюду, где тело стоит не прямо.

## Простыми словами

**Попробуй.** Встань посреди комнаты. Шагни вперёд, потом повернись направо. Запомни место. Вернись и сделай наоборот: сначала повернись
направо, потом шагни вперёд. Ты оказался в **другом** месте! Порядок важен.

**Попробуй ещё.** Утром надеваешь носки, потом ботинки. Вечером снимаешь сначала ботинки, потом носки. Отменять надо **с конца**.

Почти вся глава — про эти два опыта. Повернуть и сдвинуть тело — это действие. Действия можно делать подряд: повернуть колесо на оси, а потом повезти машину.
Два действия подряд — снова одно действие. Есть действие «ничего не делать». И любое действие можно отменить:
повернуть обратно, отвезти назад.

Набор действий с такими тремя свойствами математики называют **группой**. Это не просто красивое слово: если код
устроен как группа, его части складываются без клея, а у каждой операции есть закон, который можно проверить машиной.

С книгой порядок важен так же, как с шагом: повернуть вокруг одной оси, потом вокруг другой — не то же, что наоборот.

```mermaid
flowchart LR
    S["форма в осях детали"] -- "placement" --> B["деталь в осях тела"]
    B -- "pose()" --> W["мир"]
    W -. "inverse()" .-> B
    S == "pose() * placement" ==> W
```

Стрелки — перемещения. Пройти две стрелки подряд — то же, что пройти жирную стрелку, их произведение. Пунктир — обратное:
из мира обратно в тело.

## Игрушечный случай

Квадрат лежит в начале координат. Повернём его на 90° вокруг вертикали, а затем сдвинем на 1 м вдоль $x$. Угол квадрата,
который был в точке $(1, 0, 0)$, после поворота окажется в $(0, 0, -1)$, после сдвига — в $(1, 0, -1)$.

Теперь наоборот: сначала сдвиг, потом поворот вокруг начала координат. Тот же угол уйдёт в $(2, 0, 0)$, затем в
$(0, 0, -2)$. Ответы разные — поэтому в коде порядок записан раз и навсегда: в `parent * local` сначала действует
`local`, потом `parent`, как в математике, где $f \circ g$ значит «сначала $g$».

## Теорема

**По-простому.** Поворот движок хранит четырьмя числами. Их придумал Гамильтон в 1843 году и назвал кватернионом. Почему не тремя углами? С
тремя углами есть положения, где две оси совпадают и одна свобода пропадает. С четырьмя числами такого не бывает, и складывать
повороты друг за другом — это просто умножать. Дальше — что именно умножать.

> **Как это было.** Уильям Гамильтон много лет искал, как перемножать тройки чисел. По утрам дети спрашивали его: «Папа, ты уже умеешь
> умножать тройки?» — и он грустно качал головой: только складывать и вычитать. 16 октября 1843 года он шёл с женой вдоль канала в Дублине и
> вдруг понял: чисел нужно не три, а четыре! Он не удержался и вырезал формулу прямо на камне моста. Сейчас там висит памятная доска. А
> правило сложения поворотов ещё в 1840 году, за три года до моста, нашёл Олинд Родриг, математик, который зарабатывал на жизнь банкиром.
>
> Откуда известно: [Гамильтон](https://mathshistory.st-andrews.ac.uk/Biographies/Hamilton/), [мост](https://en.wikipedia.org/wiki/Broom_Bridge), [Родриг](https://mathshistory.st-andrews.ac.uk/Biographies/Rodrigues/).

**Повороты.** Ориентация — единичный кватернион $q$, $|q| = 1$. Точка поворачивается как $v' = q\,v\,q^{*}$.

```math
(a\,b)\,v\,(a\,b)^{*} = a\,(b\,v\,b^{*})\,a^{*}, \qquad q\,q^{*} = |q|^2 = 1 .
```

Первое равенство говорит: произведение кватернионов — это повороты подряд, сначала $b$, потом $a$. Второе: для
единичного кватерниона обратный равен сопряжённому, $q^{-1} = q^{*}$. Тождество — $1 = (1, 0, 0, 0)$. Умножение
кватернионов ассоциативно, значит, единичные кватернионы образуют группу.

**Перемещения.** Перемещение — пара (положение $p$, поворот $q$): точка $x$ переходит в $p + q\,x\,q^{*}$. Подставив
одно перемещение в другое, получаем произведение и обратный элемент:

```math
(p_1, q_1)\,(p_2, q_2) = \bigl(p_1 + q_1 p_2 q_1^{*},\; q_1 q_2\bigr), \qquad
(p, q)^{-1} = \bigl(-\,q^{*} p\, q,\; q^{*}\bigr).
```

<details><summary>Доказательство, что обратное верно</summary>

$(p, q)\,(p, q)^{-1} = \bigl(p + q(-q^{*} p q) q^{*},\; q q^{*}\bigr) = (p - p,\; 1)$ — тождество.
Ассоциативность: оба порядка скобок дают $p_1 + R_1 p_2 + R_1 R_2 p_3$, где $R_i$ — поворот $q_i$. ∎

</details>

Сравни с носками и ботинками: чтобы отменить «повернул, потом сдвинул», надо сначала сдвинуть назад, а потом повернуть назад.

Это группа перемещений твёрдого тела, $SE(3)$. В вещественных числах законы точны. В машине каждое умножение
округляется, поэтому закон выполняется с точностью до нескольких округлений — и это проверяется.

## Как мы это проверяем

Закон «сделал и отменил — всё как было» легко проверить: сделать, отменить и посмотреть. Компьютеру не лень повторить это сто тысяч раз.

Сто тысяч случайных поворотов и перемещений на расстояниях до 100 м. Допуски записаны **до** первого прогона:
$10^{-14}$ для поворотов, $10^{-12}$ м для перемещений, $10^{-12}$ рад для вектора поворота. Тождество проверяется
**точно**, до бита: умножение на $(1, 0, 0, 0)$ не делает ни одного округления.

![Ошибки законов группы на 100 000 входах](figures/group-laws.svg)

Наибольшие ошибки: поворот с обратным — $6.7\cdot10^{-16}$, ассоциативность — $4.4\cdot10^{-16}$, вектор поворота
назад — $1.0\cdot10^{-15}$ рад, перемещение с обратным — $2.4\cdot10^{-13}$ м. Последнее — на расстоянии до 100 м,
то есть два-три округления последнего знака. До допуска везде больше порядка.

<details><summary>Код: проверка законов на случайных входах</summary>

<!-- код: tests/PropertyTests.cpp | GroupTallies groupProperty( -->

[`tests/PropertyTests.cpp`](../tests/PropertyTests.cpp)

```cpp
GroupTallies groupProperty(std::uint64_t seed, int cases) {
    Random random{seed};
    GroupTallies tallies;
    for (int c = 0; c < cases; ++c) {
        const Quaternion a = randomTurn(random), b = randomTurn(random), q = randomTurn(random);
        const Transform first{random.vector(100), a}, second{random.vector(100), b}, third{random.vector(100), q};
        const bool keeps = Quaternion::identity() * a == a && a * Quaternion::identity() == a &&
                           Transform::identity() * first == first && first * Transform::identity() == first;
        tallies.identity.add(keeps ? 0 : 1, 0);
        tallies.inverse.add(std::fmax(turnGap(a * a.inverse(), Quaternion::identity()),
                                      turnGap(a.inverse() * a, Quaternion::identity())),
                            1e-14);
        tallies.associative.add(turnGap((a * b) * q, a * (b * q)), 1e-14);
        tallies.transformInverse.add(std::fmax(placeGap(first * first.inverse(), Transform::identity()),
                                               placeGap(first.inverse() * first, Transform::identity())),
                                     1e-12);
        tallies.transformAssociative.add(placeGap((first * second) * third, first * (second * third)), 1e-12);
        const Vector3 point = random.vector(100);
        tallies.transformPoint.add(double(((first * second).point(point) - first.point(second.point(point))).length()),
                                   1e-12);
        // Угол до π − 1 мрад; каждый десятый — меньше 1e-4 рад, где экспонента берётся из ряда.
        const Vector3 axis = random.vector(1);
        const double angle = c % 10 == 0 ? random.between(0, 1e-4) : random.between(0, 3.14059);
        const Vector3 theta = axis.length() > 1e-3 ? Real(angle / double(axis.length())) * axis : Vector3{};
        tallies.rotationVector.add(double((rotationVector(Quaternion::fromRotationVector(theta)) - theta).length()),
                                   1e-12);
    }
    return tallies;
}
```

<!-- конец кода -->

</details>

## Код

Поворот, который ничего не поворачивает, и обратный поворот:

<details><summary>Код: тождество и обратный поворот</summary>

<!-- код: src/math/Quaternion.hpp | static constexpr Quaternion identity() -->

[`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp)

```cpp
// Поворот, который ничего не поворачивает.
static constexpr Quaternion identity() { return {}; }
```

<!-- конец кода -->

<!-- код: src/math/Quaternion.hpp | Quaternion inverse() const -->

[`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp)

```cpp
// Обратный поворот: q * q.inverse() = identity(). Предусловие — кватернион единичный, как у всякой
// ориентации; тогда обратный равен сопряжённому.
Quaternion inverse() const { return conjugate(); }
```

<!-- конец кода -->

</details>

Произведение Гамильтона — формула $a\,b$ из теоремы, расписанная по четырём числам:

<details><summary>Код: повороты подряд</summary>

<!-- код: src/math/Quaternion.hpp | inline Quaternion operator*(Quaternion a, Quaternion b) -->

[`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp)

```cpp
// Произведение Гамильтона: поворот b, затем a.
inline Quaternion operator*(Quaternion a, Quaternion b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
```

<!-- конец кода -->

</details>

Перемещения: произведение и обратное — ровно формулы теоремы.

<details><summary>Код: перемещения подряд и обратное перемещение</summary>

<!-- код: src/math/Transform.hpp | inline Transform operator*(const Transform& parent -->

[`src/math/Transform.hpp`](../src/math/Transform.hpp)

```cpp
// Составление перемещений: сначала local, потом parent.
inline Transform operator*(const Transform& parent, const Transform& local) {
    return {parent.position + parent.orientation.rotate(local.position), parent.orientation * local.orientation};
}
```

<!-- конец кода -->

<!-- код: src/math/Transform.hpp | Transform inverse() const -->

[`src/math/Transform.hpp`](../src/math/Transform.hpp)

```cpp
// Обратное перемещение: переводит мир в оси тела, (*this) * inverse() = identity() с точностью округления.
Transform inverse() const { return {orientation.rotateInverse(-position), orientation.inverse()}; }
```

<!-- конец кода -->

</details>

И то, ради чего всё затевалось: где в мире форма тела. Раньше эта строка была расписана руками в двух местах; теперь
это одно произведение, и ответ движка от этого не изменился ни на бит.

<details><summary>Код: поза формы — поза тела, умноженная на позу формы в теле</summary>

<!-- код: src/body/Body.hpp | Transform shapePose() const -->

[`src/body/Body.hpp`](../src/body/Body.hpp)

```cpp
Transform shapePose() const {
    return placed ? pose() * placement : pose();
}
```

<!-- конец кода -->

</details>

Поворот на вектор $\theta$ и обратно — экспонента и логарифм группы. Они переводят угловую скорость в поворот за шаг
(глава [1](1-motion.md)):

<details><summary>Код: экспонента и логарифм</summary>

<!-- код: src/math/Quaternion.hpp | static Quaternion fromRotationVector -->

[`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp)

```cpp
// Поворот на вектор θ: вокруг оси θ / |θ| на угол |θ| — экспонента. Кватернион равен
// (cos |θ|/2, θ · sin(|θ|/2) / |θ|). При малом угле множитель при θ — это 0/0; там он берётся из
// ряда sin(a/2) / a = 1/2 − a²/48 + …, следующий член которого меньше точности числа.
// Тело, которое вращается с постоянной угловой скоростью ω, за время t поворачивается ровно на ω t.
static Quaternion fromRotationVector(Vector3 theta) {
    const Real angle = theta.length();
    const SinCos half = sinCos(angle / 2);
    constexpr Real kSmallAngle = Real(1e-4); // рад: при меньшем берётся ряд
    const Real scale = angle < kSmallAngle ? Real(0.5) - angle * angle / 48 : half.sin / angle;
    return {half.cos, scale * theta.x, scale * theta.y, scale * theta.z};
}
```

<!-- конец кода -->

<!-- код: src/math/Quaternion.hpp | inline Vector3 rotationVector(Quaternion q) -->

[`src/math/Quaternion.hpp`](../src/math/Quaternion.hpp)

```cpp
// Вектор поворота q, рад, длиной не больше π: обратное к fromRotationVector.
inline Vector3 rotationVector(Quaternion q) {
    const Real sign = q.w < 0 ? Real(-1) : Real(1);
    const Vector3 u = sign * Vector3{q.x, q.y, q.z};
    const Real sine = u.length();
    return (sine > 0 ? 2 * atan2(sine, sign * q.w) / sine : Real(2)) * u;
}
```

<!-- конец кода -->

</details>

## Где это ломается

- **Кватернион перестал быть единичным.** Тогда $q\,q^{*} = |q|^2 \ne 1$, и `inverse()` врёт. После каждого шага
  поворот нормируется (`unit()`), поэтому длина держится у единицы с точностью округления.
- **$q$ и $-q$ — один и тот же поворот**, но разные четыре числа. Оператор `==` сравнивает числа, а не повороты: для
  «тот же ли поворот» нужно сравнивать с обоими знаками, как в проверке `fromAxes`.
- **Далеко от начала координат.** Связь двух тел в 10 км от нуля можно было бы считать как `a.inverse() * b`, но тогда
  большие положения сначала поворачиваются, а потом вычитаются, и последние знаки теряются. Поэтому для пары тел есть
  `relative`: он сначала вычитает близкие большие числа (это точно), а потом поворачивает малую разность.
- **Порядок.** `a * b` и `b * a` — разные перемещения. Перепутать порядок — самая частая ошибка с поворотами в любом
  движке.

<details><summary>Код: относительное положение, точное вдали от нуля</summary>

<!-- код: src/math/Transform.hpp | Transform relative(const Transform& other) const -->

[`src/math/Transform.hpp`](../src/math/Transform.hpp)

```cpp
// Преобразование `other` в осях этого. Положения вычитаются до поворота: разность близких
// больших чисел точна, поэтому геометрия пары тел не теряет точность вдали от начала координат.
Transform relative(const Transform& other) const {
    return {localDirection(other.position - position), orientation.conjugate() * other.orientation};
}
```

<!-- конец кода -->

</details>

<details><summary>Проверьте себя: почему тождество проверяется точно, а обратный — с допуском?</summary>

Умножение на $(1, 0, 0, 0)$ складывает число с нулями и умножает на единицу — в IEEE 754 это точные действия, без
округления. А $q\,q^{*}$ складывает квадраты четырёх чисел: $w^2 + x^2 + y^2 + z^2$ округляется, и единица выходит с
ошибкой в последнем знаке.

</details>

[Оглавление](README.md) · назад: [8. Один ответ до бита](8-repeatability.md)
