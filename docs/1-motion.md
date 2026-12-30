# 1. Тело и движение

[0. Ньютон и Эйлер с нуля](0-newton-and-euler.md) · [Оглавление](README.md) · дальше: [2. Кто рядом](2-neighbours.md)

**Вопрос.** Книгу подбросили и закрутили. Где она будет через секунду и как повёрнута?

**Опирается на:** [законы Ньютона](0-newton-and-euler.md#три-закона-ньютона) и [способы Эйлера](0-newton-and-euler.md#компьютер-рисует-мультик). **Пригодится:** в [сочленениях](6-joints.md) и [поворотах](9-rotations.md).

## Простыми словами

**Попробуй.** Стяни книгу резинкой, чтобы не раскрывалась. Подбрось её, закрутив как руль, — летит ровно. Закрути вдоль корешка —
опять ровно. А теперь закрути так, чтобы обложка переворачивалась от тебя, — и книга сама кувыркнётся вбок! Как ни старайся.

Центр книги при этом летит просто: по дуге, как мяч из [нулевой главы](0-newton-and-euler.md#компьютер-рисует-мультик). Хитрое тут
только вращение.

Секрет в том, **что именно** не меняется. Не меняется не скорость вращения, а «запас вращения» — момент импульса. Книга
поворачивается к нему то узкой, то широкой стороной, и от одного и того же запаса крутится то быстрее, то медленнее.

![Угловая скорость подброшенной книги и ошибка трёх способов счёта](figures/tumbling.svg)

Слева — как быстро книга крутится вокруг каждой из трёх своих осей. Синяя линия долго стоит на месте и вдруг падает вниз: книга сама
перевернулась. Правый рисунок понадобится в конце главы.

> **Как это было.** В 1985 году космонавт Владимир Джанибеков увидел в невесомости тот же кувырок: вращающееся тело летело ровно и вдруг
> само перевернулось, потом ещё раз и ещё. Выглядит как чудо, но объяснение ждало полтора века: Луи Пуансо описал это в 1834 году. А
> уравнения вращения, из которых всё следует, вывел Леонард Эйлер. К старости он ослеп, но держал вычисления в памяти, и почти половину
> своих работ сделал уже после возвращения в Петербург, где потерял зрение.
>
> Откуда известно: [кувырок и Пуансо](https://en.wikipedia.org/wiki/Tennis_racket_theorem), [Эйлер](https://mathshistory.st-andrews.ac.uk/Biographies/Euler/).

## Что помнит тело

Представь копилку. Пока в неё не кладут и из неё не берут, внутри одно и то же. Импульс — такая же копилка движения: толчок кладёт в
неё или забирает, а без толчков запас не меняется. Поэтому движок помнит именно запас, а скорость каждый раз вычисляет из него.

Точка над буквой значит «на сколько меняется за секунду». Первые две формулы — «сила меняет запас», две последние — «скорость из запаса»:

```math
\dot p = F, \qquad \dot L = \tau, \qquad v = \frac{p}{m}, \qquad \omega = I^{-1} L .
```

Без сил $p$ и $L$ остаются прежними до последнего бита: их просто никто не трогает. Если бы хранилась $\omega$, её пришлось бы каждый
шаг пересчитывать, и каждый пересчёт немного ошибался бы.

<details><summary>Код: скорости следуют из импульсов</summary>

[`src/body/MotionState.hpp`](../src/body/MotionState.hpp)

```cpp
Vector3 linearVelocity() const { return hasInfiniteMass() ? drivenVelocity : mass.inverseMass * linearMomentum; }
Vector3 angularVelocity() const { return hasInfiniteMass() ? drivenSpin : inverseInertiaTimes(angularMomentum); }

// I⁻¹ v в осях мира. В осях тела тензор инерции диагонален, поэтому вектор переходит туда и обратно.
Vector3 inverseInertiaTimes(Vector3 v) const {
    return orientation.rotate(mass.inverseInertia.scaled(orientation.rotateInverse(v)));
}

// Угловое ускорение без внешних моментов: α = I⁻¹ (L × ω). У тела с неравными главными моментами угловая скорость
// меняется и сама по себе; так кувыркается подброшенная книга.
Vector3 freeAngularAcceleration() const {
    return hasInfiniteMass() ? Vector3{} : inverseInertiaTimes(angularMomentum.cross(angularVelocity()));
}
```

</details>

Буква $I$ говорит, насколько тяжело раскрутить тело вокруг каждой оси; подробно о ней — в следующем разделе. В осях мира он меняется с каждым поворотом, а в осях самого
тела постоянен, и оси можно выбрать так, что он станет диагональным — тремя числами. Отсюда приём `inverseInertiaTimes`: перейти в оси
тела, поделить на три числа, вернуться.

**Попробуй.** Толкни коробку пальцем в середину — она поедет прямо. Толкни в угол — поедет и повернётся.

Один и тот же толчок $J$ кладёт запас сразу в две копилки: движения и вращения. Чем дальше от середины толкнули (это плечо $r$), тем
больше достанется вращению:

```math
v_{\text{точки}} = v + \omega \times r, \qquad p \leftarrow p + J, \qquad L \leftarrow L + r \times J .
```

<details><summary>Код: скорость точки и толчок</summary>

[`src/body/Body.hpp`](../src/body/Body.hpp)

```cpp
// Скорость точки тела: v + ω × r.
inline Vector3 pointVelocity(const Body& body, Vector3 point) {
    return body.linearVelocity() + body.angularVelocity().cross(point - body.position);
}
```

</details>
<details><summary>Код: толчок в точке мира</summary>

[`src/body/Body.hpp`](../src/body/Body.hpp)

```cpp
// Толчок J в точке мира: p += J, L += r × J.
inline void applyImpulse(Body& body, Vector3 impulse, Vector3 point) {
    if (body.hasInfiniteMass()) return;
    body.linearMomentum += impulse;
    body.angularMomentum += (point - body.position).cross(impulse);
}
```

</details>

## Тензор без страха

**Попробуй.** Покрути карандаш между пальцами, как палочку для добывания огня. Легко! А теперь возьми его за середину и помахай
концами туда-сюда. Труднее, хотя карандаш тот же.

Сдвинуть тело одинаково трудно в любую сторону, поэтому масса — одно число. А раскрутить вокруг разных осей трудно по-разному, и одного
числа мало. Нужна таблица $3 \times 3$. Её и называют страшным словом «тензор инерции».

Соберём её из точек. Точка массы $m$ с плечом $r$ при вращении $\omega$ едет со скоростью $\omega \times r$, и её запас вращения

```math
L = r \times (m\, \omega \times r) = m\,\bigl(|r|^2 \omega - r\,(r \cdot \omega)\bigr) = I \omega, \qquad
I = m\,\bigl(|r|^2 E - r \otimes r\bigr) .
```

Здесь $r \otimes r$ — **тензорное произведение**: таблица, где в строке $i$ и столбце $j$ стоит $r_i r_j$. Его пишут и как $r r^T$.

**Запись Эйнштейна** — та же формула без знаков суммы. Договор один: если буква в произведении встретилась дважды, по ней складывают
от 1 до 3. Знак $\delta_{ij}$ — единица при $i = j$ и ноль иначе.

```math
L_i = I_{ij}\,\omega_j, \qquad I_{ij} = m\,(r_k r_k\,\delta_{ij} - r_i r_j) .
```

В коде договор превращается в цикл: повторённая буква — это `for`.

**Посчитаем руками.** Масса 1 кг в точке $r = (1, 1, 0)$. Тогда $|r|^2 = 2$, и

```math
I = \begin{pmatrix} 1 & -1 & 0 \\ -1 & 1 & 0 \\ 0 & 0 & 2 \end{pmatrix}, \qquad
\omega = \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} \;\Rightarrow\; L = \begin{pmatrix} 1 \\ -1 \\ 0 \end{pmatrix} .
```

Крутим вокруг оси $x$, а запас вращения смотрит вбок! Числом такое не описать. Из этого несовпадения $L$ и $\omega$ и растёт кувыркание книги.

<details><summary>Код: тензор инерции любого выпуклого тела</summary>

Тело режется на тетраэдры, и суммы $x_i x_j$ по каждому известны точно. Два вложенных цикла — это и есть $r_i r_j$.

[`src/body/MassFrame.cpp`](../src/body/MassFrame.cpp)

```cpp
for (Vector3 p : {a, b, c, a + b + c}) {
    const Real x[3] = {p.x, p.y, p.z};
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column) second[row][column] += v / 20 * x[row] * x[column];
}

Real inertia[3][3];
for (int row = 0; row < 3; ++row)
    for (int column = 0; column < 3; ++column)
        inertia[row][column] = (row == column ? trace : Real(0)) - second[row][column];
return PrincipalAxes::of(inertia);
```

</details>
<details><summary>А нужна ли ортогонализация Грама — Шмидта?</summary>

Она выпрямляет векторы: из каждого следующего вычитает его части вдоль предыдущих, и остаются взаимно перпендикулярные. Если
хранить поворот матрицей, её приходится так чинить: от округления столбцы перестают быть перпендикулярными. У нас поворот —
кватернион. Чинить в нём нечего, кроме длины, поэтому хватает одного деления ([глава 9](9-rotations.md)).

Но в одном месте Грам и Шмидт у нас работают. Точный шаг ищет трение кругами и угадывает следующий круг по нескольким прошлым. Их
изменения делаются перпендикулярными, и тогда вес каждого находится отдельно, без системы уравнений.

[`src/math/AndersonMixing.cpp`](../src/math/AndersonMixing.cpp)

```cpp
for (const Change& newer : basis) {
    const Real along = dot(newer.residual, change.residual);
    subtract(change.residual, along, newer.residual);
    subtract(change.image, along, newer.image);
}
```

</details>

<details><summary>Векторное произведение: почему не матрицей и что будет, если векторы параллельны?</summary>

Умножение $r \times v$ можно записать кососимметричной матрицей:

```math
r \times v = [r]_\times v, \qquad
[r]_\times = \begin{pmatrix} 0 & -r_z & r_y \\ r_z & 0 & -r_x \\ -r_y & r_x & 0 \end{pmatrix} .
```

Ответ тот же. Но в таблице девять чисел, три из них нули, а остальные — те же три числа дважды. Прямая формула обходится шестью
умножениями вместо девяти. Матрица удобна на бумаге, когда надо вынести $v$ за скобку: $I = -m\,[r]_\times [r]_\times$. В коде выгоднее
прямая формула.

У параллельных векторов $r \times v = 0$: ноль, а не бесконечность. Беда приходит на шаг позже, когда этот ноль делят на его длину, чтобы
получить направление. Поэтому перед делением стоит проверка. У двух почти параллельных рёбер общей нормали нет, и такая пара просто
пропускается:

[`src/collision/narrowphase/Sat.cpp`](../src/collision/narrowphase/Sat.cpp)

```cpp
const Vector3 across = alongA.cross(alongB);
const Real length = across.length();
if (length <= kParallel * alongA.length() * alongB.length()) return std::nullopt;
```

Крестовине (`addCardan`) нужны две разные оси. Если они параллельны, движок сразу отвечает понятной ошибкой:

[`src/joints/CardanJoint.cpp`](../src/joints/CardanJoint.cpp)

```cpp
if (!(across.length() > sqrt(kEpsilon) * crossAxis.length()))
    throw std::invalid_argument("cardan: two finite nonzero axes that are not parallel required");
```

</details>

## Игрушечный случай: почему книга переворачивается

У книги три оси: лёгкая, средняя и тяжёлая. Поставь карандаш на острый кончик — он упадёт от малейшего дуновения. А карандаш, висящий на
нитке, только покачается. Вращение вокруг **средней** оси похоже на карандаш на кончике: малая неровность сама себя раздувает.
Вокруг двух других — на карандаш на нитке.

Теперь то же формулами. Пусть три момента инерции различны, $I_1 < I_2 < I_3$, и книга крутится почти точно вокруг **средней** оси: $\omega \approx (0, \Omega, 0)$.
В осях тела закон $\dot L = 0$ превращается в уравнения Эйлера; для двух малых составляющих они такие:

```math
I_1 \dot\omega_1 = (I_2 - I_3)\,\Omega\,\omega_3, \qquad I_3 \dot\omega_3 = (I_1 - I_2)\,\Omega\,\omega_1 .
```

Продифференцируем первое и подставим второе:

```math
\ddot\omega_1 = \Omega^2\,\frac{(I_3 - I_2)(I_2 - I_1)}{I_1 I_3}\;\omega_1 .
```

Коэффициент положителен, значит малая ошибка растёт как экспонента — книга обязана кувыркнуться. Для крайней оси одна из скобок сменит
знак, коэффициент станет отрицательным, и вместо роста получатся малые колебания. Поэтому вокруг длинной и короткой осей книга
крутится спокойно, а вокруг средней — никогда.

Мораль для программы: здесь и малая ошибка счёта растёт сама. Нужен способ, который ошибается очень мало.

## Шаг поворота

**Попробуй.** Нарисуй на полу мелом дугу. Встань в начало, посмотри, куда она идёт, закрой глаза и пройди пять шагов прямо. Ты сойдёшь с
дуги. А если идти туда, куда дуга смотрит **в середине**, придёшь почти точно в конец.

Компьютер делает то же. За шаг $h$ тело повернётся на вектор $\theta$: направление — ось, длина — угол. Способ Эйлера берёт скорость
вращения $\omega$ в начале шага и промахивается, потому что к концу она уже другая.

Честнее взять $\omega$ **посередине** пути. К середине тело повернулось на $\theta/2$, и в его осях момент импульса виден как
$e^{-\theta/2} L$. Отсюда уравнение, в котором неизвестная стоит с обеих сторон:

```math
\theta = h\, I^{-1} e^{-\theta/2} L .
```

Его решает метод Ньютона за четыре шага.

<details><summary>Код: поворот по середине пути</summary>

[`src/dynamics/Integrator.cpp`](../src/dynamics/Integrator.cpp)

```cpp
Vector3 midpointTurn(Vector3 momentum, Vector3 inverseInertia, Real step) {
    constexpr int kIterations = 4;
    Vector3 turn = step * inverseInertia.scaled(momentum);

    for (int iteration = 0; iteration < kIterations; ++iteration) {
        const Vector3 half = Real(-0.5) * turn;
        const Vector3 middle = Quaternion::fromRotationVector(half).rotate(momentum);
        const Vector3 residual = turn - step * inverseInertia.scaled(middle);

        const auto derivativeAlong = [&](Vector3 axis) {
            return axis + (step / 2) * inverseInertia.scaled(rotationChange(half, axis).cross(middle));
        };
        turn -= solveColumns(derivativeAlong({1, 0, 0}), derivativeAlong({0, 1, 0}), derivativeAlong({0, 0, 1}),
                             residual);
    }
    return turn;
}
```

</details>

У «середины» есть красивое свойство — **симметрия**: шаг вперёд, а потом шаг назад вернут тело в точности туда, где оно было.
Замените $h$ на $-h$, а начало на конец — уравнение останется тем же.

## Теорема: из трёх шагов получается один очень точный

**По-простому.** Нужно пройти ровно один шаг. Шагнём на 1,35 вперёд, потом на 1,70 **назад**, потом снова на 1,35 вперёд. Вместе вышел
один шаг: $1{,}35 - 1{,}70 + 1{,}35 = 1$. Зачем такие танцы? Каждый шаг немного врёт, но шаг назад врёт в обратную сторону, и ошибки почти
съедают друг друга.

**Теорема** (Yoshida, 1990). Пусть $\Phi_h$ — симметричный способ второго порядка. Положим

```math
\gamma = \frac{1}{2 - \sqrt[3]{2}} \approx 1{,}3512 .
```

Тогда три шага подряд $\Phi_{\gamma h}$, $\Phi_{(1 - 2\gamma) h}$, $\Phi_{\gamma h}$ дают способ четвёртого порядка.

<details><summary>Доказательство</summary>

Запишем шаг как точное движение вдоль чуть изменённого уравнения: $\Phi_h = \exp(hA + h^3 B + h^5 C + \dots)$.
Чётных степеней в показателе нет: симметрия $\Phi_{-h} = \Phi_h^{-1}$ означает, что показатель нечётен по $h$.

Перемножим три шага с множителями $\gamma_1, \gamma_2, \gamma_3$. Первые степени сложатся. В третьей степени стоит сумма
$\gamma_1^3 + \gamma_2^3 + \gamma_3^3$ при $B$; кроме неё могли бы появиться коммутаторы, но $A$ с собой коммутирует, а $[A, B]$ имеет
уже четвёртую степень и из симметричного произведения выпадает. Остаются два условия:

```math
2\gamma + \gamma_2 = 1, \qquad 2\gamma^3 + \gamma_2^3 = 0 .
```

Из второго $\gamma_2 = -\sqrt[3]{2} \gamma$, из первого $\gamma = 1/(2 - \sqrt[3]{2})$. Первый оставшийся член — пятой степени за шаг, то
есть ошибка четвёртого порядка за всё время. ∎

</details>

Средний множитель отрицателен: $1 - 2\gamma \approx -1{,}70$. Второй шаг идёт **назад во времени** — и своей ошибкой гасит ошибку двух
других. Справа на рисунке видно, чем это кончается: при шаге вдвое короче ошибка падает в 2, 4 и 16 раз (измерено: 1,99; 4,00; 16,0).

<details><summary>Код: три середины, средняя — назад</summary>

[`src/dynamics/Integrator.cpp`](../src/dynamics/Integrator.cpp)

```cpp
void rotateFreely(Body& body, Real time) {
    constexpr Real kOuter = Real(1.3512071919596578); // 1 / (2 − ∛2)
    for (const Real weight : {kOuter, 1 - 2 * kOuter, kOuter}) {
        const Vector3 momentum = body.orientation.rotateInverse(body.angularMomentum);
        const Vector3 turn = midpointTurn(momentum, body.mass.inverseInertia, weight * time);
        body.orientation = (body.orientation * Quaternion::fromRotationVector(turn)).unit();
    }
}
```

</details>

**Следствие для энергии.** Симметричный способ не отличает «вперёд» от «назад», поэтому у него нет причины всё время терять или всё
время копить. За 100 с при шаге 1/60 с энергия книги отклонялась не больше чем на 5·10⁻⁶ своей величины, а у способа Эйлера выросла
в 2,2 раза.

## Два движения в одном движке

Выше описан **точный шаг**: медленный и очень аккуратный. Для игры он дорог. **Основной шаг** делает проще: делит кадр на восемь частей и
в каждой чуть-чуть подправляет поворот. Поворот хранится четырьмя числами, это **кватернион** $q$ ([глава 9](9-rotations.md)). К нему
прибавляется $\tfrac12 h \omega q$, и длина снова делается равной единице.

<details><summary>Код: дешёвый поворот основного шага, для одного и для восьми тел</summary>

[`src/body/PoseIntegration.hpp`](../src/body/PoseIntegration.hpp)

```cpp
template<class T> inline bool advancePose(LaneBodyState<T>& state, float h, float maxSpin) {
    const bool linearCapped = capSpeed(state.linearVelocity, kMaxLinearSpeed);
    const bool angularCapped = capSpeed(state.angularVelocity, maxSpin);
    state.deltaPosition = state.deltaPosition + splat<T>(h) * state.linearVelocity;
    const auto rotationChange = product<T>({splat<T>(0.5f * h) * state.angularVelocity, T{}}, state.deltaRotation);
    state.deltaRotation = normalized<T>({state.deltaRotation.vectorPart + rotationChange.vectorPart,
                                         state.deltaRotation.scalarPart + rotationChange.scalarPart});
    return linearCapped || angularCapped;
}
```

</details>

Откуда формула? Кватернион поворота на угол $\alpha$ вокруг оси $e$ равен $(\cos\frac{\alpha}{2}, e \sin\frac{\alpha}{2})$. За малое
время $h$ угол равен $|\omega| h$, косинус почти 1, синус почти равен углу. Поворот тела на такую малость — умножение слева на
$(1, \tfrac12 h \omega)$.

<details><summary>Откуда берутся масса и инерция выпуклого тела</summary>

Тело режут на тетраэдры с общей вершиной в начале координат: каждая треугольная грань $(a, b, c)$ даёт один. У тетраэдра всё известно:

```math
V = \frac{a \cdot (b \times c)}{6}, \qquad \int x\,dV = \frac{V}{4}(a + b + c), \qquad
\int x x^T dV = \frac{V}{20}\left(a a^T + b b^T + c c^T + s s^T\right), \quad s = a + b + c .
```

Знак $V$ сам вычитает лишнее, когда начало координат снаружи. Из второго момента $S$, перенесённого в центр масс, получается тензор
$I = \rho (\mathrm{tr} S \cdot E - S)$, а его собственные векторы — оси тела.

</details>
<details><summary>Код: вклад одного тетраэдра</summary>

[`src/body/MassFrame.cpp`](../src/body/MassFrame.cpp)

```cpp
void addTetrahedron(Vector3 a, Vector3 b, Vector3 c) {
    const Real v = a.dot(b.cross(c)) / 6;
    volume += v;
    moment += (v / 4) * (a + b + c);
    for (Vector3 p : {a, b, c, a + b + c}) {
        const Real x[3] = {p.x, p.y, p.z};
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column) second[row][column] += v / 20 * x[row] * x[column];
    }
}
```

</details>

## Где это ломается

- **Слишком быстрое вращение.** Уравнение середины решается надёжно, пока поворот за шаг мал. Поэтому быстрый поворот проходится
  частями не больше `kMaxTurn`.
- **Длинный тонкий стержень.** Простая подстановка «ответ в правую часть, и снова» у него расходится: малый наклон меняет угловую
  скорость в сотню раз сильнее себя самого. Поэтому в коде метод Ньютона, а не повторение.
- **Симметрию рушит всё, что решает «на глаз».** Энергия не уплывает, только пока длина шага не зависит от того, куда тело идёт.

<details><summary>Проверьте себя: почему шар никогда не кувыркается так, как книга?</summary>

У шара $I_1 = I_2 = I_3$. Обе скобки в игрушечном случае равны нулю, $\omega$ всегда направлена вдоль $L$ и постоянна. То же у куба:
моменты инерции не видят разницы между кубом и шаром.

</details>

[Оглавление](README.md) · **Дальше:** [2. Кто рядом](2-neighbours.md)
