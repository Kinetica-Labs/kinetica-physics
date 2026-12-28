# 5. Как найти силы

[4. Закон касания](4-contact-law.md) · [Оглавление](README.md) · дальше: [6. Сочленения](6-joints.md)

**Вопрос.** Известно, что ответ — дно чаши. В стопке сотня кубов, на кадр есть миллисекунды. Как спуститься быстро?

**Опирается на:** [чашу из главы 4](4-contact-law.md#главная-теорема-силы--это-дно-чаши). **Пригодится:** тот же метод держит [сочленения](6-joints.md).

## Простыми словами

**Попробуй.** Сыграйте в испорченный телефон: слово идёт по цепочке на ухо. Чем длиннее цепочка, тем дольше ждать. А можно собрать всех
вместе и сказать один раз. Собрать труднее, зато узнают сразу все.

В стопке кубиков так же. Нижний стоит на полу, а верхний об этом «не знает», пока весть не дойдёт до него через всех соседей.

Первый способ — **проходы**: поправь одно касание, потом соседнее, и так по кругу. Второй — **решить всё разом**. В движке есть оба, и глава о
том, когда какой.

![Проходы против точного решения](figures/passes.svg)

## Игрушечный случай: столбик кубов

**Попробуй.** Поставь башню из двух кубиков и из десяти. Какую легче уронить? Высокую. Компьютеру она тоже труднее, и можно точно
посчитать, во сколько раз.

Столбик из $n$ одинаковых кубов падает на пол, скорость у всех одна. Неизвестные — импульсы $\lambda_1, \dots, \lambda_n$ в касаниях, снизу
вверх. Каждое касание просит, чтобы два его куба не сближались. С массой 1 это система $K\lambda = s$, где

```math
K = J M^{-1} J^T = \begin{pmatrix} 1 & -1 & & \\ -1 & 2 & -1 & \\ & -1 & 2 & \ddots \\ & & \ddots & \ddots \end{pmatrix} .
```

Двойка — обратные массы двух кубов у касания, $1 + 1$, минус единица — общий куб с соседним касанием. У нижнего касания подвижный куб один.

Проход (Гаусс — Зейдель) идёт снизу вверх и решает каждую строку точно, считая остальные верными.

**Теорема 1.** На столбике из $n$ кубов каждый проход в пределе умножает ошибку ровно на $\cos^2 \frac{\pi}{2n}$.

<details><summary>Доказательство</summary>

Разделим каждую строку и столбец на корень из диагонали. Получится $E - T$, где у матрицы $T$ на соседних диагоналях стоят
числа $\frac{1}{\sqrt 2}, \frac12, \frac12, \dots$, а остальное — нули.

Найдём собственные числа $T$. Возьмём вектор $x_k = \cos((k-1)\varphi)$ и разделим $x_1$ на $\sqrt 2$. Для средних строк
$\frac12\left(\cos((k-2)\varphi) + \cos(k\varphi)\right) = \cos\varphi \cos((k-1)\varphi)$ — это школьная формула суммы косинусов; первая строка
сходится благодаря корню из двух. Последней строке не хватает соседа, и он обязан быть нулём: $\cos n\varphi = 0$. Отсюда
$\varphi = \frac{\pi}{2n}, \frac{3\pi}{2n}, \dots$ — все $n$ собственных чисел $\cos\varphi$. Наибольшее — $\cos\frac{\pi}{2n}$.

Это скорость метода Якоби, где все поправляются одновременно. У трёхдиагональной матрицы проход по очереди сходится ровно вдвое быстрее по
показателю (Young, 1950). Проверим: собственный вектор прохода ищем как $\beta^k x_k$. Уравнение прохода — «нижний сосед новый, верхний
старый»:

```math
\theta\,\beta^k x_k = \theta\,\beta^{k-1} T_{k,k-1} x_{k-1} + \beta^{k+1} T_{k,k+1} x_{k+1} .
```

При $\beta^2 = \theta$ оба слагаемых справа получают общий множитель $\beta^{k+1}$, скобка сворачивается в $\cos\varphi x_k$, и остаётся
$\theta = \beta\cos\varphi$, то есть $\beta = \cos\varphi$ и $\theta = \cos^2\varphi$. ∎

</details>

**Что это значит.** Башня вдвое выше — работы вчетверо больше. $\cos^2 x \approx 1 - x^2$, поэтому, чтобы ошибка упала в 100 раз, нужно около

```math
\frac{\ln 100}{(\pi/2n)^2} \approx 1{,}87\,n^2 \text{ проходов.}
```

Восьми кубам — 119, четырёмстам — почти триста тысяч. Никакая настройка проходов этого не исправит: в цепочке из $n$ звеньев весть о поле
бродит вверх и вниз, а блуждание на расстояние $n$ занимает порядка $n^2$ шагов. Нужно менять метод, а не коэффициент.

## Проходы: быстро и приближённо

Как разгладить одеяло? Поправил тут, поправил там, прошёлся ещё раз — и ровно. Проходы делают так же: поправили одно касание, потом
соседнее. Большая куча широкая, а не высокая, и строгий ответ в ней не так нужен. Здесь проходы хороши: каждое касание — десяток действий, и восемь
касаний решаются одной командой процессора.

У площадки до четырёх точек, и решать их по очереди нельзя: куб, упавший плашмя, накренился бы, потому что вторая точка видит толчок первой.
Движок берёт для всех точек одно общее направление $d$ и идёт вдоль него ровно до дна. Цель вдоль прямой — парабола, поэтому шаг известен:

```math
t = -\frac{\sum_i d_i s_i}{d^T K d}, \qquad d_i = \max(-m_i s_i,\ -\lambda_i) ,
```

где $s_i$ — скорость точки вдоль нормали (меньше нуля — тела сближаются), а $m_i$ — масса, которую она чувствует. Максимум следит, чтобы пол не начал тянуть.

<details><summary>Код: ответ каждой точки</summary>

[`src/dynamics/sequential_impulse/ContactKernel.hpp`](../src/dynamics/sequential_impulse/ContactKernel.hpp)

```cpp
const ConstraintPoint<T>& point = patch.points[i];
const T spinSpeed = normalCrossSpinB.dot(point.armB) - normalCrossSpinA.dot(point.armA);
const T speed = linearSpeed + spinSpeed + larger(zero, separations[i] * inverseH);
const T change = larger(-point.normalMass * speed, -impulses.normal[i]);
answers[i] = change;
sums.slope += change * speed;
sums.impulses.add(change, point);
sums.heldBefore += impulses.normal[i];
```

</details>
<details><summary>Код: один общий шаг</summary>

[`src/dynamics/sequential_impulse/ContactKernel.hpp`](../src/dynamics/sequential_impulse/ContactKernel.hpp)

```cpp
KP_FORCE_INLINE NormalResult<T> solveNormals(const Patch<T>& patch, ContactImpulses<T>& impulses, LaneBodyState<T>& a,
                                             LaneBodyState<T>& b, const Separations<T>& separations,
                                             const SubstepSettings& step, int count) {
    PointAnswers<T> answers;
    const AnswerSums<T> sums = answerPoints(patch, impulses, a, b, separations, step, count, answers);
    const PushEffect<T> effect = pushEffect(patch, sums.impulses);
    const T zero{};
    T stepSize = -sums.slope * inversePositive(effect.stiffness);
    T lowest{};
    for (int i = 0; i < count; ++i) lowest = smaller(lowest, impulses.normal[i] + stepSize * answers[i]);
    stepSize = select(lowest < zero, smaller(stepSize, splat<T>(1.0f)), stepSize);
    // В Relax касание без импульса не меняется: пачку без импульсов пропускают целиком (Packet::idle).
    if constexpr (relax) stepSize = select(sums.heldBefore > zero, stepSize, zero);

    NormalResult<T> result;
    for (int i = 0; i < count; ++i) {
        impulses.normal[i] = larger(impulses.normal[i] + stepSize * answers[i], zero);
        if constexpr (relax) {
            result.total += impulses.normal[i];
            result.moment += patch.points[i].distanceFromCenter * impulses.normal[i];
        }
    }
    result.change = stepSize * sums.impulses.total;
    a.angularVelocity = a.angularVelocity - stepSize * effect.spinA;
    b.angularVelocity = b.angularVelocity + stepSize * effect.spinB;
    return result;
}
```

</details>

Три приёма делают проходы пригодными:

- **Тёплый старт.** Не решать с нуля, а начать с сил прошлого кадра: так и задачу проще решать, подглядев вчерашний ответ. Мир почти не изменился, и ошибка с самого начала мала. Теорема 1 никуда не делась, но
  множителю остаётся мало работы.
- **Подшаги.** Кадр делится на восемь частей, и в каждой несколько проходов.
- **Страховка энергии.** Касания не могут прибавлять энергию. Если проходы её прибавили, все импульсы острова уменьшаются одной долей.

## Точное решение: круги

Мягкий пол из [прошлой главы](4-contact-law.md) немного прогибается, а нужен твёрдый. Сделать его сразу твёрдым нельзя: считать станет
трудно. Зато можно **подложить**. Прогнулся на миллиметр — подложи столько же и посмотри снова. Осталась сотая доля — подложи ещё. Каждый
такой раз назовём кругом.

Мягкость $\varepsilon$ дала шару остаток скорости $\frac{\varepsilon}{1 + \varepsilon} v_0$.
Жёсткий ответ получается не увеличением жёсткости, а **повторением**: найденный импульс становится началом $\lambda_0$ следующего круга.

**Теорема 2.** Пусть все точки держат. Тогда ошибка импульсов за круг переходит в

```math
\lambda^{(k+1)} - \lambda^{\circ} = (E + \rho K)^{-1} \left(\lambda^{(k)} - \lambda^{\circ}\right) ,
```

то есть вдоль собственного направления $K$ с числом $\kappa$ уменьшается в $1 + \rho\kappa$ раз.

<details><summary>Доказательство</summary>

Точка держит — проекция ничего не меняет: $\lambda^{(k+1)} = \lambda^{(k)} - \rho u$. Скорость точек зависит от импульсов
линейно с матрицей $K$, а при точных импульсах $\lambda^{\circ}$ она нулевая, поэтому $u = K(\lambda^{(k+1)} - \lambda^{\circ})$. Подставляем и
переносим влево. ∎

</details>

При $\varepsilon = 10^{-2}$ ошибка точки за круг падает примерно в сто раз, при $10^{-6}$ — в миллион. А там, где $\kappa = 0$, не меняется
вовсе: это те самые ножки стола, чьи силы движением не определены.

<details><summary>Код: круги, пока ответ не станет законом Кулона</summary>

[`src/dynamics/cone_solver/ConeRounds.cpp`](../src/dynamics/cone_solver/ConeRounds.cpp)

```cpp
// Круги идут, пока ответ не станет законом Кулона или не кончатся шаги. В покое последний круг — жёсткий,
// решённый до малого остатка, и скользящих точек нет.
void ConeRounds::runRounds(Violation off, int maxSteps) {
    for (int round = 1;; ++round) {
        solveRound(off, maxSteps);
        const bool isSoftOrRough = m_system.softness > kRestSoftness ||
                                   m_round.residual() > kStillShare * m_kick.contactSpeed;
        // У привода с тяжёлым грузом на лёгком звене один круг недодаёт силы, хотя остаток мал.
        const bool isEnough = m_isQuiet && m_kick.isCalm && !isSoftOrRough && !m_system.hasMotors;
        if (isEnough || m_round.newtonSteps >= maxSteps) break;
        off = measureViolation();
        if (isConverged(off, round)) break;
    }
}
```

</details>

## Внутри круга: метод Ньютона

**Попробуй.** Закрой глаза и найди пальцем дно миски. Можно сползать понемногу. А можно пощупать, как крута стенка и как она изогнута,
угадать, где дно, и сразу прыгнуть туда. Немного промахнулся — прыгни ещё раз.

Второй способ и есть метод Ньютона: приложить к чаше самую похожую параболу и прыгнуть на её дно.

Наклон чаши мы уже знаем, а её кривизна —

```math
A = M + J^T G J .
```

$G$ — отклик точек: $\rho$ у держащей, 0 у открытой, у скользящей — $\rho$, умноженное на производную проекции. Массы положительны, $G$ не
отрицательна, поэтому $A$ положительно определена: дно у параболы всегда есть, и делить на ноль не придётся. Каждый прыжок — система
$A \Delta v = -\nabla f$.

Пока одни точки держат, а другие открыты, и никто не меняет состояния, чаша и есть парабола, и хватает **одного** прыжка. Вот почему синяя линия на рисунке не зависит от высоты
столбика.

<details><summary>Код: один прыжок Ньютона</summary>

[`src/dynamics/cone_solver/ProximalRound.cpp`](../src/dynamics/cone_solver/ProximalRound.cpp)

```cpp
void ProximalRound::newtonStep() {
    const Real softness = m_system.softness;
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.solveVector[b] = momentum(m_system.bodies[b], m_startVelocity[b] - m_system.velocity[b]);
    m_system.beginAssembly();
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        m_system.addPatch(i, softness);
        const Lanes3 discrepancy = c.projected - c.currentImpulse;
        c.projected = discrepancy +
                      (1 / (softness * c.takenShare) - 1) * projectionDerivativeOf(m_system, i, discrepancy);
        const Lanes3 impulse = c.currentImpulse - c.startImpulse + c.projected;
        if (any((impulse.x != Lanes{}) | (impulse.y != Lanes{}) | (impulse.z != Lanes{})))
            accumulateImpulses(p, impulse, m_system.solveVector.data());
    }
    m_system.factor();
    m_system.solve();
    for (size_t b = 0; b < m_system.bodies.size(); ++b)
        m_system.velocity[b] = m_system.velocity[b] + m_system.solveVector[b];
}
```

</details>

В коде начальные скорости уже содержат импульсы $\lambda_0$, поэтому телам достаётся разность $\lambda - \lambda_0$. Если прыжки не сошлись,
включается запасной путь: шаг в том же направлении, но на длину, при которой цель точно убыла. Для выпуклой чаши он не может промахнуться.

Систему решает разложение **Холецкого**, $A = LL^T$: сначала вниз, потом вверх, как две лесенки. Тело — шесть чисел, поэтому матрица сложена из
блоков $6 \times 6$, и блок не пуст, только если два тела касаются. Почему порядок исключения решает всё, скажет [следующая глава](6-joints.md).

## Три цены за одно и то же

Если в комнате ничего не трогали, убирать её заново незачем. Движок тоже работает ровно столько, сколько изменилось:

```mermaid
flowchart TD
    A["Толчок острова"] --> B{"точки далеко<br/>от края конуса?"}
    B -->|да| C["накат:<br/>прежние силы, точки не смотрим"]
    B -->|нет| D{"состояния точек<br/>те же?"}
    D -->|да| E["подстановка:<br/>готовое разложение"]
    D -->|нет| F["круги:<br/>Ньютон и Холецкий"]
```

И кому какой решатель:

| Остров | Чем решается | Почему |
|---|---|---|
| стоит | ничем | ответ прежний ([глава 8](8-repeatability.md)) |
| до 4096 точек | точно | теорема 1: проходы не справятся со стопкой |
| большая куча | проходы | широкая, приближения хватает |
| высокий столбик внутри кучи | точный блок среди проходов | теорема 1 |
| цепочка сочленений в воздухе | [глава 6](6-joints.md) | там важнее всего энергия |

<details><summary>Мягкая связь: пружина, которая не взрывается</summary>

Проходы исправляют ошибку положения $x$ сочленения пружиной с демпфером: масса $m$, частота $\omega$, затухание $\zeta$. Честная пружина с
большой жёсткостью раскачала бы мир: сила берётся по старому месту, а тело уже далеко. Возьмём силу по **новому** месту:

```math
v' = v - h\left(2\zeta\omega\,v' + \omega^2 (x + h v')\right) .
```

Решим относительно $v'$. С обозначениями $a_1 = 2\zeta + h\omega$, $a_2 = h\omega a_1$, $a_3 = \frac{1}{1 + a_2}$:

```math
v' = a_3 v - a_3 h\omega^2 x , \qquad \lambda = m(v' - v) = -m\,a_2 a_3 \left(v + \frac{\omega}{a_1} x\right) .
```

Знаменатель больше единицы при любых $h$ и $\omega$: как бы жёстко ни натянули пружину, скорость от неё не вырастет без предела. Три числа
кода — $\omega / a_1$, $a_2 a_3$ и $a_3$.

</details>
<details><summary>Код: три числа мягкой связи</summary>

[`src/dynamics/realtime/Softness.hpp`](../src/dynamics/realtime/Softness.hpp)

```cpp
static Softness make(Real hertz, Real damping, Real h) {
    const Real omega = 2 * kPi * hertz;
    const Real a1 = 2 * damping + h * omega;
    const Real a2 = h * omega * a1;
    const Real a3 = 1 / (1 + a2);
    return {omega / a1, a2 * a3, a3};
}
```

</details>

## Где это ломается

- **Теорема 2 — про держащие точки.** Когда точка срывается, матрица меняется, и круг — уже не простое сжатие. Общая сходимость таких кругов
  известна (Rockafellar, 1976), но точной скорости мы не обещаем.
- **Прыжки Ньютона могут зациклиться**, если точки меняют состояние туда и обратно. Поэтому прыжков не больше восьми, а потом — запасной путь.
- **Большие кучи приближённы.** Там тела на миг входят друг в друга; сколько именно, честно записано в [BENCHMARK.md](../BENCHMARK.md).

<details><summary>Проверьте себя: столбик стал вдвое выше. Во сколько раз больше проходов ему нужно?</summary>

В четыре: их число растёт как $n^2$. А точному решению нужно вдвое больше работы на один прыжок, но прыжок по-прежнему один.

</details>

[4. Закон касания](4-contact-law.md) · [Оглавление](README.md) · **Дальше:** [6. Сочленения](6-joints.md)
