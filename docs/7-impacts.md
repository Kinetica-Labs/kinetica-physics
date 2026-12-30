# 7. Удары

[6. Сочленения](6-joints.md) · [Оглавление](README.md) · дальше: [8. Один ответ до бита](8-repeatability.md)

**Вопрос.** Мяч ударился об пол. Удар длится тысячные доли секунды, кадр — шестнадцать. Как не проглядеть его и не соврать?

**Опирается на:** [сохранение импульса](0-newton-and-euler.md#третий-толкнул--толкнули-тебя) и [миг встречи](3-contact.md#когда-они-встретятся).

## Простыми словами

**Попробуй.** Урони мячик и попробуй сфотографировать миг, когда он касается пола. Почти всегда выйдет «ещё летит» или «уже летит обратно».
Компьютер видит мир такими же фотографиями и тоже может прозевать удар.

Удар — это мгновение, когда скорость меняется, а место — нет. Если программа смотрит на мир раз в кадр, мяч для неё то ещё в воздухе, то уже
в полу. Честный способ один: узнать миг удара, долететь до него, поменять скорость и лететь дальше.

![Упругий мяч и ряд шаров](figures/impacts.svg)

Слева мяч, который обязан каждый раз возвращаться на метр. Синий режет кадр в миг удара. Рыжий замечает удар в конце шага, теряет на этом
высоту и за пять секунд опускается до 72 см.

## Закон удара

**Попробуй.** Урони с одной высоты резиновый мячик и комок пластилина. Мячик подскочит, пластилин шлёпнется и останется. Эту разницу
записывают одним числом $e$: 1 — отскочил с той же скоростью, 0 — прилип, а у мячика где-то между.

За нулевое время тяжесть ничего не успевает. Работают только импульсы касания: вдоль нормали — закон Ньютона, поперёк — закон Кулона из
[главы 4](4-contact-law.md).

```math
u_n^{+} = -e\,u_n^{-}, \qquad |\lambda_t| \le \mu \lambda_n .
```

Первая формула: улетел со скоростью в $e$ раз меньше, и в обратную сторону. Куда делась остальная энергия? Ушла в тепло и звук: пластилин
от ударов теплеет. Сколько её ушло, можно посчитать.

**Предложение.** Удар в одной точке без трения отнимает энергию

```math
\Delta E = -\frac{1 - e^2}{2k}\,(u_n^{-})^2, \qquad k = n^T J M^{-1} J^T n .
```

<details><summary>Доказательство</summary>

Импульс $\lambda$ меняет скорость точки на $k\lambda$. Нужно изменить её на $-(1 + e) u_n^{-}$, значит
$\lambda = -(1 + e) u_n^{-}/k$. Работа импульса — он сам, умноженный на среднюю скорость точки до и после:

```math
\Delta E = \lambda\,\frac{u_n^{-} + u_n^{+}}{2} = -\frac{(1 + e)\,u_n^{-}}{k} \cdot \frac{(1 - e)\,u_n^{-}}{2} . \qquad \blacksquare
```

</details>

При $e = 1$ энергия цела, при $e = 0$ потеря наибольшая. Число $1/k$ — масса, которую «чувствует» точка удара: у края длинной доски она меньше,
чем у середины, потому что доска ещё и поворачивается.

<details><summary>Код: одна точка удара: сначала нормаль, потом трение</summary>

[`src/dynamics/impacts/StruckPoint.cpp`](../src/dynamics/impacts/StruckPoint.cpp)

```cpp
void StruckPoint::solve(ImpactBodies& bodies) {
    const Vector3 now = m_axes * velocity(bodies); // м/с
    const Real excess = now.x - m_leaving;         // насколько точка уходит быстрее, чем должна, м/с
    const Real straight = m_impulse.x - excess / m_softness.x;

    Vector3 impulse; // точка, которая отскакивает сама, не толкает
    if (straight > 0) {
        // Боковая скорость, которую гасило бы трение: какой она была бы при новом N и без трения.
        const Vector3 drag = m_softness.scaled(m_impulse) - now + excess * m_coupling;
        impulse = {straight, 0, 0};
        if (m_friction > 0) impulse = rubbingImpulse(straight, drag);
    }
    const Vector3 change = impulse - m_impulse;
    if (change.lengthSquare() == 0) return;
    m_impulse = impulse;
    const Vector3 onB = momentum(change);
    push(bodies[size_t(m_a)], m_armA, -onB);
    push(bodies[size_t(m_b)], m_armB, onB);
}
```

</details>

## Игрушечный случай: ряд шаров

**Попробуй.** Положи на стол пять одинаковых монет в ряд вплотную. Щёлкни по ряду шестой монетой. Отлетит только **последняя**, а остальные
почти не шелохнутся! Удар пробежал сквозь ряд.

Разберёмся сначала с двумя шарами. Один летит, другой стоит. Из сохранения импульса и энергии

```math
v_1 + v_2 = v, \qquad v_1^2 + v_2^2 = v^2
```

следует $v_1 v_2 = 0$: кто-то один стоит. Лететь сквозь соседа нельзя, поэтому шары **меняются скоростями**.

Теперь ряд из пяти. На рисунке справа удар бежит по точкам снизу вверх: каждый шар передаёт скорость соседу и останавливается, последний улетает.
Это маятник Ньютона.

> **Как это было.** Только придумал его не Ньютон. Шары на нитках сталкивал француз Эдм Мариотт: он показал опыт Парижской академии в 1671
> году и через два года напечатал о нём книгу. В 1668 году о столкновениях спросило учёных и Лондонское королевское общество: ответили
> Гюйгенс, Валлис и Рен. Ньютон честно назвал в «Началах» всех четверых. А имя «маятник Ньютона» дал в 1967 году англичанин Саймон Пребл —
> игрушке для письменного стола.
>
> Откуда известно: [маятник Ньютона](https://en.wikipedia.org/wiki/Newton%27s_cradle), [Гюйгенс](https://mathshistory.st-andrews.ac.uk/Biographies/Huygens/).

А если решать все удары **одновременно**, одной системой? Для ряда касающихся шаров уравнений сохранения два, а неизвестных пять: ответов
бесконечно много, и «самый ровный» из них — все шары расползаются понемногу. Настоящий маятник так не делает. Удары — это **последовательность**,
а не система.

## По порядку времени

Представь очередь к врачу: у каждого записано время. Вызывают того, у кого оно самое раннее. С ударами так же: сначала тот, что случится
раньше. После удара двое полетели иначе, и только им надо записаться заново.

Этот способ придумали для молекул (Alder, Wainwright, 1959): держать очередь будущих встреч, брать самую раннюю, менять скорости и
предсказывать новые встречи только тем двоим.

```mermaid
flowchart LR
    A["предсказать встречи<br/>всех пар"] --> B["взять самую раннюю"]
    B --> C{"устарела?"}
    C -->|да| B
    C -->|нет| D["поменять скорости"]
    D --> E["предсказать заново<br/>встречи этих тел"]
    E --> B
```

Встреча устарела, если одного из двоих уже ударил кто-то третий: предсказание делалось для другой скорости.

<details><summary>Код: очередь ударов</summary>

[`src/dynamics/impacts/ImpactSequence.cpp`](../src/dynamics/impacts/ImpactSequence.cpp)

```cpp
const size_t mostStrikes = size_t(frame.step.impactSweeps) * elasticPairs;
for (size_t strikes = 0; strikes < mostStrikes && !m_meetings.empty();) {
    const Meeting meeting = takeEarliest();
    if (meeting.stamp != stampOf(m_pairs[size_t(meeting.pair)])) continue;
    strike(meeting.pair, meeting.time);
    ++strikes;
}
```

</details>
<details><summary>Код: удар и новые предсказания</summary>

[`src/dynamics/impacts/ImpactSequence.cpp`](../src/dynamics/impacts/ImpactSequence.cpp)

```cpp
void ImpactSequence::strike(int pair, Real time) {
    const ImpactSpread impact(m_pairs, pair, time, m_bounceSpeed);
    for (size_t i = 0; i < impact.size(); ++i) {
        if (!impact.isStruck(i)) continue;
        m_pairs.flight(impact.body(i)).resumeAt(time, impact.after(i).velocity, impact.after(i).spin);
        ++m_strikes[size_t(impact.body(i))];
    }
    for (size_t i = 0; i < impact.size(); ++i) {
        if (!impact.isStruck(i)) continue;
        for (const int each : m_pairs.pairsOf(impact.body(i))) predict(each, time);
    }
}
```

</details>

## Приём: удар внутри кадра, которого решатель не заметит

Мяч отскочил от стены и летит к тебе. Если ты не видел стены, то решишь, что он с самого начала летел **из-за стены**, по прямой. Место, из
которого он «будто бы» вылетел, и есть весь приём.

Основной шаг не хочет дробить кадр. Он пользуется тем, что тело после удара летит по прямой, а прямую можно продолжить **назад**.

Пусть в миг $t$ тело было в точке $x(t)$ и получило скорость $v^{+}$. Перенесём его начало:

```math
x_0^{\text{новое}} = x(t) - t\,v^{+} .
```

Тело, вылетевшее из $x_0^{\text{новое}}$ сразу со скоростью $v^{+}$, к мигу $t$ окажется в точке удара, а к концу кадра — ровно там, где
после настоящего удара. Решатель двигает его весь кадр с одной скоростью и ничего не знает.

<details><summary>Код: переписать прошлое</summary>

[`src/body/FreeFlight.hpp`](../src/body/FreeFlight.hpp)

```cpp
// С мига t тело летит с новыми скоростями; поза в этот миг прежняя, если тело не на сочленении.
void resumeAt(Real t, Vector3 newVelocity, Vector3 newSpin) {
    if (isJointed) {
        velocity = newVelocity - t * acceleration;
        spin = newSpin;
        return;
    }
    const Vector3 shiftNow = shiftAt(t);
    const Quaternion turnNow = turnAt(t);
    velocity = newVelocity - t * acceleration;
    spin = newSpin;
    shift = shiftNow - t * velocity - (t * t / 2) * acceleration;
    turn = (Quaternion::fromRotationVector(-t * spin) * turnNow).unit();
}
```

</details>

## Точный шаг: кадр режется в моменты событий

Точный шаг ничего не переписывает. Он останавливается в миг каждого события, разбирается с ним и летит дальше. Медленно, зато по нему
можно проверять быстрый шаг.

```mermaid
flowchart TD
    A["тела касаются: решить удары"] --> B["найти силы опоры и трения<br/>на остаток кадра"]
    B --> C["когда ближайшее событие?<br/>удар или остановка скольжения"]
    C --> D["долететь до него"]
    D --> E{"кадр кончился?"}
    E -->|нет| A
    E -->|да| F["готово"]
```

<details><summary>Код: один отрезок между событиями</summary>

[`src/dynamics/exact/ExactStep.cpp`](../src/dynamics/exact/ExactStep.cpp)

```cpp
Real ExactStep::advance(Real h) {
    std::vector<ContactPair> touching = contacts(0);
    if (OverlapSeparation(m_bodies, m_joints, up()).separate(touching)) touching = contacts(0);
    notify(StepStage::Separation);
    resolveImpacts(touching);
    notify(StepStage::Impact);

    std::vector<ContactPair> pairs = contacts(h);
    findFlying(pairs);
    Real time = h;
    Forces forces = forcesWithin(pairs, time);
    Cut cut = Cut::None;
    limitTurn(pairs, time, forces, cut);
    ContactSolver::SlidingStop stopped;
    cutAtEvents(pairs, h, time, forces, cut, stopped);
    // после событий: дальше них GJK видит ребро, до которого тела не долетят
    if (time > 0 && forces.moving && m_joints.empty()) {
        const Real found = time;
        const bool changed = fitGaps(pairs, time, forces);
        if (time < found) cut = Cut::Turn;
        if (changed) cutAtEvents(pairs, h, time, forces, cut, stopped);
    }
    m_report.impacts += cut == Cut::Impact;
    m_report.slidingStops += cut == Cut::SlidingStop;
    m_report.turnLimits += cut == Cut::Turn;
    if (cut == Cut::SlidingStop) m_stoppedThisStep.push_back({stopped.a, stopped.b});
    m_stopped = stopped;
    notify(StepStage::Forces);
    move(pairs, forces, time);
    lastPairs = std::move(pairs);
    notify(StepStage::Motion);
    return time;
}
```

</details>

Почему остановка скольжения — тоже событие? Трение скользящего ящика направлено назад и постоянно. Приложите его чуть дольше, чем ящик едет,
и он поедет **обратно**. Формула силы меняется в этот миг, и шаг обязан здесь кончиться.

## Где это ломается: бесконечно много ударов

**Попробуй.** Урони на стол мячик для пинг-понга и слушай: тук… тук.. тук. тук-тук-трррр. Стуки всё чаще и чаще, а потом тишина. Сколько было
стуков? По формуле — бесконечно много, и всё за несколько секунд!

**Теорема.** Мяч с отскоком $e < 1$, отпущенный с высоты $H$, ударится бесконечно много раз за конечное время

```math
T = \sqrt{\frac{2H}{g}}\;\frac{1 + e}{1 - e} .
```

<details><summary>Доказательство</summary>

Падение занимает $t_0 = \sqrt{2H/g}$. После удара номер $k$ скорость равна $e^k g t_0$, и до следующего мяч летит
$2 e^k t_0$. Складываем геометрическую прогрессию: $t_0 + 2t_0(e + e^2 + \dots) = t_0 + \frac{2 e t_0}{1 - e} = t_0 \frac{1 + e}{1 - e}$. ∎

</details>

Мяч с $e = 0{,}8$, упавший с метра, затихнет через 4 секунды — и к этому мигу успеет удариться бесконечно много раз. Программа, которая режет время в
каждом ударе, до него не дойдёт никогда. Поэтому слишком слабый удар считается приходом в покой. Порог в точном шаге не подобран, а выведен:
это скорость, с которой тело подпрыгнуло бы на ширину полосы касания, $v^2 = 2gs$.

<details><summary>Код: порог покоя</summary>

[`src/dynamics/exact/ExactStep.cpp`](../src/dynamics/exact/ExactStep.cpp)

```cpp
// Скорость, с которой тело под действием тяжести поднялось бы ровно на ширину полосы касания:
// v² = 2 g s. Удар слабее этого считается приходом в покой.
Real ExactStep::restBounceSpeed() const { return sqrt(2 * m_gravity.length() * kContactDistance); }
```

</details>

**Отскок и трение вместе могут создать энергию** (Kane, 1984). Закон Ньютона говорит только о нормали и не знает, что трение сдвинуло точку. В основном
шаге на этот случай есть предел. Если взять все импульсы удара в доле $s$, энергия изменится на $\alpha s + \beta s^2$, где $\alpha < 0$. Если при
$s = 1$ вышла прибавка, берётся $s = -\alpha/\beta$ — корень, при котором она равна нулю.

<details><summary>Код: предел энергии удара</summary>

[`src/dynamics/impacts/ImpactGroup.cpp`](../src/dynamics/impacts/ImpactGroup.cpp)

```cpp
// Отскок по Ньютону вместе с трением может прибавить энергии (парадокс Кейна, 1984). Импульсы, взятые в доле s,
// меняют энергию тел на linear · s + square · s²: при малых s она убывает, и s берётся там, где прибавка становится
// нулём. Сошлись обходы или нет, для этого неважно.
void ImpactGroup::limitEnergy() {
    Real linear = 0, square = 0;
    for (const StruckPoint& point : m_points) {
        const StruckPoint::Work work = point.work(m_before, m_after);
        linear += work.linear;
        square += work.square;
    }
    if (linear + square <= 0) return;
    const Real share = std::max(Real(0), -linear / square);
    for (size_t i = 0; i < m_after.size(); ++i) {
        m_after[i].velocity = m_before[i].velocity + share * (m_after[i].velocity - m_before[i].velocity);
        m_after[i].spin = m_before[i].spin + share * (m_after[i].spin - m_before[i].spin);
    }
}
```

</details>

В точном шаге такого предела нет: там у удара с трением энергия может вырасти до 8 % в одной точке и до 60 % на площадке из нескольких. Это
записано в [`ContactSolver.hpp`](../src/dynamics/exact/ContactSolver.hpp) и проверяется тестом.

<details><summary>Проверьте себя: два шара подлетают к ряду с одной стороны. Сколько улетит с другой?</summary>

Два. Первый удар проходит насквозь и выбивает крайний шар, следом тем же путём проходит второй. Порядок времени сам даёт верный ответ, никакого особого
случая в коде нет.

</details>

[6. Сочленения](6-joints.md) · [Оглавление](README.md) · **Дальше:** [8. Один ответ до бита](8-repeatability.md)
