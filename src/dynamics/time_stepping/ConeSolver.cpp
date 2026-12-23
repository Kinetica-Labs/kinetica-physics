#include "ConeMath.h"
#include "ConeParting.h"

#include <algorithm>
#include <limits>

namespace kp {

namespace {

using Twist = ConeSolver::Twist;

constexpr Real kStill = Real(1e-4), kLoose = Real(0.05); // доли скорости, которую импульсы касаний дают телу: закон Кулона у держащих и у
                                                          // скользящих точек нарушен меньше — круг последний
constexpr Real kCreep = Real(0.003); // доля скорости точек друг относительно друга: в движущемся острове держащим можно ползти настолько
constexpr Real kSlow = Real(5e-3);  // доля скорости от сил и касаний за подшаг: точка, двигавшаяся до толчка быстрее, скользит; и точность
                                    // последнего толчка: грубее — и держащая точка в следующем кадре сошла бы за скользящую
constexpr Real kEdge = Real(1e-5);  // доля скорости от импульсов: держащая точка — на краю конуса, а не за ним
constexpr Real kQuiet = 4, kRush = 12; // скоростей от тяжести за подшаг: нарушение и ход точек касания друг относительно друга — не больше: покой, а не удар
constexpr Real kIdle = Real(1e-7);  // доля скорости от импульсов: медленнее остров не решается — силы уравновешены
constexpr Real kCoast = Real(0.5);  // доля запаса до края конуса, которую можно пройти накатом
constexpr Real kPace = 30;          // во столько раз за круг твердеет остров, у которого жёсткий круг не сошёлся, — не быстрее
constexpr Real kRough = Real(0.1);  // доля скорости от импульсов и внешних сил за подшаг: удар решён с этой точностью
constexpr int kRefined = 2;         // подстановок сверх первой: каждая уменьшает ползание держащих точек в тысячи раз
constexpr int kRounds = 6, kRestRounds = 10; // кругов у острова, который движется: остальное доберёт следующий толчок, — и у стоящего

Real fastestLinear(const StepArray<Twist>& v) {
    Real most = 0;
    for (const Twist& each : v) most = std::max(most, sum(each.linear * each.linear));
    return sqrt(most);
}

} // namespace

void ConeSolver::clear() {
    m_system.clear();
    m_calm = true, m_moving = m_warm = m_coasting = m_quiet = m_struck = m_careful = m_turning = false, m_slack = 0, m_share = Real(0.5);
}

void ConeSolver::build(Real substep) {
    m_system.build(substep);
    for (StepArray<Twist>* each : {&m_change, &m_pressed, &m_travel}) each->assign(m_system.velocity.size(), Twist{});
    m_gained = 0;
    for (const ConeBody& body : m_system.bodies) m_gained = std::max(m_gained, sum(body.gain.linear * body.gain.linear));
    m_gained = sqrt(m_gained), m_slack = 0, m_calm = true, m_warm = false;
    guess(), lookDeep();
    m_passed = substep * m_system.fastest(m_system.velocity);
}

void ConeSolver::moved(bool arms) {
    if (arms) m_system.fits = m_warm = false;
    lookDeep();
}

void ConeSolver::lookDeep() {
    Lanes deepest{};
    for (const ConePatch& p : m_system.patches) deepest = smaller(deepest, p.gap);
    m_deepest = least(deepest);
}

Twist ConeSolver::travel(size_t body) const { return {all(m_system.substep) * m_travel[body].linear, all(m_system.substep) * m_travel[body].angular}; }

// До первого решения: у касания, которое уже давило, держат давившие точки, у нового — те, что не расходятся: в падающем столбике
// кубы друг относительно друга стоят, а опорой станут все. Давившая точка соскользнёт, если движется, а трение прошлого импульса её не
// остановит: рывок кубика под тонной — ещё не скольжение.
void ConeSolver::guess() {
    const Real slow = kSlow * m_gained;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.step[b] = m_system.bodies[b].velocity;
    m_system.step.back() = {};
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = freed(m_system.bodies[b], m_share);
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes zero{};
        const LaneMask fresh = (p.fresh > zero) & (c.live > zero);
        Lanes near = -p.impulse.x;
        if (any(fresh)) near = pick(fresh, speed(p, m_system.velocity.data()).x + allowed(p, c, m_system.substep).x - all(kTouch * m_gained), near);
        c.grip = pick((near < zero) & (c.live > zero), all(1), zero);
        const Lanes3 u = speed(p, m_system.step.data()) + p.carry;
        const Lanes own = c.split * c.mass, y = m_share * p.impulse.y - own * u.y, z = m_share * p.impulse.z - own * u.z, most = (m_share * p.friction) * p.impulse.x;
        if (any((p.impulse.x > zero) & (u.y * u.y + u.z * u.z > all(slow * slow)) & (y * y + z * z > most * most))) m_calm = false;
    }
}

void ConeSolver::warmStart() {
    std::fill(m_change.begin(), m_change.end(), Twist{});
    for (const ConePatch& p : m_system.patches) push(p, p.impulse, m_change.data());
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_change[b] = response(m_system.bodies[b], m_change[b]);
    m_change.back() = {}, m_warm = true;
}

// Импульсы прошлого толчка — начало решения, только если цель D(λ) = ½ |v + M⁻¹ Jᵀ λ|²_M + λ · b с ними не больше, чем без них; иначе — лучшая
// точка луча s λ. Импульсы удара больше не нужны, а лёгкое тело между тяжёлыми от них улетает: мягкий круг оставляет от каждого долю ε.
void ConeSolver::trust() {
    Real along = 0, square = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const Twist p = momentum(m_system.bodies[b], m_change[b]);
        along += dot(p, freed(m_system.bodies[b], m_share)), square += dot(p, m_change[b]);
    }
    Lanes work{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        work += dot(p.impulse, p.carry) + p.impulse.x * room(p, m_system.points[i], m_system.substep);
    }
    along += sum(work);
    if (along + m_share * square / 2 <= 0) return;
    const Lanes part = all(std::max(Real(0), std::min(Real(1), -along / (m_share * square))));
    for (ConePatch& p : m_system.patches) p.impulse = part * p.impulse;
    for (Twist& change : m_change) change = part * change;
}

// Точка, закреплённая на теле, идёт за подшаг по дуге, а не по касательной: к скорости J v прибавляется ½ h ω × (ω × r). Без этого
// висящее тело каждый подшаг уходит от опоры на ½ (ω h)² r, выталкивание поднимает его обратно, и маятник раскачивается сам. Скорость
// конца кадра (последний толчок) — касательная к связи: поправки у неё нет (RATTLE, Andersen 1983). Нет её и в ударе: он мгновенный, а
// прежнего вращения после него нет. Зажатому со всех сторон телу такая дуга велит разойтись со всеми соседями сразу: ответа нет, импульсы
// растут без границы, и оборванный круг превращает их в скорость.
void ConeSolver::turnArms(bool turning) {
    if (!turning && !m_turning) return;
    m_turning = turning;
    const auto inward = [&](int body, const Lanes3& arm) {
        const Lanes3 spin = wide(m_system.velocity[size_t(body)].angular);
        return cross(spin, cross(spin, arm));
    };
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        p.bend = Lanes3{};
        if (turning) p.bend = (m_system.substep / 2) * m_system.points[i].live * (p.pull + toAxes(p, p.pinnedB * inward(p.b, p.armB) - p.pinnedA * inward(p.a, p.armA)));
    }
}

void ConeSolver::solve(Real share, bool moves, int most) {
    gather(), m_share = share, m_moves = moves, m_round.steps = 0;
    if (m_system.patches.empty()) return fly();
    if (!m_warm) warmStart();
    trust();
    m_carried = fastestLinear(m_change);
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = freed(m_system.bodies[b], m_share) + all(m_share) * m_change[b];
    m_system.velocity.back() = {};
    turnArms(m_moves);
    if (m_calm) m_landing.foresee(m_share, m_gained);
    m_held = m_calm;
    if (!m_calm || !hold()) newton(most);
}

// Открытые точки, которые после такого толчка сходятся, решит следующий кадр.
bool ConeSolver::lasts() {
    m_share = Real(0.5);
    if (m_system.patches.empty()) return fly(), true;
    if (!m_warm) warmStart();
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = freed(m_system.bodies[b], m_share) + all(m_share) * m_change[b];
    m_system.velocity.back() = {};
    Lanes worst{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes3 half = all(m_share) * p.impulse;
        c.lift = Lanes{}, c.limit = p.friction * half.x;
        const Lanes3 wrong = nearest(c, half - c.mass * (speed(p, m_system.velocity.data()) + p.carry), p.friction) - half;
        worst = larger(worst, pick(half.x > Lanes{}, dot(wrong, wrong) * c.inverse * c.inverse, Lanes{}));
    }
    if (const Real slow = kSlow * m_gained; !(largest(worst) <= slow * slow)) return false;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.bodies[b].velocity = m_system.velocity[b];
    m_passed = m_system.substep * m_system.fastest(m_system.velocity);
    return true;
}

void ConeSolver::fly() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = m_system.bodies[b].velocity = freed(m_system.bodies[b], m_share);
    m_passed = m_system.substep * m_system.fastest(m_system.velocity);
}

// Точки держат или открыты по grip: (M + Jᵀ ρ J) v = M v₀ − Jᵀ ρ b — одна подстановка. Держащая точка ползёт при этом со скоростью
// ε (λ − λ₀) / m: под тонной и после рывка, когда прежние импульсы не годятся, её снимает ещё одна подстановка, уже от найденных.
// false — какая-то точка просит другого: соскальзывает, отрывается или коснулась.
bool ConeSolver::hold() {
    m_system.soften(kHard);
    if (!m_system.fits) m_system.factorHeld();
    for (int left = kRefined;; --left) {
        Real creep = settleHeld();
        if (m_turning && strikes()) turnArms(false), creep = settleHeld();
        if (creep < 0) return false;
        for (size_t i = 0; i < m_system.patches.size(); ++i) m_system.patches[i].impulse = all(1 / m_share) * m_system.points[i].found;
        for (size_t b = 0; b < m_system.bodies.size(); ++b) m_change[b] = m_change[b] + all(1 / m_share) * (m_system.step[b] - m_system.velocity[b]);
        m_carried = fastestLinear(m_change);
        if (!left || creep <= held()) break;
        m_system.velocity = m_system.step;
    }
    for (size_t i = 0; i < m_system.patches.size(); ++i) m_system.patches[i].gap = m_system.points[i].gap;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.bodies[b].velocity = m_system.step[b];
    m_passed = m_system.substep * m_system.fastest(m_system.step);
    return true;
}

// Удар: подстановка меняет скорости тел сильнее, чем это делает покой.
bool ConeSolver::strikes() const {
    Real most = 0;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        const Twist change = m_system.step[b] - m_system.velocity[b];
        most = std::max(most, sqrt(sum(change.linear * change.linear)) + m_system.bodies[b].radius * sqrt(sum(change.angular * change.angular)));
    }
    return most > kRush * m_gained;
}

// Одна подстановка: ответ — в step, found, pace и gap точек; возвращается наибольшая скорость держащих точек, м/с, меньше нуля — точки не
// подчинились.
Real ConeSolver::settleHeld() {
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.step[b] = momentum(m_system.bodies[b], m_system.velocity[b]);
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePoints& c = m_system.points[i];
        const Lanes3 b = allowed(m_system.patches[i], c, m_system.substep);
        if (any((b.x != Lanes{}) | (b.y != Lanes{}) | (b.z != Lanes{}))) push(m_system.patches[i], -c.grip * c.stiffness * b, m_system.step.data());
    }
    m_system.solve();
    LaneMask wrong{};
    Lanes slack = all(std::numeric_limits<Real>::infinity()), deepest{}, creep{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes zero{};
        const Lanes3 u = speed(p, m_system.step.data()) + allowed(p, c, m_system.substep);
        c.pace = u, c.found = c.grip * (all(m_share) * p.impulse - c.stiffness * u), creep = larger(creep, c.grip * dot(u, u));
        c.gap = m_moves ? p.gap + c.live * (m_system.substep * u.x - larger(p.gap - c.thin, zero)) : p.gap; // u — вместе с разрешённым сближением
        const Lanes spare = (p.friction * c.found.x - root(c.found.y * c.found.y + c.found.z * c.found.z)) * (m_system.softness * c.inverse);
        const Lanes open = pick(c.live > zero, larger(c.gap - c.thin, zero) * (1 / m_system.substep), slack);
        wrong |= (c.grip > zero) & (spare < all(-kEdge * m_carried * m_system.softness));
        wrong |= (c.grip == zero) & (c.mass * u.x < all(-kTouch * m_share * largest(p.impulse.x)));
        slack = smaller(slack, pick(c.grip > zero, spare * (1 / m_share), open)), deepest = smaller(deepest, c.gap);
        m_moving |= any((p.carry.x != zero) | (p.carry.y != zero) | (p.carry.z != zero));
    }
    if (any(wrong)) return -1;
    // Край конуса в скоростях: на 1 / √(1 + μ²) ближе, чем μ λ_n − |λ_t|; половина — запас на трение не больше единицы.
    m_slack = m_moving ? Real(0) : kCoast * least(slack), m_deepest = least(deepest);
    return sqrt(largest(creep));
}

// Накат: точки не касаются края конуса, и в задаче остаются только тела: (M + Jᵀ ρ J) v = M v₀. Если и v₀ — ноль с точностью
// kIdle, силы уже уравновешены, и подстановки нет.
bool ConeSolver::coastOnce(Real share, bool moves) {
    if (!(m_slack > 0) || !m_system.fits || !m_warm) return false;
    StepArray<Twist>& step = m_system.step;
    for (size_t b = 0; b < m_system.bodies.size(); ++b) m_system.velocity[b] = freed(m_system.bodies[b], share) + all(share) * m_change[b], step[b] = m_system.velocity[b];
    Real reach = m_system.fastest(step);
    const bool pressing = reach > kIdle * m_carried;
    if (pressing) {
        for (size_t b = 0; b < m_system.bodies.size(); ++b) step[b] = momentum(m_system.bodies[b], step[b]);
        m_system.solve(), reach = m_system.fastest(step);
    }
    reach /= share; // запас — в скоростях целого подшага: у половинного толчка импульсы вдвое меньше
    if (!(reach <= m_slack)) return m_slack = 0, false;
    m_slack -= reach;
    if (!m_coasting) m_coasting = true, std::fill(m_pressed.begin(), m_pressed.end(), Twist{}), std::fill(m_travel.begin(), m_travel.end(), Twist{});
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        if (pressing) m_change[b] = m_change[b] + all(1 / share) * (step[b] - m_system.velocity[b]), m_pressed[b] = m_pressed[b] + all(1 / share) * step[b];
        if (moves) m_travel[b] = m_travel[b] + step[b];
        m_system.bodies[b].velocity = step[b];
    }
    m_passed = m_system.substep * reach;
    return true;
}

int ConeSolver::coast(int first, int last) {
    const Real before = m_slack;
    Real left = before;
    int kick = first;
    while (kick <= last && coastOnce(kick == 0 || kick == last ? Real(0.5) : Real(1), kick < last)) ++kick, left = m_slack;
    if (kick > first) m_passed = m_system.substep * (before - left), gather();
    return kick - first;
}

void ConeSolver::gather() {
    if (!m_coasting) return;
    m_coasting = false;
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        const ConePoints& c = m_system.points[i];
        p.impulse = p.impulse - c.grip * c.stiffness * speed(p, m_pressed.data());
        p.gap += c.live * m_system.substep * speed(p, m_travel.data()).x;
    }
}

const StepArray<Twist>& ConeSolver::change() {
    if (!m_warm) gather(), warmStart();
    return m_change;
}

void ConeSolver::newton(int most) {
    m_pressed = m_system.velocity;
    Violation off = violation(true);
    judge(off);
    if (!m_quiet && m_turning) turnArms(false), off = violation(true);
    if (m_system.bodies.size() > 1 || !alone()) rounds(off, most);
    for (size_t b = 0; b < m_system.bodies.size(); ++b) {
        m_change[b] = m_change[b] + all(1 / m_share) * (m_system.velocity[b] - m_pressed[b]);
        m_system.bodies[b].velocity = m_system.velocity[b];
    }
    for (size_t i = 0; m_moves && i < m_system.patches.size(); ++i) {
        ConePatch& p = m_system.patches[i];
        const ConePoints& c = m_system.points[i];
        p.gap += c.live * m_system.substep * (speed(p, m_system.velocity.data()) + p.carry + p.bend).x;
    }
    lookDeep();
    m_slack = 0, m_passed = m_system.substep * m_system.fastest(m_system.velocity);
}

void ConeSolver::rounds(Violation off, int most) {
    for (int round = 1;; ++round) {
        minimise(off, most);
        const bool crawls = m_system.softness > kHard || m_round.left() > kStill * m_carried; // ответ мягкий или грубый
        if ((m_quiet && m_calm && !crawls) || m_round.steps >= most) break;
        if (off = violation(false); enough(off, round)) break;
    }
}

// Тело на неподвижной опоре — одним решением; не сошлось — кругами, от того же начала.
bool ConeSolver::alone() {
    if (m_held) {
        for (ConePoints& c : m_system.points) c.held = c.found, c.along = c.pace;
        m_system.velocity[0] = m_system.step[0];
    }
    if (!m_lone.solve(m_pressed[0], held())) return m_system.velocity[0] = m_pressed[0], violation(false), false;
    m_calm = m_lone.settle(m_pressed[0], m_share), m_held = false;
    return true;
}

// Мягкость ε сдвигает точку с опорой λ со скоростью ε λ / m — не быстрее нынешнего нарушения: иначе под тонной и в распоре арки круги не
// сходятся.
void ConeSolver::minimise(const Violation& off, int most) {
    const Real wrong = std::max(off.rest, off.slide), softness = std::max(kHard, std::min(kSoft, wrong / std::max(m_carried, off.load)));
    m_system.soften(m_held ? kHard : m_careful ? std::max(softness, m_eased / kPace) : softness);
    m_round.require(wrong, m_carried + m_gained, m_quiet), m_round.begin();
    bool solved = m_round.leap(most - m_round.steps, m_held);
    m_held = false;
    if (!solved && m_system.softness < kSoft && m_round.steps < most) {
        m_careful = true, m_system.soften(kSoft), m_round.restart();
        solved = m_round.leap(most - m_round.steps, false);
    }
    if (!solved) m_round.descend(most - m_round.steps);
    m_eased = m_system.softness;
    m_calm = m_round.settle(m_share);
}

// Покой это или удар и с чего начать. В ударе прошлые импульсы ни при чём, и первый круг начинается с ответа hold, пусть точки ему и не
// подчинились; в покое — с того, что ближе: обычно прошлые импульсы верны почти точно.
void ConeSolver::judge(const Violation& off) {
    const Real wrong = std::max(off.rest, off.slide);
    m_scale = m_carried, m_carried = std::max(m_carried, wrong);
    m_quiet = !m_struck && wrong <= kQuiet * m_gained && off.rush <= kRush * m_gained, m_struck |= !m_quiet;
    m_held = m_held && (!m_quiet || m_round.nearer(wrong));
}

// Нужен ли ещё круг от найденного ответа. Держащая точка не должна ползти: её скорость копится, и круги идут, пока она больше kStill, а в
// движущемся острове — kCreep. Скользящей хватает kLoose, а удару — kRough: остальное добирает следующий толчок. Держащим и удар поблажки
// не даёт: доля его скорости — это глубина, которую потом возвращает раздвигание, и кубик под тонной, который дёргают каждый кадр, выползает.
bool ConeSolver::enough(const Violation& off, int round) const {
    const Real still = kStill * m_carried, creep = kCreep * off.rush;
    if (round >= (m_quiet && creep < still ? kRestRounds : kRounds)) return true;
    return m_quiet ? off.rest <= std::max(still, creep) && off.slide <= kLoose * m_carried : off.rest <= held() && off.slide <= kRough * (m_scale + m_gained);
}

// Мерка — тяжесть, а не удар: рывки в одну сторону складываются, и доля каждого уводит постройку. В невесомости — доля импульсов.
Real ConeSolver::held() const { return std::max(kStill * m_gained, kIdle * m_carried); }

// Нарушение |P_K(λ₀ − m (J v₀ + b)) − λ₀| / m: у держащей точки это скорость, у точки, которая давит, хотя тела разошлись, — скорость от
// её импульса; это и первый взгляд круга на точки. Скользят те, что до толчка двигались быстрее kSlow: это видно по телам, а не по силам.
// У прочих сдвига нет: без него ответ v = 0 находится всегда, когда равновесие есть (Моро), а сдвиг по ползку сам сталкивал бы постройку
// в скольжение. Предел трения скользящих — μ на опору, предсказанную скоростями начала круга; внутри круга он не меняется.
ConeSolver::Violation ConeSolver::violation(bool first) {
    const Real slow = kSlow * (m_carried + m_gained);
    for (size_t b = 0; first && b < m_system.bodies.size(); ++b) m_travel[b] = m_system.bodies[b].velocity;
    m_travel.back() = {};
    Lanes rest{}, slide{}, rush{}, load{};
    for (size_t i = 0; i < m_system.patches.size(); ++i) {
        const ConePatch& p = m_system.patches[i];
        ConePoints& c = m_system.points[i];
        const Lanes zero{};
        if (first) {
            const Lanes3 before = speed(p, m_travel.data()) + p.carry;
            c.slides = pick(before.y * before.y + before.z * before.z > all(slow * slow), c.live, zero), c.aim = allowed(p, c, m_system.substep);
        }
        const Lanes3 u = speed(p, m_system.velocity.data());
        c.start = c.held = all(m_share) * p.impulse, c.along = u + c.aim;
        rush = larger(rush, c.live * dot(u + p.carry, u + p.carry)), load = larger(load, c.start.x * c.inverse);
        const LaneMask slides = c.slides > zero;
        c.lift = pick(slides, zero, p.friction);
        c.limit = p.friction * larger(c.start.x - c.split * c.mass * c.along.x, zero);
        const Lanes wrong = look(c, p.friction, 0, false);
        rest = larger(rest, pick(slides, zero, wrong)), slide = larger(slide, pick(slides, wrong, zero));
    }
    return {sqrt(largest(rest)), sqrt(largest(slide)), sqrt(largest(rush)), largest(load)};
}

void ConeSolver::part(const Parting& rule, int most) {
    ConeParting(m_system, rule).solve(m_round, m_carried + m_gained, most);
    m_passed += m_system.substep * m_system.fastest(m_system.velocity), m_slack = 0;
    for (size_t b = 0; b < m_travel.size(); ++b) m_travel[b] = m_system.velocity[b];
}

} // namespace kp
