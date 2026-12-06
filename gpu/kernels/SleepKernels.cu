// --- Сон островов массового режима M2. Включается в конец Kernels.cu после CubeKernels.cu ---
// Как у Box3D (solver.c, b3FinalizeBodiesTask; solver_set.c, b3TrySleepIsland и b3WakeSolverSet): тело покоится, пока его
// скорость сна не выше порога; остров (тела, связанные парами с точками) засыпает целиком, когда все его тела покоятся дольше
// времени сна, и целиком просыпается, когда его коснулось неспящее тело или одно из его тел тронули снаружи (CubeBodies:
// скорость, поза, сила, взрыв — счёт покоя такого тела меньше нуля). Спящий остров кадру почти ничего не стоит: его тела
// стоят, пары не решаются, точки пар без касания не ищутся (cubeManifolds). Тело без пар с точками и тело с сочленением
// (cubeIslandPin) не спят.

namespace {

// Порог скорости сна, м/с; время покоя до сна, с; кадр, с. Раскладка во float — как у SleepRuleF в CubeSleep.cpp.
struct SleepRule {
    kp::Real speed, time, dt;
};

} // namespace

// Конец кадра: счёт покоя тела b.rest, с. Скорость сна — наибольшая из скорости самой быстрой точки тела |v| + |ω| r и половины
// её пути за кадр (|shift| + 2 |turn.xyz| r) / dt: толкание из перекрытия двигает тело без скорости (Box3D: «Sleep needs to
// observe position correction as well as true velocity»); r — охват тела от центра масс. Ведомое тело (без массы) покоится,
// только когда стоит: спящему скорость обнуляют, и медленная площадка встала бы. Отметки островов mark — с нуля к решению
// следующего кадра.
extern "C" __global__ void cubeRest(kp::gpu::RigidArrays b, SleepRule rule, int* mark) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    mark[i] = 0;
    if (b.asleep[i]) return;
    const kp::gpu::SolverState& s = b.state[i];
    kp::Real reach = 0;
    piecesOf(b, i, [&](int p) { reach = reachOf(b, p) > reach ? reachOf(b, p) : reach; });
    const kp::Real fastest = s.velocity.length() + s.spin.length() * reach;
    const kp::Real pushed = (s.shift.length() + 2 * kp::Vector3{s.turn.x, s.turn.y, s.turn.z}.length() * reach) / (2 * rule.dt);
    const kp::Real rested = b.rest[i] > 0 ? b.rest[i] : 0;
    b.rest[i] = (fastest > pushed ? fastest : pushed) <= (b.inverseMass[i] == 0 ? 0 : rule.speed) ? rested + rule.dt : 0;
}

// Решение кадра, шаг 1 (после cubeIslandPairs и закреплений, до cubeIslandSmall): тело, не покоившееся время сна, отмечает
// остров кадра (корень parent; у тела без пар корень — оно само) и остров, в котором спало (b.asleep — его корень + 1).
extern "C" __global__ void cubeSleepMark(kp::gpu::RigidArrays b, kp::Real time, const int* parent, int* mark) {
    const int i = threadNumber();
    if (i >= b.dynamic || b.rest[i] >= time) return;
    mark[parent[i]] = 1;
    if (b.asleep[i]) mark[b.asleep[i] - 1] = 1;
}

// Шаг 2: тело спит, если оно в острове кадра и ни этот остров, ни остров, в котором оно спало, не отмечены. Спящее тело стоит:
// скорости — нули (Box3D будит тело с нулевой скоростью, b3_identityBodyState), подшаги его не трогают (islandOf = kAsleep);
// проснувшееся и тронутое снаружи считают покой заново.
extern "C" __global__ void cubeSleep(kp::gpu::RigidArrays b, const int* parent, const int* touched, const int* mark, int* islandOf) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const int was = b.asleep[i];
    const bool sleeps = touched[i] && !mark[parent[i]] && !(was && mark[was - 1]);
    b.asleep[i] = sleeps ? parent[i] + 1 : 0;
    if (sleeps) islandOf[i] = kAsleep, b.state[i].velocity = {}, b.state[i].spin = {};
    else if (was || b.rest[i] < 0) b.rest[i] = 0;
}
