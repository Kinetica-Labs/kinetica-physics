// --- Сон массового режима M2. Включается в конец Kernels.cu после CubeKernels.cu ---
// Покой тела — как у Jolt (cubeRest): тело покоится, пока не ушло от опорной позы; тронутое снаружи (CubeBodies: скорость,
// поза, сила, взрыв) — счёт покоя меньше нуля. Спящее тело стоит, решателю оно — тело без массы; пары двух спящих не решаются
// и не пересчитываются (cubeManifolds). Тело без пар с точками и тело с сочленением (cubeIslandPin) не спят.
// Остров целиком (SleepRule::depth = 0) — как у Box3D (solver_set.c, b3TrySleepIsland и b3WakeSolverSet): остров (тела,
// связанные парами с точками) засыпает, когда все его тела покоятся не меньше времени сна, и целиком просыпается, когда его
// коснулось неспящее тело или одно из его тел тронули снаружи.
// По телам (depth > 0): не спят движущееся тело и depth слоёв касания вокруг него; тело, вокруг которого время сна никто не
// двигался, спит; пара спящего с бодрствующим решается — спящее в ней неподвижно. Приближение: толчок дальше этих слоёв гаснет.

namespace {

// Порог скорости сна, м/с; время покоя до сна, с; кадр, с; слоёв касания вокруг движущегося тела, которые не спят (0 — весь
// остров). Раскладка — как у Rule в CubeSleep.cpp.
struct SleepRule {
    kp::Real speed, time, dt;
    int depth;
};

constexpr int kFar = 0x7fffffff; // слой тела, до которого волна пробуждения не дошла

} // namespace

// Конец кадра (позы тел уже новые): счёт покоя тела b.rest, с. Тело покоится, пока самая дальняя его точка не ушла от опорной
// позы (fromPosition, fromOrientation) дальше speed · time: |x − x₀| + 2 |(q q₀⁻¹).xyz| r, r — охват тела от центра масс; ушла —
// опорной становится нынешняя поза, счёт с нуля. Так у Jolt (Body::UpdateSleepStateInternal: точки тела в сфере радиуса
// mPointVelocitySleepThreshold · mTimeBeforeSleep): тело, идущее ровно, покоится при скорости ниже speed — как по порогу скорости
// у Box3D, — а тело, дрожащее на месте, не держит весь остров бодрствующим. Ведомое тело (без массы) покоится, только когда
// стоит: спящему скорость обнуляют, и медленная площадка встала бы. Отметки островов mark — с нуля к решению следующего кадра;
// счёт тишины calm идёт у всех — решение кадра обнуляет его рядом с движущимся телом.
extern "C" __global__ void cubeRest(kp::gpu::RigidArrays b, SleepRule rule, kp::Vector3* fromPosition, kp::Quaternion* fromOrientation, kp::Real* calm, int* mark) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    mark[i] = 0;
    if (rule.depth > 0) calm[i] += rule.dt;
    if (b.asleep[i]) return;
    kp::Real reach = 0;
    piecesOf(b, i, [&](int p) { reach = reachOf(b, p) > reach ? reachOf(b, p) : reach; });
    const kp::Quaternion turn = b.orientation[i] * fromOrientation[i].conjugate();
    const kp::Real moved = (b.position[i] - fromPosition[i]).length() + 2 * kp::Vector3{turn.x, turn.y, turn.z}.length() * reach;
    if (moved <= (b.inverseMass[i] == 0 ? 0 : rule.speed * rule.time)) b.rest[i] = (b.rest[i] > 0 ? b.rest[i] : 0) + rule.dt;
    else b.rest[i] = 0, fromPosition[i] = b.position[i], fromOrientation[i] = b.orientation[i];
}

// Решение кадра, шаг 1 (после cubeIslandPairs и закреплений, до cubeIslandSmall). Остров целиком (depth = 0): тело, не
// покоившееся время сна, отмечает остров кадра (корень parent; у тела без пар корень — оно само) и остров, в котором спало
// (b.asleep — его корень + 1). По телам (depth > 0): движется тело, которое не покоилось время сна или чья точка быстрее
// порога, — оно встаёт в начало волны пробуждения (level = 0).
extern "C" __global__ void cubeSleepMark(kp::gpu::RigidArrays b, SleepRule rule, const int* parent, int* mark, int* level) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    if (rule.depth == 0) {
        if (b.rest[i] >= rule.time) return;
        mark[parent[i]] = 1;
        if (b.asleep[i]) mark[b.asleep[i] - 1] = 1;
        return;
    }
    const kp::gpu::SolverState& s = b.state[i];
    kp::Real reach = 0;
    piecesOf(b, i, [&](int p) { reach = reachOf(b, p) > reach ? reachOf(b, p) : reach; });
    level[i] = b.rest[i] < rule.time || s.velocity.length() + s.spin.length() * reach > rule.speed ? 0 : kFar;
}

// Шаг 2, слой за слоем (layer = 1 … depth): тело, касающееся тела слоя layer − 1, встаёт в слой layer. colored — пары кадра с
// точками, count — их число.
extern "C" __global__ void cubeWakeSpread(const SolverPair* colored, int count, int dynamic, int layer, int* level) {
    const int slot = threadNumber();
    if (slot >= count || colored[slot].b >= dynamic) return;
    const int a = colored[slot].a, b = colored[slot].b;
    if (level[a] == layer - 1 && level[b] > layer) level[b] = layer;
    if (level[b] == layer - 1 && level[a] > layer) level[a] = layer;
}

// Шаг 3. Остров целиком (depth = 0), как у Box3D: тело спит, если оно в острове кадра и ни этот остров, ни остров, в котором
// оно спало, не отмечены; проснувшееся и тронутое снаружи считают покой заново. По телам (depth > 0): рядом с движущимся
// телом — не дальше depth слоёв касания — счёт тишины calm с нуля, и у спящего тела, потерявшего касание с нагрузкой, тоже
// (loaded — пар с импульсом у тела в этом кадре, счёт с нуля к следующему; held — в прошлом решении; пара без импульса —
// точка у края запаса: она мигает сама); тело с парами (touched), вокруг которого time секунд тихо, спит, счёт покоя у
// проснувшегося прежний: само оно не двигалось. Спящее тело стоит: скорости — нули (Box3D будит тело с нулевой скоростью,
// b3_identityBodyState), массы у него в записи решателя нет, подшаги его не сдвигают (islandOf = kAsleep); проснувшемуся масса
// возвращается.
extern "C" __global__ void cubeSleep(kp::gpu::RigidArrays b, SleepRule rule, const int* parent, const int* touched, const int* mark, const int* level, kp::Real* calm,
                                     int* loaded, int* held, int* islandOf) {
    const int i = threadNumber();
    if (i >= b.dynamic) return;
    const int was = b.asleep[i];
    bool sleeps;
    if (rule.depth == 0) {
        sleeps = touched[i] && !mark[parent[i]] && !(was && mark[was - 1]);
        b.asleep[i] = sleeps ? parent[i] + 1 : 0;
        if (!sleeps && (was || b.rest[i] < 0)) b.rest[i] = 0;
    } else {
        if ((was && loaded[i] < held[i]) || level[i] <= rule.depth) calm[i] = 0;
        sleeps = touched[i] > 0 && calm[i] >= rule.time;
        b.asleep[i] = sleeps, held[i] = loaded[i];
        if (b.rest[i] < 0) b.rest[i] = 0;
    }
    loaded[i] = 0;
    kp::gpu::SolverState& s = b.state[i];
    if (sleeps) islandOf[i] = kAsleep, s.velocity = {}, s.spin = {}, s.inverseMass = 0, s.inverseInertia = {};
    else if (was) s.inverseMass = b.inverseMass[i], s.inverseInertia = kp::gpu::worldInertiaOf(b.orientation[i], b.inverseInertia[i]);
}
