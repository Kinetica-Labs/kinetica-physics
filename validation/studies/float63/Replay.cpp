// Общая глубина перекрытия исходных частей после шага. Читает POSES_OUT из stdin.
// Аргументы — путь к сцене и K, N или B. На время шага этот прибор не влияет.
#include "../../engines/bodies.h"
#include "DepthCheck.h"
#include <collision/PairFinder.h>
#include <math/WorkerPool.h>
#include <cstdio>

namespace {
using namespace kp;

struct Local {
    Vector3 centre;
    Quaternion axes;
};

// K и N пишут позу центра масс в главных осях. B пишет начало и поворот осей сцены.
// Для B центр и оси исходной модели преобразуем один раз на тело в каждом кадре.
bool readPose(Body& body, Local local, bool origin) {
    Vector3 x;
    Quaternion q;
    if (std::scanf("%lf %lf %lf %lf %lf %lf %lf", &x.x, &x.y, &x.z, &q.w, &q.x, &q.y, &q.z) != 7) return false;
    for (Real s : {x.x, x.y, x.z, q.w, q.x, q.y, q.z}) if (!isFinite(s)) return false;
    if (!isFinite(q.w * q.w) || kp::abs(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z - 1) > 1e-4) return false;
    if (origin) q = q.unit();
    body.position = origin ? x + q.rotate(local.centre) : x;
    body.orientation = origin ? q * local.axes : q;
    return true;
}

void measure(const std::vector<Body>& bodies, int frame) {
    Real peak = 0;
    int a = -1, b = -1, left = -1, right = -1;
    for (const ContactPair& pair : PairFinder(bodies, {0, -gravity(), 0}).pairs(0)) {
        const auto x = bodies[size_t(pair.a)].part(pair.partA), y = bodies[size_t(pair.b)].part(pair.partB);
        const Real depth = overlapDepth(x, y);
        if (!isFinite(depth)) std::exit(4);
        if (depth > peak) {
            peak = depth;
            a = pair.a, b = pair.b, left = pair.partA, right = pair.partB;
        }
    }
    std::printf("%d %.17g %d %d %d %d\n", frame, 1000 * peak, a, b, left, right);
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 3 && argc != 7) return 2;
    kp::WorkerPool::shared().resize(1);
    BodyMaker make;
    std::vector<kp::Body> bodies;
    std::vector<Local> locals;
    const SceneSpec scene = moved(editorScene(argv[1]));
    for (BoxSpec box : scene.boxes) {
        box.at = {}, box.turn = {};
        bodies.push_back(make(box));
        locals.push_back({bodies.back().position, bodies.back().orientation});
    }
    if (bodies.empty()) return 2;
    for (int frame = 0; frame < 600; ++frame) {
        for (size_t i = 0; i < bodies.size(); ++i)
            if (!readPose(bodies[i], locals[i], argv[2][0] == 'B')) return 3;
        if (argc == 7) {
            const auto a = bodies.at(size_t(std::atoi(argv[3]))).part(std::atoi(argv[5]));
            const auto b = bodies.at(size_t(std::atoi(argv[4]))).part(std::atoi(argv[6]));
            std::printf("%.17g %.17g\n", 1000 * depth::direct(a, b), 1000 * kp::overlapDepth(a, b));
            return 0;
        }
        measure(bodies, frame);
    }
    char extra;
    return std::scanf(" %c", &extra) == EOF ? 0 : 5;
}
