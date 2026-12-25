// Окно массового режима M2: тела на карте (CubeSystem) и рисование OpenGL 3.3 экземплярами — по сетке на форму куска (грани
// оболочки), у экземпляра свои цвет тела, центр и поворот. Позы кусков читаются с карты каждый кадр (28 Б на кусок). В заголовке
// окна — честные числа: физика, чтение поз, рисование, кадров в секунду.
// Кадр выводится через GDI (GdiPresent вьювера): у карты стенда нет монитора, и кадр SwapBuffers до рабочего стола, который
// смотрят удалённо, не доходит — окно стоит белым при исправном рисовании.
// Аргументы: число тел [подшагов [слоёв [подъёма [частоты контакта, Гц]]]] — по умолчанию как в замере gpu-cubes 100000 300 8
// 10 60: 100 000 кубов, 8 подшагов, 10 слоёв, подъём 1, 60 Гц — решётка с зазором 3 см оседает колоннами, каждая колонна —
// малый остров. При 4 подшагах и 30 Гц (Box3D по умолчанию) колонны со сдвигом 5 мм валятся в кучу, и физика втрое дольше.
// Подъём 3 — слои втрое выше: кубы падают и смешиваются в сплошную кучу (острова большие — медленный путь проходами по карте).
// KP_SCENE=shapes — вместо кубов сложные тела: табуреты, ежи, уголки, торы из выпуклых кусков (CubeScenes.h);
// KP_SCENE=chains — цепи на шарнирах под потолком (число тел — звеньев; слои и подъём не берутся);
// KP_SCENE=cars — машинки на моторных колёсах едут на стенки из кубов, площадки на ползунах ходят вверх и вниз;
// KP_SCENE=forces — дроны висят на внешних силах, ведомые толкатели и площадки двигают кубы.
// KP_SCENE=ключ штатной сцены окна процессора (stack, pyramid, heavy, landing, …; StandardScenes.cpp) — её тела, сочленения и
// ведомые тела в массовом режиме, вид — как у сцены; N — следующая штатная сцена, P — прежняя. Сцену с формой или сочленением, которых массовый
// режим не берёт, окно пропускает и пишет причину в поток ошибок.
// Стенки ящика не рисуются, чтобы не закрывать вид. Мышь — как в окне процессора: левая кнопка на теле (у дождя — на кубе) —
// тянуть его, вне тела — вращать вид; правая — вращать вид, средняя — сдвигать его; колесо — ближе; E — взрыв под курсором;
// R — заново. Щелчок мышью не взрывает.
// Запись для документации, как --record у вьювера: KP_RECORD=префикс — каждый кадр в префикс-0001.ppm, …; KP_FRAMES=N — окно
// закрывается после N кадров; KP_BLAST=кадр — взрыв посреди вида на этом кадре. Кадр — шаг 1/60 с, и облёт камеры при записи
// идёт по времени сцены: кадры с частотой 60 в секунду идут как в жизни.

#define GLFW_INCLUDE_GLEXT
#include <GLFW/glfw3.h>

#include "../../examples/scenes/StandardScenes.h"
#include <collision/RayCast.h>
#include <math/Matrix3x3.h>
#include "CubeScenes.h"
#include "FrameRate.h"
#include "GdiPresent.h"
#include "Screenshot.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using kp::gpu::CubeSystem;
using Clock = std::chrono::steady_clock;

// Функции OpenGL 3.3: на Windows opengl32.dll даёт только 1.1, остальное — через glfwGetProcAddress.
struct Gl {
    PFNGLGENVERTEXARRAYSPROC genVertexArrays;
    PFNGLBINDVERTEXARRAYPROC bindVertexArray;
    PFNGLGENBUFFERSPROC genBuffers;
    PFNGLBINDBUFFERPROC bindBuffer;
    PFNGLBUFFERDATAPROC bufferData;
    PFNGLBUFFERSUBDATAPROC bufferSubData;
    PFNGLVERTEXATTRIBPOINTERPROC vertexAttribPointer;
    PFNGLENABLEVERTEXATTRIBARRAYPROC enableVertexAttribArray;
    PFNGLVERTEXATTRIBDIVISORPROC vertexAttribDivisor;
    PFNGLCREATESHADERPROC createShader;
    PFNGLSHADERSOURCEPROC shaderSource;
    PFNGLCOMPILESHADERPROC compileShader;
    PFNGLGETSHADERIVPROC getShaderiv;
    PFNGLGETSHADERINFOLOGPROC getShaderInfoLog;
    PFNGLCREATEPROGRAMPROC createProgram;
    PFNGLATTACHSHADERPROC attachShader;
    PFNGLLINKPROGRAMPROC linkProgram;
    PFNGLUSEPROGRAMPROC useProgram;
    PFNGLGETUNIFORMLOCATIONPROC getUniformLocation;
    PFNGLUNIFORMMATRIX4FVPROC uniformMatrix4fv;
    PFNGLDRAWARRAYSINSTANCEDPROC drawArraysInstanced;
    PFNGLDELETEBUFFERSPROC deleteBuffers;
    PFNGLDELETEVERTEXARRAYSPROC deleteVertexArrays;
    PFNGLDELETEPROGRAMPROC deleteProgram;
};

template <class F> void load(F& function, const char* name) {
    function = reinterpret_cast<F>(glfwGetProcAddress(name));
    if (!function) throw std::runtime_error(std::string("нет функции OpenGL ") + name);
}

Gl loadGl() {
    Gl g{};
    load(g.genVertexArrays, "glGenVertexArrays"), load(g.bindVertexArray, "glBindVertexArray"), load(g.genBuffers, "glGenBuffers");
    load(g.bindBuffer, "glBindBuffer"), load(g.bufferData, "glBufferData"), load(g.bufferSubData, "glBufferSubData");
    load(g.vertexAttribPointer, "glVertexAttribPointer"), load(g.enableVertexAttribArray, "glEnableVertexAttribArray");
    load(g.vertexAttribDivisor, "glVertexAttribDivisor"), load(g.createShader, "glCreateShader"), load(g.shaderSource, "glShaderSource");
    load(g.compileShader, "glCompileShader"), load(g.getShaderiv, "glGetShaderiv"), load(g.getShaderInfoLog, "glGetShaderInfoLog");
    load(g.createProgram, "glCreateProgram"), load(g.attachShader, "glAttachShader"), load(g.linkProgram, "glLinkProgram");
    load(g.useProgram, "glUseProgram"), load(g.getUniformLocation, "glGetUniformLocation"), load(g.uniformMatrix4fv, "glUniformMatrix4fv");
    load(g.drawArraysInstanced, "glDrawArraysInstanced"), load(g.deleteBuffers, "glDeleteBuffers"), load(g.deleteVertexArrays, "glDeleteVertexArrays");
    load(g.deleteProgram, "glDeleteProgram");
    return g;
}

// Вершина оболочки куска в его осях, повёрнутая кватернионом куска (w, x, y, z), плюс центр; свет — два направления.
const char* const kVertex = R"(#version 330 core
layout(location = 0) in vec3 corner;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;
layout(location = 3) in vec3 center;
layout(location = 4) in vec4 turn;
uniform mat4 viewProjection;
out vec3 worldNormal;
out vec3 tint;
vec3 rotate(vec4 q, vec3 v) { vec3 t = 2.0 * cross(q.yzw, v); return v + q.x * t + cross(q.yzw, t); }
void main() {
    worldNormal = rotate(turn, normal), tint = color;
    gl_Position = viewProjection * vec4(center + rotate(turn, corner), 1.0);
})";
const char* const kFragment = R"(#version 330 core
in vec3 worldNormal;
in vec3 tint;
out vec4 result;
void main() {
    vec3 n = normalize(worldNormal);
    float light = 0.35 + 0.55 * max(dot(n, normalize(vec3(0.4, 1.0, 0.3))), 0.0) + 0.15 * max(dot(n, normalize(vec3(-0.6, 0.2, -0.5))), 0.0);
    result = vec4(tint * light, 1.0);
})";

unsigned compile(const Gl& gl, unsigned kind, const char* source) {
    const unsigned shader = gl.createShader(kind);
    gl.shaderSource(shader, 1, &source, nullptr), gl.compileShader(shader);
    int ok = 0;
    gl.getShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        gl.getShaderInfoLog(shader, sizeof log, nullptr, log);
        throw std::runtime_error(std::string("шейдер: ") + log);
    }
    return shader;
}

unsigned program(const Gl& gl) {
    const unsigned p = gl.createProgram();
    gl.attachShader(p, compile(gl, GL_VERTEX_SHADER, kVertex)), gl.attachShader(p, compile(gl, GL_FRAGMENT_SHADER, kFragment)), gl.linkProgram(p);
    return p;
}

// Сетка выпуклой оболочки: грани веером треугольников (обход граней — против часовой стрелки снаружи), у вершины — нормаль
// грани.
// Шар и капсула: кольца по широте от низа до верха, у капсулы экватор дважды — внизу и вверху цилиндра; нормаль — от ядра.
std::vector<float> roundMeshOf(const kp::ShapeData& data) {
    constexpr int kRings = 12, kSides = 24;
    const float pi = 3.14159265f, r = float(data.radius), h = data.kind == kp::ShapeKind::Segment ? float(data.halfLength) : 0;
    std::vector<std::array<float, 3>> latitude; // синус, косинус широты, сдвиг по Y
    for (int k = 0; k <= kRings; ++k) {
        const float phi = pi * (float(k) / kRings - 0.5f);
        latitude.push_back({std::sin(phi), std::cos(phi), k < kRings / 2 ? -h : h});
        if (k == kRings / 2) latitude.back()[2] = -h, latitude.push_back({0, 1, h});
    }
    std::vector<float> mesh;
    const auto corner = [&](size_t ring, int side) {
        const float theta = 2 * pi * float(side) / kSides, n[3] = {latitude[ring][1] * std::cos(theta), latitude[ring][0], latitude[ring][1] * std::sin(theta)};
        mesh.insert(mesh.end(), {r * n[0], r * n[1] + latitude[ring][2], r * n[2], n[0], n[1], n[2]});
    };
    for (size_t ring = 0; ring + 1 < latitude.size(); ++ring)
        for (int side = 0; side < kSides; ++side)
            corner(ring, side), corner(ring + 1, side), corner(ring + 1, side + 1), corner(ring, side), corner(ring + 1, side + 1), corner(ring, side + 1);
    return mesh;
}

std::vector<float> meshOf(const kp::ConvexShape& shape) {
    if (!shape.hull()) return roundMeshOf(shape.data());
    const kp::HullView view = viewOf(*shape.hull());
    std::vector<float> mesh;
    for (int f = 0; f < view.faceCount; ++f) {
        const kp::HullFace& face = view.faces[f];
        const kp::Vector3 n = face.normal;
        for (int k = 1; k + 1 < face.count; ++k)
            for (const int corner : {0, k, k + 1}) {
                const kp::Vector3 v = view.vertices[view.loops[face.first + corner]];
                mesh.insert(mesh.end(), {float(v.x), float(v.y), float(v.z), float(n.x), float(n.y), float(n.z)});
            }
    }
    return mesh;
}

// Буферы экземпляров в порядке рисования: цвет (раз), центр и поворот куска (каждый кадр).
struct Instances {
    unsigned color = 0, center = 0, turn = 0;
};

void attribute(const Gl& gl, unsigned buffer, unsigned location, int size, int divisor, size_t first) {
    gl.bindBuffer(GL_ARRAY_BUFFER, buffer), gl.enableVertexAttribArray(location);
    const int stride = divisor ? size * int(sizeof(float)) : 6 * int(sizeof(float));
    const size_t offset = divisor ? first * size_t(size) * sizeof(float) : (location == 1 ? 3 * sizeof(float) : 0);
    gl.vertexAttribPointer(location, size, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(offset)), gl.vertexAttribDivisor(location, divisor);
}

// Набор экземпляров одной сетки: свой массив вершин смотрит в общие буферы экземпляров с места first.
struct Batch {
    unsigned array = 0;
    int vertices = 0;
    size_t first = 0, count = 0;
};

void bindBatch(const Gl& gl, const Batch& batch, unsigned mesh, const Instances& buffers) {
    gl.bindVertexArray(batch.array);
    attribute(gl, mesh, 0, 3, 0, 0), attribute(gl, mesh, 1, 3, 0, 0);
    attribute(gl, buffers.color, 2, 3, 1, batch.first), attribute(gl, buffers.center, 3, 3, 1, batch.first), attribute(gl, buffers.turn, 4, 4, 1, batch.first);
}

// Камера вокруг кучи: поворот мышью, приближение колесом, медленный облёт сам.
struct Camera {
    float yaw = 0.7f, pitch = 0.42f, distance = 19, target[3] = {0, 1.0f, 0};
    float farthest = 80; // дальше колесо не отводит, м
    double lastX = 0, lastY = 0;
    bool dragging = false, touched = false; // touched — мышью уже вращали: облёт сам больше не идёт
    bool holding = false; // левая кнопка нажата на теле: тянет его, вид не вращает
};

constexpr float kFieldOfView = 50 * 3.14159265f / 180;

// Глаз камеры и её оси: f — вперёд, s — вправо, u — вверх.
struct Basis {
    float eye[3], f[3], s[3], u[3];
};

Basis basisOf(const Camera& c) {
    Basis b{{c.target[0] + c.distance * std::cos(c.pitch) * std::sin(c.yaw), c.target[1] + c.distance * std::sin(c.pitch),
             c.target[2] + c.distance * std::cos(c.pitch) * std::cos(c.yaw)}, {}, {}, {}};
    for (int k = 0; k < 3; ++k) b.f[k] = c.target[k] - b.eye[k];
    const float fl = std::sqrt(b.f[0] * b.f[0] + b.f[1] * b.f[1] + b.f[2] * b.f[2]);
    for (float& v : b.f) v /= fl;
    b.s[0] = -b.f[2], b.s[1] = 0, b.s[2] = b.f[0]; // f × (0, 1, 0)
    const float sl = std::sqrt(b.s[0] * b.s[0] + b.s[2] * b.s[2]);
    for (float& v : b.s) v /= sl;
    b.u[0] = b.s[1] * b.f[2] - b.s[2] * b.f[1], b.u[1] = b.s[2] * b.f[0] - b.s[0] * b.f[2], b.u[2] = b.s[0] * b.f[1] - b.s[1] * b.f[0];
    return b;
}

void multiply(const float a[16], const float b[16], float out[16]) {
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r) {
            float sum = 0;
            for (int k = 0; k < 4; ++k) sum += a[k * 4 + r] * b[c * 4 + k];
            out[c * 4 + r] = sum;
        }
}

// Перспектива kFieldOfView и взгляд с камеры на цель, по столбцам (как ждёт OpenGL).
void viewProjection(const Camera& c, float aspect, float out[16]) {
    const Basis b = basisOf(c);
    const float *eye = b.eye, *f = b.f, *s = b.s, *u = b.u;
    const float view[16] = {s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0,
                            -(s[0] * eye[0] + s[1] * eye[1] + s[2] * eye[2]), -(u[0] * eye[0] + u[1] * eye[1] + u[2] * eye[2]), f[0] * eye[0] + f[1] * eye[1] + f[2] * eye[2], 1};
    const float t = 1 / std::tan(0.5f * kFieldOfView), nearPlane = 0.1f, farPlane = std::fmax(200.0f, 3 * c.farthest);
    const float projection[16] = {t / aspect, 0, 0, 0, 0, t, 0, 0, 0, 0, (farPlane + nearPlane) / (nearPlane - farPlane), -1,
                                  0, 0, 2 * farPlane * nearPlane / (nearPlane - farPlane), 0};
    multiply(projection, view, out);
}

// Мышь, как в окне процессора: правая кнопка или левая вне тела — поворот вида, средняя — сдвиг точки взгляда в плоскости экрана
// (сцена идёт за курсором); пока мышь не трогали — облёт.
void steer(GLFWwindow* window, Camera& c, float seconds) {
    double x, y;
    glfwGetCursorPos(window, &x, &y);
    const auto pressed = [&](int button) { return glfwGetMouseButton(window, button) == GLFW_PRESS; };
    const bool left = pressed(GLFW_MOUSE_BUTTON_LEFT), right = pressed(GLFW_MOUSE_BUTTON_RIGHT), middle = pressed(GLFW_MOUSE_BUTTON_MIDDLE);
    const float dx = float(x - c.lastX), dy = float(y - c.lastY);
    if (c.dragging && (right || (left && !c.holding))) c.yaw -= dx * 0.005f, c.pitch = std::fmax(0.05f, std::fmin(1.5f, c.pitch + dy * 0.005f));
    if (c.dragging && middle) {
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        const Basis b = basisOf(c);
        const float metres = 2 * c.distance * std::tan(0.5f * kFieldOfView) / float(height > 0 ? height : 1); // метров на пиксель у цели
        for (int k = 0; k < 3; ++k) c.target[k] += metres * (dy * b.u[k] - dx * b.s[k]);
    }
    c.touched = c.touched || left || right || middle;
    if (!c.touched) c.yaw += 0.08f * seconds;
    c.dragging = left || right || middle, c.lastX = x, c.lastY = y;
}

// Куда смотрит курсор (пиксели окна): ближайший к камере куб, центр которого ближе 7 см к лучу (куб дождя с ребром 10 см);
// мимо всех кубов — пол y = 0. false — луч не встречает ни куба, ни пола перед камерой.
// Луч от глаза через курсор: базис камеры и единичное направление d.
Basis rayOf(GLFWwindow* window, const Camera& c, const double cursor[2], float d[3]) {
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    const Basis b = basisOf(c);
    const float t = std::tan(0.5f * kFieldOfView), aspect = float(width) / float(height > 0 ? height : 1);
    const float x = float(2 * cursor[0] / width - 1) * t * aspect, y = float(1 - 2 * cursor[1] / height) * t;
    for (int k = 0; k < 3; ++k) d[k] = b.f[k] + x * b.s[k] + y * b.u[k];
    const float dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (int k = 0; k < 3; ++k) d[k] /= dl;
    return b;
}

// cube — номер куба под курсором, −1 — пол.
bool aim(GLFWwindow* window, const Camera& c, const double cursor[2], const std::vector<float>& position, size_t cubes, float point[3], int* cube = nullptr) {
    float d[3];
    const Basis b = rayOf(window, c, cursor, d);
    float along = d[1] < 0 ? -b.eye[1] / d[1] : -1; // до пола
    if (cube) *cube = -1;
    for (size_t i = 0; i < cubes; ++i) {
        const float e[3] = {position[3 * i] - b.eye[0], position[3 * i + 1] - b.eye[1], position[3 * i + 2] - b.eye[2]};
        const float s = e[0] * d[0] + e[1] * d[1] + e[2] * d[2];
        if (s <= 0 || (along >= 0 && s >= along) || e[0] * e[0] + e[1] * e[1] + e[2] * e[2] - s * s >= 0.07f * 0.07f) continue;
        along = s;
        if (cube) *cube = int(i);
    }
    for (int k = 0; k < 3; ++k) point[k] = b.eye[k] + along * d[k];
    return along > 0;
}

// Захват тела мышью, как в окне процессора (Viewer::grabAt): луч находит тело сцены и точку на нём, точка идёт за курсором в
// плоскости экрана на той же глубине. Тяга — мягкая связь точки, как b3MouseJoint у Box3D (5 Гц, затухание 0,7), импульсом
// раз за кадр: устойчива при любой массе и плече, сила пружины за кадр 1/60 с при частоте 8 Гц раскачивалась бы.
struct Grab {
    int body = -1;     // тело сцены; −1 — ничего не держим
    kp::Vector3 local; // точка захвата в осях тела, м
    float depth = 0;   // глубина точки вдоль взгляда, м
    kp::Body held;     // его масса и инерция — для импульса мыши
};

kp::Vector3 vectorOf(const float* v) { return {v[0], v[1], v[2]}; }
kp::Quaternion turnOf(const kp::gpu::CubeSystem::State& s) { return {s.orientation[0], s.orientation[1], s.orientation[2], s.orientation[3]}; }

// Тела сцены в нынешних позах; луч из глаза через курсор. Неподвижное тело и промах — не захват (вид вращается).
bool grabAt(GLFWwindow* window, const Camera& c, const double cursor[2], const std::vector<kp::Body>& scene, kp::gpu::CubeSystem& system, Grab& grab) {
    if (scene.empty()) return false;
    float d[3];
    const Basis b = rayOf(window, c, cursor, d);
    std::vector<kp::Body> bodies = scene;
    const std::vector<kp::gpu::CubeSystem::State>& states = system.bodies().states();
    for (size_t i = 0; i < bodies.size(); ++i) bodies[i].position = vectorOf(states[i].position), bodies[i].orientation = turnOf(states[i]);
    const kp::RayHit hit = kp::castRay(bodies, {vectorOf(b.eye), vectorOf(d)});
    if (!hit || bodies[size_t(hit.body)].isStatic()) return false;
    const kp::Body& held = bodies[size_t(hit.body)];
    grab = {hit.body, held.orientation.rotateInverse(hit.point - held.position), float(vectorOf(b.f).dot(hit.point - vectorOf(b.eye))), scene[size_t(hit.body)]};
    return true;
}

// Куб сцены из брусков (дождь) под курсором — ближайший к глазу (aim); точка захвата — на луче напротив его центра. Кубы — первые
// scene.cubes тел и кусков сцены.
bool grabCube(GLFWwindow* window, const Camera& c, const double cursor[2], const kp::gpu::scenes::Scene& scene, const std::vector<float>& position,
              kp::gpu::CubeSystem& system, Grab& grab) {
    float point[3], d[3];
    int cube = -1;
    if (!aim(window, c, cursor, position, scene.cubes, point, &cube) || cube < 0) return false;
    const kp::gpu::CubeSystem::State& s = system.bodies().states()[size_t(cube)];
    const kp::gpu::CubeSystem::Box& box = scene.boxes[size_t(cube)];
    const Basis b = rayOf(window, c, cursor, d);
    grab = {cube, turnOf(s).rotateInverse(vectorOf(point) - vectorOf(s.position)), float(vectorOf(b.f).dot(vectorOf(point) - vectorOf(b.eye))),
            kp::Body::box({box.half[0], box.half[1], box.half[2]}, box.density)};
    return true;
}

// Точка захвата идёт к цели под курсором на прежней глубине (mouseImpulse, CubeScenes.h).
void pull(GLFWwindow* window, const Camera& c, const double cursor[2], kp::gpu::CubeSystem& system, const Grab& grab, float h) {
    float d[3];
    const Basis b = rayOf(window, c, cursor, d);
    const kp::Vector3 target = vectorOf(b.eye) + kp::Real(grab.depth / vectorOf(b.f).dot(vectorOf(d))) * vectorOf(d);
    system.bodies().applyImpulse(grab.body, kp::gpu::scenes::mouseImpulse(system, grab.body, grab.held, grab.local, target, h));
}

void onScroll(GLFWwindow* window, double, double dy) {
    Camera& c = *static_cast<Camera*>(glfwGetWindowUserPointer(window));
    c.distance = std::fmax(2.0f, std::fmin(c.farthest, c.distance * float(std::pow(0.9, dy))));
}

// Дождь в ящик: зазор между слоями растёт в lift раз (1 — как в замере); KP_SCENE=shapes — сложные тела, chains — цепи;
// KP_RIGID_PAIRS=пар — жёсткое решение островов не больше стольких пар (Settings::rigidPairs). Покоящиеся острова спят, как в
// редакторе (порог Box3D, 5 см/с); KP_NO_SLEEP=1 — без сна: каждый кадр считается всё. У куч — вязкое затухание 0,1 1/с, как у
// окна процессора (KP_DAMPING=1/с — своё, 0 — без него): зацепившиеся тела качаются маятником без потерь и не дают куче уснуть.
void setUp(kp::gpu::scenes::Scene& scene, int substeps, float hertz, float damping) {
    scene.settings.substeps = substeps, scene.settings.contactHertz = hertz, scene.settings.staticHertz = 2 * hertz;
    scene.settings.shockPropagation = std::getenv("KP_SHOCK") != nullptr;
    if (const char* rigid = std::getenv("KP_RIGID_PAIRS")) scene.settings.rigidPairs = std::atoi(rigid);
    scene.settings.sleepSpeed = std::getenv("KP_NO_SLEEP") ? 0 : 0.05f;
    const char* given = std::getenv("KP_DAMPING");
    scene.settings.damping = given ? float(std::atof(given)) : damping;
}

kp::gpu::scenes::Scene showScene(int count, int layers, int substeps, float lift, float hertz) {
    const char* kind = std::getenv("KP_SCENE");
    const auto is = [&](const char* name) { return kind && std::strcmp(kind, name) == 0; };
    using namespace kp::gpu::scenes;
    Scene scene = is("chains") ? chains(count) : is("cars") ? cars(count) : is("forces") ? forces(count) : is("shapes") ? shapes(count, layers) : rain(count, layers, 30);
    liftLayers(scene, lift);
    setUp(scene, substeps, hertz, is("chains") || is("cars") || is("forces") ? 0 : 0.1f);
    return scene;
}

// Номер штатной сцены по ключу; −1 — такой нет.
int standardIndex(const char* key) {
    const std::vector<StandardScene>& all = standardScenes();
    for (size_t i = 0; key && i < all.size(); ++i)
        if (std::strcmp(all[i].key, key) == 0) return int(i);
    return -1;
}

// Штатная сцена в массовом режиме: тела и сочленения мира, ведомые тела — движимые извне; затухание — как у окна процессора.
kp::gpu::scenes::Scene standardScene(const StandardScene& shown, int substeps, float hertz) {
    kp::gpu::scenes::Scene scene = kp::gpu::scenes::sceneOf(shown.build());
    setUp(scene, substeps, hertz, 0.1f);
    return scene;
}

// Камера для сцены шире обычного вида (поле машинок): отъезжает на полтора наибольших удаления куска от отвесной оси сцены и
// смотрит круче — поле видно целиком.
void fit(Camera& camera, const std::vector<float>& position) {
    float reach = 0;
    for (size_t i = 0; i + 2 < position.size(); i += 3) reach = std::fmax(reach, std::hypot(position[i], position[i + 2]));
    if (1.5f * reach <= camera.distance) return;
    camera.distance = 1.5f * reach, camera.pitch = 0.9f, camera.farthest = std::fmax(camera.farthest, 2 * camera.distance);
}

// Время кадра, мс: физика, чтение поз, рисование; в заголовок — средние раз в полсекунды и сколько тел спит.
struct Timing {
    double physics = 0, poses = 0, draw = 0, frames = 0;
    Clock::time_point since = Clock::now();
};

// Заголовок раз в полсекунды: сцена, тела, кадров в секунду, мс частей кадра и что задаёт темп (paceOf, FrameRate.h).
void title(GLFWwindow* window, Timing& t, kp::gpu::CubeSystem& system, const char* scene, size_t cubes, int substeps, int hertz) {
    const double seconds = std::chrono::duration<double>(Clock::now() - t.since).count();
    if (seconds < 0.5) return;
    const std::vector<kp::gpu::CubeSystem::State>& states = system.bodies().states();
    const auto asleep = std::count_if(states.begin(), states.end(), [](const kp::gpu::CubeSystem::State& s) { return s.asleep; });
    char text[768];
    const double physics = t.physics / t.frames, poses = t.poses / t.frames, draw = t.draw / t.frames, rate = t.frames / seconds;
    std::snprintf(text, sizeof text, "kinetica, %s, %s: %zu тел (спит %d), %d подшагов — %.0f кадров/с: физика %.1f мс + позы %.1f мс + рисование %.1f мс на кадр, %s (левая на теле — тянуть, вне тела — вращать, R — заново, N/P — следующая/прежняя сцена)",
                  system.deviceName().c_str(), scene, cubes, int(asleep), substeps, rate, physics, poses, draw, paceOf(rate, physics + poses, draw, hertz).c_str());
    glfwSetWindowTitle(window, text);
    t = Timing{};
}

double since(Clock::time_point& mark) {
    const Clock::time_point now = Clock::now();
    const double ms = std::chrono::duration<double, std::milli>(now - mark).count();
    mark = now;
    return ms;
}

// Рисующая часть: программа, буферы экземпляров, наборы по сеткам. Рисуются куски подвижных тел и пол — первый кусок
// неподвижных (стенки — нет); order — их номера на карте в порядке рисования, подряд по сеткам.
struct Renderer {
    Gl gl;
    unsigned program = 0;
    int viewProjection = -1;
    Instances buffers;
    std::vector<Batch> batches;
    std::vector<unsigned> meshes; // буферы вершин наборов
    std::vector<int> order;
    size_t cubes = 0; // кусков подвижных тел — для прицела
};

// Смена сцены: объекты OpenGL прежней — обратно.
void release(const Renderer& r) {
    const unsigned instances[] = {r.buffers.color, r.buffers.center, r.buffers.turn};
    r.gl.deleteBuffers(3, instances), r.gl.deleteBuffers(GLsizei(r.meshes.size()), r.meshes.data()), r.gl.deleteProgram(r.program);
    for (const Batch& batch : r.batches) r.gl.deleteVertexArrays(1, &batch.array);
}

// Цвет куска: пол серый, тела — по номеру тела из тёплого ряда.
void colorOf(int piece, const CubeSystem& system, std::vector<float>& colors) {
    static const float palette[6][3] = {{0.92f, 0.52f, 0.22f}, {0.85f, 0.33f, 0.28f}, {0.95f, 0.72f, 0.30f}, {0.55f, 0.62f, 0.85f}, {0.45f, 0.72f, 0.55f}, {0.78f, 0.55f, 0.80f}};
    const float* c = palette[unsigned(system.pieceBodies()[size_t(piece)]) * 2654435761u % 6];
    if (piece >= system.dynamicPieces()) colors.insert(colors.end(), {0.62f, 0.64f, 0.68f});
    else colors.insert(colors.end(), c, c + 3);
}

Renderer makeRenderer(const CubeSystem& system) {
    Renderer r{loadGl()};
    r.program = program(r.gl), r.viewProjection = r.gl.getUniformLocation(r.program, "viewProjection"), r.cubes = size_t(system.dynamicPieces());
    std::map<const kp::ConvexShape*, std::vector<int>> groups; // куски по формам
    for (int p = 0; p <= system.dynamicPieces(); ++p) groups[system.pieceShapes()[size_t(p)].get()].push_back(p);
    unsigned ids[3];
    r.gl.genBuffers(3, ids);
    r.buffers = {ids[0], ids[1], ids[2]};
    std::vector<float> colors;
    for (const auto& [shape, pieces] : groups) {
        const std::vector<float> mesh = meshOf(*shape);
        Batch batch{0, int(mesh.size() / 6), r.order.size(), pieces.size()};
        unsigned vertices;
        r.gl.genBuffers(1, &vertices), r.gl.genVertexArrays(1, &batch.array);
        r.gl.bindBuffer(GL_ARRAY_BUFFER, vertices), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(mesh.size() * sizeof(float)), mesh.data(), GL_STATIC_DRAW);
        bindBatch(r.gl, batch, vertices, r.buffers), r.batches.push_back(batch), r.meshes.push_back(vertices);
        for (const int p : pieces) r.order.push_back(p), colorOf(p, system, colors);
    }
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.color), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(colors.size() * sizeof(float)), colors.data(), GL_STATIC_DRAW);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.center), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(r.order.size() * 3 * sizeof(float)), nullptr, GL_DYNAMIC_DRAW);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.turn), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(r.order.size() * 4 * sizeof(float)), nullptr, GL_DYNAMIC_DRAW);
    return r;
}

// Позы кусков — в порядке рисования, в буферы экземпляров; затем набор за набором.
void draw(const Renderer& r, GLFWwindow* window, const Camera& camera, const std::vector<float>& position, const std::vector<float>& orientation) {
    int width, height;
    glfwGetFramebufferSize(window, &width, &height);
    glViewport(0, 0, width, height), glClearColor(0.07f, 0.07f, 0.07f, 1), glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    static std::vector<float> centers, turns; // кадр за кадром одного размера: память не освобождается
    centers.resize(3 * r.order.size()), turns.resize(4 * r.order.size());
    for (size_t k = 0; k < r.order.size(); ++k)
        std::memcpy(&centers[3 * k], &position[3 * size_t(r.order[k])], 3 * sizeof(float)), std::memcpy(&turns[4 * k], &orientation[4 * size_t(r.order[k])], 4 * sizeof(float));
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.center), r.gl.bufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(centers.size() * sizeof(float)), centers.data());
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.turn), r.gl.bufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(turns.size() * sizeof(float)), turns.data());
    float matrix[16];
    viewProjection(camera, float(width) / float(height > 0 ? height : 1), matrix);
    r.gl.useProgram(r.program), r.gl.uniformMatrix4fv(r.viewProjection, 1, GL_FALSE, matrix);
    for (const Batch& batch : r.batches) r.gl.bindVertexArray(batch.array), r.gl.drawArraysInstanced(GL_TRIANGLES, 0, batch.vertices, GLsizei(batch.count));
}

GLFWwindow* openWindow(bool paced) {
    if (!glfwInit()) throw std::runtime_error("GLFW не запустился");
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3), glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3), glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* window = glfwCreateWindow(1600, 900, "kinetica, карта", nullptr, nullptr);
    if (!window) throw std::runtime_error("окно OpenGL 3.3 не создалось");
    glfwMakeContextCurrent(window), glfwSwapInterval(paced ? 1 : 0); // presentFrame: не чаще экрана; цена физики — в заголовке
    glEnable(GL_DEPTH_TEST), glEnable(GL_MULTISAMPLE);
    return window;
}

// Запись для документации (KP_RECORD, KP_FRAMES, KP_BLAST — в начале файла); -1 — без предела кадров, без взрыва.
struct Recording {
    std::string prefix; // пусто — кадры не пишутся
    int frames = -1, blast = -1;

    // Кадр взрыва: курсор — посреди окна, как щелчок в центр вида.
    bool centre(GLFWwindow* window, int number, double cursor[2]) const {
        if (number != blast) return false;
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        cursor[0] = 0.5 * width, cursor[1] = 0.5 * height;
        return true;
    }

    void keep(int number, int width, int height) const {
        if (prefix.empty()) return;
        char name[16];
        std::snprintf(name, sizeof name, "-%04d.ppm", number + 1);
        saveScreenshot(prefix + name, width, height);
    }
};

Recording recordingOf() {
    const auto number = [](const char* key) { const char* v = std::getenv(key); return v ? std::atoi(v) : -1; };
    const char* prefix = std::getenv("KP_RECORD");
    return {prefix ? prefix : "", number("KP_FRAMES"), number("KP_BLAST")};
}

// Показываемая сцена: что считается, номер штатной сцены (−1 — своя сцена gpu-show) и имя в заголовке.
struct Shown {
    kp::gpu::scenes::Scene scene;
    std::unique_ptr<kp::gpu::CubeSystem> system;
    int standard = -1;
    std::string name;
};

// Штатная сцена с номера from и дальше по кругу шагом way (+1 — вперёд, −1 — назад) — первая, которую массовый режим берёт;
// false — ни одна.
bool showStandard(Shown& shown, int from, int substeps, float hertz, int way = 1) {
    const std::vector<StandardScene>& all = standardScenes();
    const int count = int(all.size());
    for (int k = 0; k < count; ++k) {
        const int index = ((from + way * k) % count + count) % count;
        const StandardScene& next = all[size_t(index)];
        try {
            kp::gpu::scenes::Scene scene = standardScene(next, substeps, hertz);
            shown.system = kp::gpu::scenes::systemOf(scene), shown.scene = std::move(scene);
            shown.standard = index, shown.name = next.key;
            return true;
        } catch (const std::exception& e) {
            std::fprintf(stderr, "gpu-show: сцена %s — %s\n", next.key, e.what());
        }
    }
    return false;
}

Shown firstShown(int count, int substeps, int layers, float lift, float hertz) {
    Shown shown;
    const char* kind = std::getenv("KP_SCENE");
    const int standard = standardIndex(kind);
    if (standard >= 0 && showStandard(shown, standard, substeps, hertz)) return shown;
    shown.scene = showScene(count, layers, substeps, lift, hertz), shown.system = kp::gpu::scenes::systemOf(shown.scene), shown.name = kind ? kind : "rain";
    return shown;
}

// Вид штатной сцены — как в окне процессора; у своей сцены — облёт всей сцены (fit).
void look(Camera& camera, const Shown& shown, const std::vector<float>& position) {
    if (shown.standard < 0) return fit(camera, position);
    const StandardScene& scene = standardScenes()[size_t(shown.standard)];
    camera.target[0] = float(scene.lookAt.x), camera.target[1] = float(scene.lookAt.y), camera.target[2] = float(scene.lookAt.z);
    camera.distance = float(scene.distance);
}

void run(int count, int substeps, int layers, float lift, float hertz) {
    const Recording recording = recordingOf();
    const bool paced = recording.prefix.empty() && recording.frames < 0;
    GLFWwindow* window = openWindow(paced);
#ifdef _WIN32
    const int screenHertz = 60; // вывод через GDI идёт по 1/60 с (presentFrame)
#else
    const GLFWvidmode* screen = glfwGetVideoMode(glfwGetPrimaryMonitor());
    const int screenHertz = screen ? screen->refreshRate : 60;
#endif
    Shown shown = firstShown(count, substeps, layers, lift, hertz);
    Renderer renderer = makeRenderer(*shown.system);
    Camera camera;
    glfwSetWindowUserPointer(window, &camera), glfwSetScrollCallback(window, onScroll);
    std::vector<float> position, orientation;
    shown.system->poses(position, orientation), look(camera, shown, position);
    Timing timing;
    bool heldN = false, heldP = false, heldE = false;
    Grab grab;
    int number = 0; // номер кадра сцены: с начала или с кнопки R
    for (Clock::time_point mark = Clock::now(), frame = mark; !glfwWindowShouldClose(window) && number != recording.frames; ++number, mark = Clock::now()) { // заголовок — вне замеров
        if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) shown.system = kp::gpu::scenes::systemOf(shown.scene), number = 0, camera.holding = false;
        const bool pressedN = glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS, pressedP = glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS;
        const int way = pressedN && !heldN ? 1 : pressedP && !heldP ? -1 : 0;
        if (way != 0 && showStandard(shown, shown.standard + way, substeps, hertz, way))
            release(renderer), renderer = makeRenderer(*shown.system), grab = {}, camera.holding = false, shown.system->poses(position, orientation), look(camera, shown, position), number = 0;
        heldN = pressedN, heldP = pressedP;
        kp::gpu::CubeSystem& system = *shown.system;
        if (shown.scene.everyFrame) shown.scene.everyFrame(system, number);
        double cursor[2];
        glfwGetCursorPos(window, &cursor[0], &cursor[1]);
        const bool left = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        if (left && !camera.dragging)
            camera.holding = shown.scene.bodies.empty() ? grabCube(window, camera, cursor, shown.scene, position, system, grab) : grabAt(window, camera, cursor, shown.scene.bodies, system, grab);
        if (left && camera.holding) pull(window, camera, cursor, system, grab, 1.0f / 60);
        const bool pressedE = glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS, fire = (pressedE && !heldE) || recording.centre(window, number, cursor);
        heldE = pressedE;
        system.step(1.0f / 60), system.finish(), timing.physics += since(mark);
        system.poses(position, orientation), timing.poses += since(mark);
        float point[3];
        const float seconds = recording.prefix.empty() ? float(since(frame) / 1000) : 1.0f / 60;
        steer(window, camera, seconds);
        if (fire && aim(window, camera, cursor, position, renderer.cubes, point))
            system.bodies().blast({point[0], point[1], point[2]}, 1.5, 8);
        draw(renderer, window, camera, position, orientation);
        int width, height;
        glfwGetFramebufferSize(window, &width, &height);
        glFinish(), recording.keep(number, width, height), timing.draw += since(mark); // с работой карты; ожидание экрана — в presentFrame
        presentFrame(window, true, width, height, paced);
        glfwPollEvents(), ++timing.frames;
        title(window, timing, system, shown.name.c_str(), shown.scene.cubes, substeps, screenHertz);
    }
    glfwTerminate();
}

} // namespace

int main(int argc, char** argv) {
    try {
        run(argc > 1 ? std::atoi(argv[1]) : 100000, argc > 2 ? std::atoi(argv[2]) : 8, argc > 3 ? std::atoi(argv[3]) : 10, argc > 4 ? float(std::atof(argv[4])) : 1,
            argc > 5 ? float(std::atof(argv[5])) : 60);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "gpu-show: %s\n", e.what());
        return 1;
    }
    return 0;
}
