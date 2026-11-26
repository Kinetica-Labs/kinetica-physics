// Окно массового режима M2: дождь кубов на карте (CubeSystem) и рисование всех кубов одним вызовом OpenGL 3.3 — экземпляры: одна
// сетка куба, у каждого экземпляра свои полуразмеры, центр и поворот. Позы читаются с карты каждый кадр (28 Б на тело). В
// заголовке окна — честные числа: физика, чтение поз, рисование, кадров в секунду.
// Кадр выводится через GDI (GdiPresent вьювера): у карты стенда нет монитора, и кадр SwapBuffers до рабочего стола, который
// смотрят удалённо, не доходит — окно стоит белым при исправном рисовании.
// Аргументы: число кубов [подшагов [слоёв [подъёма [частоты контакта, Гц]]]] — по умолчанию как в замере gpu-cubes 100000 300 8
// 10 60: 100 000 кубов, 8 подшагов, 10 слоёв, подъём 1, 60 Гц — решётка с зазором 3 см оседает колоннами, каждая колонна —
// малый остров. При 4 подшагах и 30 Гц (Box3D по умолчанию) колонны со сдвигом 5 мм валятся в кучу, и физика втрое дольше. Подъём 3 — слои втрое выше:
// кубы падают и смешиваются в сплошную кучу (пар на куб втрое больше, острова большие — медленный путь проходами по карте).
// Стенки ящика не рисуются, чтобы не закрывать вид. Перетаскивание левой кнопкой — вращать, колесо — ближе, щелчок левой (без
// сдвига) или правой кнопкой — взрыв у куба под курсором (CubeSystem::blast), R — заново.

#define GLFW_INCLUDE_GLEXT
#include <GLFW/glfw3.h>

#include "CubeScenes.h"
#include "GdiPresent.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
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
    PFNGLUNIFORM3FPROC uniform3f;
    PFNGLDRAWARRAYSINSTANCEDPROC drawArraysInstanced;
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
    load(g.uniform3f, "glUniform3f"), load(g.drawArraysInstanced, "glDrawArraysInstanced");
    return g;
}

// Вершина: угол куба (±1) × полуразмеры, повёрнутый кватернионом тела (w, x, y, z), плюс центр; свет — два направления.
const char* const kVertex = R"(#version 330 core
layout(location = 0) in vec3 corner;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 extent; // не half: в GLSL это зарезервированное слово (Mesa отказывает)
layout(location = 3) in vec3 center;
layout(location = 4) in vec4 turn;
uniform mat4 viewProjection;
out vec3 worldNormal;
out float tint;
vec3 rotate(vec4 q, vec3 v) { vec3 t = 2.0 * cross(q.yzw, v); return v + q.x * t + cross(q.yzw, t); }
void main() {
    worldNormal = rotate(turn, normal);
    tint = 0.82 + 0.18 * fract(sin(float(gl_InstanceID) * 12.9898) * 43758.5453);
    gl_Position = viewProjection * vec4(center + rotate(turn, corner * extent), 1.0);
})";
const char* const kFragment = R"(#version 330 core
in vec3 worldNormal;
in float tint;
uniform vec3 color;
out vec4 result;
void main() {
    vec3 n = normalize(worldNormal);
    float light = 0.35 + 0.55 * max(dot(n, normalize(vec3(0.4, 1.0, 0.3))), 0.0) + 0.15 * max(dot(n, normalize(vec3(-0.6, 0.2, -0.5))), 0.0);
    result = vec4(color * tint * light, 1.0);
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

// Сетка куба: 36 вершин (6 граней × 2 треугольника), у каждой — угол (±1) и нормаль.
std::vector<float> cubeMesh() {
    const float corners[6][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, -1}, {1, 1}, {-1, 1}};
    std::vector<float> mesh;
    for (int axis = 0; axis < 3; ++axis)
        for (const float sign : {-1.0f, 1.0f})
            for (const auto& c : corners) {
                float p[3], n[3] = {0, 0, 0};
                p[axis] = sign, p[(axis + 1) % 3] = c[0], p[(axis + 2) % 3] = c[1], n[axis] = sign;
                mesh.insert(mesh.end(), {p[0], p[1], p[2], n[0], n[1], n[2]});
            }
    return mesh;
}

// Буферы экземпляров: полуразмеры (раз), центры и повороты (каждый кадр). first — с какого тела рисует этот набор.
struct Instances {
    unsigned array = 0, half = 0, center = 0, turn = 0;
};

void attribute(const Gl& gl, unsigned buffer, unsigned location, int size, int divisor, size_t first) {
    gl.bindBuffer(GL_ARRAY_BUFFER, buffer), gl.enableVertexAttribArray(location);
    const int stride = divisor ? size * int(sizeof(float)) : 6 * int(sizeof(float));
    const size_t offset = divisor ? first * size_t(size) * sizeof(float) : (location == 1 ? 3 * sizeof(float) : 0);
    gl.vertexAttribPointer(location, size, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(offset)), gl.vertexAttribDivisor(location, divisor);
}

void bindSet(const Gl& gl, unsigned array, unsigned mesh, const Instances& buffers, size_t first) {
    gl.bindVertexArray(array);
    attribute(gl, mesh, 0, 3, 0, 0), attribute(gl, mesh, 1, 3, 0, 0);
    attribute(gl, buffers.half, 2, 3, 1, first), attribute(gl, buffers.center, 3, 3, 1, first), attribute(gl, buffers.turn, 4, 4, 1, first);
}

// Камера вокруг кучи: поворот мышью, приближение колесом, медленный облёт сам.
struct Camera {
    float yaw = 0.7f, pitch = 0.42f, distance = 19, target[3] = {0, 1.0f, 0};
    double lastX = 0, lastY = 0, pressX = 0, pressY = 0;
    bool dragging = false, rightDown = false, touched = false; // touched — мышью уже вращали: облёт сам больше не идёт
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
    const float t = 1 / std::tan(0.5f * kFieldOfView), nearPlane = 0.1f, farPlane = 200;
    const float projection[16] = {t / aspect, 0, 0, 0, 0, t, 0, 0, 0, 0, (farPlane + nearPlane) / (nearPlane - farPlane), -1,
                                  0, 0, 2 * farPlane * nearPlane / (nearPlane - farPlane), 0};
    multiply(projection, view, out);
}

// Мышь: перетаскивание левой кнопкой — поворот вида; щелчок левой (сдвиг меньше 4 пикселей) или правой — ответ true, курсор — в
// click.
bool steer(GLFWwindow* window, Camera& c, float seconds, double click[2]) {
    double x, y;
    glfwGetCursorPos(window, &x, &y);
    const bool left = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS, right = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    if (left && !c.dragging) c.pressX = x, c.pressY = y;
    if (left && c.dragging) c.yaw -= float(x - c.lastX) * 0.005f, c.pitch = std::fmax(0.05f, std::fmin(1.5f, c.pitch + float(y - c.lastY) * 0.005f));
    c.touched = c.touched || left || right;
    if (!c.touched) c.yaw += 0.08f * seconds;
    const bool clicked = (!left && c.dragging && std::hypot(x - c.pressX, y - c.pressY) < 4) || (right && !c.rightDown);
    c.dragging = left, c.rightDown = right, c.lastX = x, c.lastY = y, click[0] = x, click[1] = y;
    return clicked;
}

// Куда смотрит курсор (пиксели окна): ближайший к камере куб, центр которого ближе 7 см к лучу (куб дождя с ребром 10 см);
// мимо всех кубов — пол y = 0. false — луч не встречает ни куба, ни пола перед камерой.
bool aim(GLFWwindow* window, const Camera& c, const double cursor[2], const std::vector<float>& position, size_t cubes, float point[3]) {
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    const Basis b = basisOf(c);
    const float t = std::tan(0.5f * kFieldOfView), aspect = float(width) / float(height > 0 ? height : 1);
    const float x = float(2 * cursor[0] / width - 1) * t * aspect, y = float(1 - 2 * cursor[1] / height) * t;
    float d[3];
    for (int k = 0; k < 3; ++k) d[k] = b.f[k] + x * b.s[k] + y * b.u[k];
    const float dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (float& v : d) v /= dl;
    float along = d[1] < 0 ? -b.eye[1] / d[1] : -1; // до пола
    for (size_t i = 0; i < cubes; ++i) {
        const float e[3] = {position[3 * i] - b.eye[0], position[3 * i + 1] - b.eye[1], position[3 * i + 2] - b.eye[2]};
        const float s = e[0] * d[0] + e[1] * d[1] + e[2] * d[2];
        if (s > 0 && (along < 0 || s < along) && e[0] * e[0] + e[1] * e[1] + e[2] * e[2] - s * s < 0.07f * 0.07f) along = s;
    }
    for (int k = 0; k < 3; ++k) point[k] = b.eye[k] + along * d[k];
    return along > 0;
}

void onScroll(GLFWwindow* window, double, double dy) {
    Camera& c = *static_cast<Camera*>(glfwGetWindowUserPointer(window));
    c.distance = std::fmax(2.0f, std::fmin(80.0f, c.distance * float(std::pow(0.9, dy))));
}

// Дождь в ящик: зазор между слоями растёт в lift раз (1 — как в замере).
kp::gpu::scenes::Scene showScene(int cubes, int layers, int substeps, float lift, float hertz) {
    kp::gpu::scenes::Scene scene = kp::gpu::scenes::rain(cubes, layers);
    for (size_t i = 0; i < scene.cubes; ++i) scene.boxes[i].position[1] = 0.06f + lift * (scene.boxes[i].position[1] - 0.06f);
    scene.settings.substeps = substeps, scene.settings.contactHertz = hertz;
    return scene;
}

// Время кадра, мс: физика, чтение поз, рисование; в заголовок — средние раз в полсекунды.
struct Timing {
    double physics = 0, poses = 0, draw = 0, frames = 0;
    Clock::time_point since = Clock::now();
};

void title(GLFWwindow* window, Timing& t, size_t cubes, int substeps) {
    const double seconds = std::chrono::duration<double>(Clock::now() - t.since).count();
    if (seconds < 0.5) return;
    char text[320];
    std::snprintf(text, sizeof text, "kinetica, карта: %zu кубов, %d подшагов — физика %.1f мс, позы %.1f мс, рисование %.1f мс — %.0f кадров/с (щелчок — взрыв, R — заново)",
                  cubes, substeps, t.physics / t.frames, t.poses / t.frames, t.draw / t.frames, t.frames / seconds);
    glfwSetWindowTitle(window, text);
    t = Timing{};
}

double since(Clock::time_point& mark) {
    const Clock::time_point now = Clock::now();
    const double ms = std::chrono::duration<double, std::milli>(now - mark).count();
    mark = now;
    return ms;
}

// Рисующая часть: программа, сетка, буферы экземпляров, два набора — кубы и пол (стенки не рисуются).
struct Renderer {
    Gl gl;
    unsigned program = 0, mesh = 0, cubeSet = 0, floorSet = 0;
    int viewProjection = -1, color = -1;
    Instances buffers;
    size_t cubes = 0;
};

Renderer makeRenderer(const CubeSystem& system) {
    Renderer r{loadGl()};
    r.program = program(r.gl), r.viewProjection = r.gl.getUniformLocation(r.program, "viewProjection"), r.color = r.gl.getUniformLocation(r.program, "color");
    const std::vector<float> mesh = cubeMesh(), half = system.halfExtents();
    unsigned ids[4];
    r.gl.genBuffers(4, ids);
    r.mesh = ids[0], r.buffers = {0, ids[1], ids[2], ids[3]}, r.cubes = size_t(system.dynamicCount());
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.mesh), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(mesh.size() * sizeof(float)), mesh.data(), GL_STATIC_DRAW);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.half), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(half.size() * sizeof(float)), half.data(), GL_STATIC_DRAW);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.center), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(half.size() * sizeof(float)), nullptr, GL_DYNAMIC_DRAW);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.turn), r.gl.bufferData(GL_ARRAY_BUFFER, GLsizeiptr(half.size() / 3 * 4 * sizeof(float)), nullptr, GL_DYNAMIC_DRAW);
    unsigned arrays[2];
    r.gl.genVertexArrays(2, arrays);
    r.cubeSet = arrays[0], r.floorSet = arrays[1];
    bindSet(r.gl, r.cubeSet, r.mesh, r.buffers, 0), bindSet(r.gl, r.floorSet, r.mesh, r.buffers, r.cubes); // пол — первое неподвижное тело
    return r;
}

void draw(const Renderer& r, GLFWwindow* window, const Camera& camera, const std::vector<float>& position, const std::vector<float>& orientation) {
    int width, height;
    glfwGetFramebufferSize(window, &width, &height);
    glViewport(0, 0, width, height), glClearColor(0.93f, 0.94f, 0.96f, 1), glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.center), r.gl.bufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(position.size() * sizeof(float)), position.data());
    r.gl.bindBuffer(GL_ARRAY_BUFFER, r.buffers.turn), r.gl.bufferSubData(GL_ARRAY_BUFFER, 0, GLsizeiptr(orientation.size() * sizeof(float)), orientation.data());
    float matrix[16];
    viewProjection(camera, float(width) / float(height > 0 ? height : 1), matrix);
    r.gl.useProgram(r.program), r.gl.uniformMatrix4fv(r.viewProjection, 1, GL_FALSE, matrix);
    r.gl.uniform3f(r.color, 0.92f, 0.52f, 0.22f), r.gl.bindVertexArray(r.cubeSet), r.gl.drawArraysInstanced(GL_TRIANGLES, 0, 36, GLsizei(r.cubes));
    r.gl.uniform3f(r.color, 0.62f, 0.64f, 0.68f), r.gl.bindVertexArray(r.floorSet), r.gl.drawArraysInstanced(GL_TRIANGLES, 0, 36, 1);
}

GLFWwindow* openWindow() {
    if (!glfwInit()) throw std::runtime_error("GLFW не запустился");
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3), glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3), glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* window = glfwCreateWindow(1600, 900, "kinetica, карта", nullptr, nullptr);
    if (!window) throw std::runtime_error("окно OpenGL 3.3 не создалось");
    glfwMakeContextCurrent(window), glfwSwapInterval(0); // темп задаёт физика: в заголовке — сколько кадров она даёт
    glEnable(GL_DEPTH_TEST), glEnable(GL_MULTISAMPLE);
    return window;
}

void run(int cubes, int substeps, int layers, float lift, float hertz) {
    GLFWwindow* window = openWindow();
    const kp::gpu::scenes::Scene scene = showScene(cubes, layers, substeps, lift, hertz);
    auto system = std::make_unique<CubeSystem>(scene.boxes, scene.settings);
    const Renderer renderer = makeRenderer(*system);
    Camera camera;
    glfwSetWindowUserPointer(window, &camera), glfwSetScrollCallback(window, onScroll);
    std::vector<float> position, orientation;
    Timing timing;
    for (Clock::time_point mark = Clock::now(), frame = mark; !glfwWindowShouldClose(window);) {
        if (glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) system = std::make_unique<CubeSystem>(scene.boxes, scene.settings);
        system->step(1.0f / 60), system->finish(), timing.physics += since(mark);
        system->poses(position, orientation), timing.poses += since(mark);
        double cursor[2];
        float point[3];
        if (steer(window, camera, float(since(frame) / 1000), cursor) && aim(window, camera, cursor, position, scene.cubes, point))
            system->blast(point, 1.5f, 8.0f);
        draw(renderer, window, camera, position, orientation);
        int width, height;
        glfwGetFramebufferSize(window, &width, &height);
        if (!presentThroughGdi(window, width, height)) glfwSwapBuffers(window);
        glfwPollEvents(), timing.draw += since(mark), ++timing.frames;
        title(window, timing, scene.cubes, substeps);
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
