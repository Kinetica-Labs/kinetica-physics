// Окно просмотра: сцены движка в реальном времени на OpenGL.
//
//   viewer [--scene имя|номер] [--step exact|realtime] [--substeps N] [--measured 1]
//          [--frames N] [--screenshot файл.ppm] [--record префикс]
//
// Управление — на панели и клавишами: 1–9 — сцена, пробел — пауза, → — один шаг, R — сцена заново, E — взрыв под
// курсором, T — состояние мира в консоль, Esc — выход. Левая кнопка мыши тянет тело, мимо тел и правая — вращают
// камеру, средняя — сдвигает сцену, колесо — приближает. С --frames окно закрывается после N кадров; --screenshot
// сохраняет последний, --record — каждый (префикс-0001.ppm, …). KP_THREADS — потоков физики, по умолчанию не больше
// восьми.

#include "FrameRate.hpp"
#include "GlRenderer.hpp"
#include "Screenshot.hpp"
#include "Panel.hpp"
#include "PlaybackClock.hpp"
#include "scenes/StepChoice.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl2.h>
#include "threads/WorkerPool.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>

#ifdef __linux__
#include <sys/syscall.h>
#include <unistd.h>
#endif

using namespace kp;

namespace {

struct WindowInput {
    Viewer& viewer;
    double x = 0, y = 0, previousX = 0, previousY = 0;
    bool orbitWithLeft = false;
};

WindowInput& inputOf(GLFWwindow* window) { return *static_cast<WindowInput*>(glfwGetWindowUserPointer(window)); }

VehicleInput driveInput(GLFWwindow* window) {
    if (ImGui::GetIO().WantCaptureKeyboard || !glfwGetWindowAttrib(window, GLFW_FOCUSED)) return {};
    const auto down = [&](int key) { return int(glfwGetKey(window, key) == GLFW_PRESS); };
    return {4 * Real(down(GLFW_KEY_W) - down(GLFW_KEY_S)), Real(.45) * (down(GLFW_KEY_D) - down(GLFW_KEY_A))};
}

Vector3 cursorRay(const WindowInput& input, int width, int height) {
    return input.viewer.camera.ray(input.x - kPanelWidth, input.y, std::max(1, width - kPanelWidth), height);
}

void explodeUnderCursor(GLFWwindow* window) {
    const WindowInput& input = inputOf(window);
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    if (input.x > kPanelWidth) input.viewer.explode(cursorRay(input, width, height));
}

void eraseUnderCursor(GLFWwindow* window) {
    const WindowInput& input = inputOf(window);
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    if (input.x > kPanelWidth) input.viewer.eraseAt(cursorRay(input, width, height));
}

void onKey(GLFWwindow* window, int key, int, int action, int) {
    if (action == GLFW_RELEASE || ImGui::GetIO().WantCaptureKeyboard) return;
    Viewer& viewer = inputOf(window).viewer;
    const bool isDigit = key >= GLFW_KEY_1 && key <= GLFW_KEY_9;
    if (isDigit && size_t(key - GLFW_KEY_1) < scenes().size()) viewer.load(size_t(key - GLFW_KEY_1));
    if (key == GLFW_KEY_R) viewer.load(viewer.scene);
    if (key == GLFW_KEY_SPACE) viewer.paused = !viewer.paused;
    if (key == GLFW_KEY_RIGHT) viewer.stepOnce = true;
    if (key == GLFW_KEY_E) explodeUnderCursor(window);
    if (key == GLFW_KEY_DELETE) eraseUnderCursor(window);
    if (key == GLFW_KEY_T) std::fputs(debugText(viewer.world).c_str(), stdout);
    if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, GLFW_TRUE);
}

void onScroll(GLFWwindow* window, double, double amount) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    Camera& camera = inputOf(window).viewer.camera;
    camera.distance = std::clamp(camera.distance * (1 - 0.1 * amount), 0.2, 200.0);
}

// GLFW доставляет движения и нажатия по порядку. Тело выбирается по пикселю нажатия,
// даже если до следующей отрисовки курсор успел уйти с куба.
void onCursor(GLFWwindow* window, double x, double y) {
    auto& input = inputOf(window);
    input.x = x;
    input.y = y;
}

void onMouseButton(GLFWwindow* window, int button, int action, int) {
    if (button != GLFW_MOUSE_BUTTON_LEFT) return;
    auto& input = inputOf(window);
    Viewer& viewer = input.viewer;
    if (action == GLFW_RELEASE) {
        viewer.release();
        input.orbitWithLeft = false;
        return;
    }
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    if (input.x < kPanelWidth || input.x >= width || input.y < 0 || input.y >= height) return;
    if (ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) return;
    const Vector3 direction = cursorRay(input, width, height);
    input.orbitWithLeft = !viewer.grabAt(direction);
    input.previousX = input.x;
    input.previousY = input.y;
}

void pointer(GLFWwindow* window, int width, int height) {
    if (height <= 0) return;
    auto& input = inputOf(window);
    Viewer& viewer = input.viewer;
    const double dx = input.x - input.previousX, dy = input.y - input.previousY;
    const bool isRightDown = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    const bool turning = isRightDown && !ImGui::GetIO().WantCaptureMouse;
    viewer.dragTo(cursorRay(input, width, height));
    if (turning || input.orbitWithLeft) {
        viewer.camera.yaw -= 0.005 * dx;
        viewer.camera.pitch = std::clamp(viewer.camera.pitch + 0.005 * dy, -1.5, 1.5);
    }
    // Средняя кнопка сдвигает точку, на которую смотрит камера, в плоскости экрана: сцена идёт за курсором.
    if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS && !ImGui::GetIO().WantCaptureMouse) {
        const Camera::Axes axes = viewer.camera.axes();
        const double metresPerPixel = 2 * viewer.camera.distance * Camera::kTanHalfFov / height;
        const Vector3 shift = Real(-metresPerPixel * dx) * axes.right + Real(metresPerPixel * dy) * axes.up;
        viewer.camera.target = viewer.camera.target + shift;
    }
    input.previousX = input.x;
    input.previousY = input.y;
}

void installInput(GLFWwindow* window, WindowInput& input) {
    glfwGetCursorPos(window, &input.x, &input.y);
    input.previousX = input.x;
    input.previousY = input.y;
    glfwSetWindowUserPointer(window, &input);
    glfwSetCursorPosCallback(window, onCursor);
    glfwSetMouseButtonCallback(window, onMouseButton);
    glfwSetKeyCallback(window, onKey);
    glfwSetScrollCallback(window, onScroll);
}

// Встроенный шрифт ImGui знает только латиницу; подписи панели русские, поэтому берётся
// системный шрифт с кириллицей — первый найденный.
void loadFont() {
    for (const char* path : {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/usr/share/fonts/TTF/DejaVuSans.ttf",
                             "/System/Library/Fonts/Supplemental/Arial.ttf", "C:/Windows/Fonts/segoeui.ttf"}) {
        if (std::FILE* file = std::fopen(path, "rb")) {
            std::fclose(file);
            ImGui::GetIO().Fonts->AddFontFromFileTTF(path, 16);
            return;
        }
    }
    std::fprintf(stderr, "шрифт с кириллицей не найден: подписи панели будут нечитаемы\n");
}

void startPanel(GLFWwindow* window) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr; // не оставлять файл настроек рядом с программой
    ImGui::StyleColorsDark();
    loadFont();
    ImGui_ImplGlfw_InitForOpenGL(window, true); // свои обработчики ввода ImGui ставит поверх наших и вызывает их
    ImGui_ImplOpenGL2_Init();
}

// Каким шагом идёт мир; KP_LABEL — своя подпись, чтобы отличать окна рядом.
const char* wayOf(const Viewer& viewer) {
    const char* label = std::getenv("KP_LABEL");
    return label ? label : titleOf(viewer.method);
}

// Заголовок: шаг и исполнитель, кадров в секунду, мс физики и рисования на кадр и что задаёт темп (FrameRate.hpp,
// paceOf).
void showTitle(GLFWwindow* window, const Viewer& viewer, const FrameRate::Frame& frame, int hertz) {
    static std::string shown;
    const char* way = wayOf(viewer);
    char cost[160];
    std::snprintf(cost, sizeof cost, " — %.0f кадров/с: физика %.2f мс + рисование %.2f мс на кадр, ", frame.rate,
                  frame.physics, frame.draw);
    const std::string pace = paceOf(frame.rate, frame.physics, frame.draw, hertz);
    const std::string title = std::string("kinetica-physics — ") + way + cost + pace;
    if (title != shown) glfwSetWindowTitle(window, title.c_str()), shown = title;
}

// Физика занимает малую долю кадра, и ядро Linux (schedutil) сбрасывает частоту процессора: шаг мира дорожает.
// Программа вправе попросить полную частоту для своих потоков (utilization clamping); потоки, созданные позже, её
// наследуют. Старое ядро откажет.
bool askFullSpeed() {
#ifdef __linux__
    struct { // sched_attr, linux/sched/types.h
        std::uint32_t size = 56, policy = 0;
        std::uint64_t flags = 0x08 | 0x10 | 0x20; // KEEP_POLICY, KEEP_PARAMS, UTIL_CLAMP_MIN
        std::int32_t nice = 0;
        std::uint32_t priority = 0;
        std::uint64_t runtime = 0, deadline = 0, period = 0;
        std::uint32_t least = 1024, most = 0; // доли полной частоты, 1024 — вся
    } want;
    return syscall(SYS_sched_setattr, 0, &want, 0) == 0;
#else
    return true;
#endif
}

void stopPanel() {
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}

// Ключи командной строки: пары «--ключ значение».
struct Options {
    size_t scene = 0;               // --scene имя или номер
    StepMethod method = StepMethod::Realtime; // --step exact | realtime
    int substeps = 0;               // --substeps, подшагов на шаг мира; 0 — как у окна
    bool measured = false;          // --measured 1 — без воздуха и сна, как в проверках
    int frames = 0;                 // --frames — столько кадров, и окно закрывается
    std::string screenshot, record; // --screenshot файл — последний кадр, --record префикс — каждый кадр

    // Запись и кадры по счёту идут без ожидания экрана и часов.
    bool isRecording() const { return frames > 0 || !record.empty(); }
};

Options parse(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; i += 2) {
        const std::string key = argv[i];
        if (i + 1 == argc) throw std::runtime_error("у ключа " + key + " нет значения");
        const char* value = argv[i + 1];
        if (key == "--scene") options.scene = sceneIndex(value);
        else if (key == "--step") options.method = stepMethodOf(value);
        else if (key == "--substeps") options.substeps = std::atoi(value);
        else if (key == "--measured") options.measured = std::atoi(value) != 0;
        else if (key == "--frames") options.frames = std::atoi(value);
        else if (key == "--screenshot") options.screenshot = value;
        else if (key == "--record") options.record = value;
        else throw std::runtime_error("неизвестный ключ " + key);
    }
    if (options.scene == scenes().size()) throw std::runtime_error("неизвестная сцена");
    return options;
}

void prepare(Viewer& viewer, const Options& options) {
    viewer.method = options.method;
    viewer.isCalm = !options.measured;
    if (options.substeps > 0) viewer.substeps = options.substeps;
    viewer.load(options.scene);
}

GLFWwindow* openWindow(bool isPaced) {
    if (!glfwInit()) throw std::runtime_error("не удалось запустить GLFW: нет графического экрана?");
    GLFWwindow* window = glfwCreateWindow(1480, 820, "kinetica-physics", nullptr, nullptr);
    if (!window) throw std::runtime_error("не удалось открыть окно OpenGL");
    glfwMakeContextCurrent(window);
    glfwSwapInterval(isPaced ? 1 : 0);
    return window;
}

// Частота экрана, Гц; 0 и 1 GLFW отдаёт, когда она неизвестна.
int screenHertz() {
    const GLFWvidmode* screen = glfwGetVideoMode(glfwGetPrimaryMonitor());
    return screen && screen->refreshRate > 1 ? screen->refreshRate : 60;
}

struct FrameSize {
    int width = 0, height = 0;           // окно
    int pixelsWide = 0, pixelsHigh = 0; // его кадр в точках экрана
};

FrameSize drawFrame(GLFWwindow* window, Viewer& viewer) {
    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    FrameSize size;
    glfwGetWindowSize(window, &size.width, &size.height);
    glfwGetFramebufferSize(window, &size.pixelsWide, &size.pixelsHigh);
    pointer(window, size.width, size.height);
    if (scenes()[viewer.scene].vehicle) viewer.drive = driveInput(window);

    const int panel = size.width > 0 ? kPanelWidth * size.pixelsWide / size.width : 0; // её ширина в точках экрана
    render(viewer.geometry(), viewer.camera, panel, std::max(1, size.pixelsWide - panel), size.pixelsHigh, viewer.world,
           scenes()[viewer.scene], viewer.drive);
    drawPanel(viewer, size.width, size.height);
    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
    return size;
}

// Пишет кадр, если просили; true — кадры по счёту кончились.
bool saveFrame(const Viewer& viewer, const Options& options, const FrameSize& size) {
    if (!options.record.empty()) {
        char name[16];
        std::snprintf(name, sizeof name, "-%04d.ppm", viewer.frame);
        saveScreenshot(options.record + name, size.pixelsWide, size.pixelsHigh);
    }
    if (!options.frames || viewer.frame < options.frames) return false;
    if (!options.screenshot.empty()) saveScreenshot(options.screenshot, size.pixelsWide, size.pixelsHigh);
    std::printf("сцена %zu, кадр %d: самый долгий шаг %.2f мс, отрезков в шаге не больше %d\n", viewer.scene + 1,
                viewer.frame, viewer.slowestStep, viewer.mostSegments);
    return true;
}

void run(GLFWwindow* window, Viewer& viewer, const Options& options) {
    const int hertz = screenHertz();
    PlaybackClock clock(glfwGetTime(), double(Viewer::kFrame), 1.0 / hertz);
    FrameRate rate;
    double physics = 0, draw = 0; // мс прошлого кадра
    int steps = 0;                // шагов мира в нём
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        viewer.pace = rate.add(glfwGetTime(), physics, draw, steps);
        showTitle(window, viewer, viewer.pace, hertz);
        const double drawStart = glfwGetTime();
        if (saveFrame(viewer, options, drawFrame(window, viewer))) return;

        // OpenGL рисует этот кадр, а процессор тем временем считает следующий.
        glFlush();
        const double stepStart = glfwGetTime();
        steps = clock.steps(stepStart, viewer.paused, viewer.stepOnce, options.isRecording(), viewer.lastStep / 1000,
                            draw / 1000);
        viewer.stepOnce = false;
        physics = 0;
        for (int i = 0; i < steps; ++i) {
            viewer.step();
            physics += viewer.lastStep;
        }
        const double stepEnd = glfwGetTime();
        glFinish();
        draw = 1000 * (stepStart - drawStart + glfwGetTime() - stepEnd); // сколько рисование прибавило к физике
        glfwSwapBuffers(window);
        if (!options.isRecording()) glFinish(); // ожидание экрана — здесь, а не в замере следующего кадра
    }
}

} // namespace

int main(int argc, char** argv) try {
    if (!askFullSpeed()) std::fprintf(stderr, "полная частота процессора не дана: шаг мира может идти дольше\n");
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::max(1, std::atoi(threads)));
    const Options options = parse(argc, argv);
    GLFWwindow* window = openWindow(!options.isRecording());
    Viewer viewer;
    prepare(viewer, options);
    WindowInput input{viewer};
    installInput(window, input);
    startPanel(window);
    run(window, viewer, options);
    stopPanel();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
} catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
}
