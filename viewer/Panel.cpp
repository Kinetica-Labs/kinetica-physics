#include "Panel.hpp"

#include <imgui.h>

#include <cstring>
#include <string>

using namespace kp;

namespace {

const ImVec4 kTitle{1, 0.85f, 0.4f, 1};
const ImVec4 kGood{0.45f, 1, 0.55f, 1};
const ImVec4 kBad{1, 0.5f, 0.45f, 1};

// Смена шага начинает сцену заново: иначе точный шаг получил бы тела, уже вдавленные друг в друга основным.
void chooseMethod(Viewer& viewer, const char* label, StepMethod method) {
    if (!ImGui::RadioButton(label, viewer.method == method) || viewer.method == method) return;
    viewer.method = method;
    viewer.load(viewer.scene);
}

void drawControls(Viewer& viewer) {
    if (ImGui::Button(viewer.paused ? " Пуск " : "Пауза")) viewer.paused = !viewer.paused;
    ImGui::SameLine();
    if (ImGui::Button("Шаг")) viewer.stepOnce = true;
    ImGui::SameLine();
    if (ImGui::Button("Заново")) viewer.load(viewer.scene);

    chooseMethod(viewer, "основной шаг", StepMethod::Realtime);
    ImGui::SameLine();
    chooseMethod(viewer, "точный", StepMethod::Exact);

    if (ImGui::Checkbox("воздух и сон", &viewer.isCalm)) viewer.load(viewer.scene);
    ImGui::SetItemTooltip("выключить — сцена считается как в проверках: без сопротивления и сна");
    ImGui::Checkbox("касания", &viewer.showContacts);
    ImGui::SameLine();
    ImGui::Checkbox("номера тел", &viewer.showNumbers);
}

// Скорость физики красная, когда шаг длиннее кадра: мир отстаёт от часов.
void drawNumbers(const Viewer& viewer) {
    ImGui::Text("время %.2f с, тел %zu", viewer.frame * double(Viewer::kFrame), viewer.world.bodies().size());
    const bool isLate = viewer.pace.step > 1000 * double(Viewer::kFrame);
    ImGui::TextColored(isLate ? kBad : kGood, "шаг %.2f мс, самый долгий %.2f", viewer.lastStep, viewer.slowestStep);
    if (viewer.world.joints().size() > 0) ImGui::Text("разрыв сочленений до %.3f мм", 1e3 * viewer.worstGap);
}

// Чем сцена обязана кончиться, знает она сама: точный ответ виден всё время, приговор — с момента проверки.
void drawVerdict(const Viewer& viewer) {
    if (viewer.isEdited) return ImGui::TextUnformatted("сцена изменена: ответ не сверяется");
    if (const ExactScene* exact = scenes()[viewer.scene].exact) {
        const double measured = exact->measured(viewer.world);
        const double expected = exact->exact(viewer.frame * double(Viewer::kFrame) - viewer.lag);
        ImGui::TextUnformatted(exact->quantity);
        ImGui::Text("в мире %+.5f, точно %+.5f", measured, expected);
        ImGui::TextColored(kTitle, "ошибка %.2e, наибольшая %.2e", measured - expected, viewer.worstError);
    }
    const StandardScene* standard = scenes()[viewer.scene].standard;
    if (!standard) return;
    if (!viewer.judged) ImGui::TextDisabled("проверка сцены в %.1f с", standard->checkAt);
    else if (viewer.verdict.empty()) ImGui::TextColored(kGood, "проверка пройдена");
    else ImGui::TextColored(kBad, "не прошла: %s", viewer.verdict.c_str());
    if (viewer.isCalm) ImGui::TextDisabled("строгий итог — без «воздух и сон»");
}

void drawScenes(Viewer& viewer) {
    ImGui::BeginChild("сцены");
    const char* group = "";
    for (size_t k = 0; k < scenes().size(); ++k) {
        if (std::strcmp(group, scenes()[k].group) != 0) {
            group = scenes()[k].group;
            ImGui::SeparatorText(group);
        }
        const std::string label = std::to_string(k + 1) + ". " + scenes()[k].title;
        if (ImGui::Selectable(label.c_str(), viewer.scene == k)) viewer.load(k);
        if (viewer.scene == k && ImGui::IsWindowAppearing()) ImGui::SetScrollHereY();
    }
    ImGui::EndChild();
}

void drawBodyNumbers(const Viewer& viewer, int width, int height) {
    const ImU32 white = IM_COL32(255, 255, 255, 255);
    for (size_t i = 0; i < viewer.world.bodies().size(); ++i) {
        double x = 0, y = 0;
        if (!viewer.camera.project(viewer.world.bodies()[i].position, width - kPanelWidth, height, x, y)) continue;
        const ImVec2 place{float(x) + kPanelWidth + 6, float(y) - 8};
        ImGui::GetBackgroundDrawList()->AddText(place, white, std::to_string(i).c_str());
    }
}

} // namespace

void drawPanel(Viewer& viewer, int width, int height) {
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize({float(kPanelWidth), float(height)});
    ImGui::Begin("панель", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(kTitle, "%zu. %s", viewer.scene + 1, scenes()[viewer.scene].title);
    drawControls(viewer);
    ImGui::Separator();
    drawNumbers(viewer);
    drawVerdict(viewer);
    ImGui::Separator();
    const bool isVehicle = scenes()[viewer.scene].vehicle;
    ImGui::TextDisabled(isVehicle ? "W/S — ход, A/D — руль" : "мышь тянет тело, E — взрыв под курсором");
    ImGui::PopTextWrapPos();
    drawScenes(viewer);
    ImGui::End();
    if (viewer.showNumbers) drawBodyNumbers(viewer, width, height);
}
