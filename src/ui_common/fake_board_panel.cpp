#include "ui_common/fake_board_panel.h"
#include "core/board/grbl/fake_grbl.h"
#include "ui_common/fake_board_mode.h"
#include "ui_common/imgui_text_helpers.h"
#include <imgui.h>
#include <algorithm>
#include <string>

namespace rnr::ui {
namespace {

constexpr float kButtonHeight = 28.0f;

void tip(const char* text) {
    if (!ImGui::IsItemHovered()) return;
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 24.0f);
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
}

bool check(const char* label, bool* value, const char* help) {
    sameLineIfFits(checkboxWidth(label));
    const bool changed = ImGui::Checkbox(label, value);
    tip(help);
    return changed;
}

} // namespace

void renderFakeBoardPanel(const core::IMotionController& controller) {
    test::FakeGrbl* const fake = fakeBoard(controller.getConfig().board_id);
    if (!fake) return;
    const bool hal = fake->flavour() == test::FakeGrbl::Flavour::GrblHal;
    const char* const name = hal ? "grblHAL" : fake->flavour() == test::FakeGrbl::Flavour::FluidNC ? "FluidNC" : "GRBL 1.1";

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    const float width = 330.0f;
    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + (vp->WorkSize.x - width) * 0.5f, vp->WorkPos.y + 190.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSizeConstraints(ImVec2(width, 0.0f), ImVec2(width, vp->WorkSize.y));
    if (!ImGui::Begin("Emulated Board###FakeBoardPanel", nullptr,
                      ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing)) {
        ImGui::End();
        return;
    }
    const auto in = fake->inputs();
    ImGui::PushTextWrapPos(0.0f);
    ImGui::Text("%s: %s", name, fake->currentState().c_str());
    ImGui::PopTextWrapPos();

    ImGui::SeparatorText("Limit switches");
    std::string pressed = in.limits;
    bool limits_changed = false;
    for (int a = 0; a < static_cast<int>(fake->axisCount()); ++a) {
        const char label[2] = {"XYZA"[a], '\0'};
        const size_t at = pressed.find(label[0]);
        bool on = at != std::string::npos;
        if (a > 0) ImGui::SameLine();
        if (ImGui::Checkbox(label, &on)) {
            if (on) pressed += label[0]; else pressed.erase(at, 1);
            limits_changed = true;
        }
        tip("Ticked: the limit switch of this axis is pressed. Also for the End Stop Check.");
    }
    if (limits_changed) fake->pressLimits(pressed);
    ImGui::Checkbox("Hard limits", &fake->hard_limits);
    tip("A pressed switch stops the machine with ALARM:1, as with $21 = 1. Not while homing.");

    ImGui::SeparatorText("Inputs and buttons");
    bool door = in.door, probe = in.probe, estop = in.estop, motor = in.motor_fault;
    if (ImGui::Checkbox("Probe", &probe)) fake->touchProbe(probe);
    tip("The probe touches. Without this it touches 5 mm below machine Z0.");
    if (check("Door open", &door, "Opening the door stops the motion. Close it, then press Cycle Start.")) fake->openDoor(door);
    if (hal) {
        if (check("E-stop", &estop, "The board's E-stop input (ALARM:10). Release it before resetting.")) fake->pressEstop(estop);
        if (check("Motor fault", &motor, "A motor driver reports a fault (ALARM:17).")) fake->setMotorFault(motor);
    }
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    if (ImGui::Button("Feed hold", ImVec2(half, kButtonHeight))) fake->pressFeedHold();
    tip("The feed hold button wired to the board");
    ImGui::SameLine();
    if (ImGui::Button("Cycle start", ImVec2(half, kButtonHeight))) fake->pressCycleStart();
    tip("The cycle start button wired to the board");

    ImGui::SeparatorText("Faults");
    bool homing_fails = fake->homing_fail_code != 0;
    if (ImGui::Checkbox("Homing fails", &homing_fails)) fake->homing_fail_code = homing_fails ? 9 : 0;
    tip("The next homing cycles do not find their switch (ALARM:9).");
    check("Lines unread", &fake->freeze_lines, "Lines arrive but are not read, as on a slow network. Stop and jog cancel must work.");
    check("No answers", &fake->silent, "The board does not answer at all: the connection is lost after a few seconds.");
    if (hal) {
        bool rt_off = !fake->legacy_rt;
        if (check("RT-", &rt_off, "Built without the legacy real-time commands. Connect again after changing it.")) fake->legacy_rt = !rt_off;
    }
    if (ImGui::Button("Restart board", ImVec2(half, kButtonHeight))) fake->restart();
    tip("Power off and on, or the reset button on the board: the position is lost.");
    if (hal && fake->plasma_plugin) {
        ImGui::SameLine();
        if (ImGui::Button("Next arc fails", ImVec2(half, kButtonHeight))) fake->arc_failures = 1;
        tip("The torch does not start the next time: the board pauses the job.");
    }
    if (hal) {
        if (ImGui::Button("Next stop hangs", ImVec2(half, kButtonHeight))) fake->jog_hangs = fake->hold_hangs = 1;
        tip("The next cancelled jog and the next feed hold end at rest, but the board stays in Jog / Hold:1 until a reset. "
            "Real boards with a very low acceleration do this.");
    }
    static int code = 1;
    ImGui::SetNextItemWidth(half);
    ImGui::InputInt("##FakeAlarm", &code);
    code = std::clamp(code, 1, 20);
    ImGui::SameLine();
    if (ImGui::Button(("Raise ALARM:" + std::to_string(code) + "###RaiseAlarm").c_str(), ImVec2(half, kButtonHeight))) fake->raiseAlarm(code);
    tip("1 hard limit, 2 soft limit, 3 reset while moving, 4 and 5 probing, 6 to 9 homing");
    static char reject[32] = "";
    ImGui::SetNextItemWidth(half);
    if (ImGui::InputTextWithHint("##FakeReject", "none", reject, sizeof(reject))) fake->rejectLines(reject);
    tip("A line containing this text is refused with error:20, for example Y7");
    ImGui::SameLine();
    ImGui::TextUnformatted("Refused line");
    ImGui::End();
}

} // namespace rnr::ui
