#include "ui_common/steps_calibration_card.h"
#include "ui_common/steps_calibration.h"
#include "ui_common/imgui_text_helpers.h"
#include "ui_common/theme.h"
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rnr::ui {

namespace {

bool colorButton(const char* label, const ImVec4& bg, const ImVec4& hov, const ImVec4& act, float height) {
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, hov);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, act);
    ImGui::PushStyleColor(ImGuiCol_Text, theme::contrastText(bg));
    const bool pressed = ImGui::Button(label, ImVec2(-1.0f, height));
    ImGui::PopStyleColor(4);
    return pressed;
}
bool mainButton(const char* label) {
    const auto& p = theme::pal();
    return colorButton(label, p.btn_primary, p.btn_primary_hov, p.btn_primary_act, 36.0f);
}

// A row of equal choices; returns the one pressed or -1
int choiceRow(const char* const* labels, int count, int selected) {
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float w = (ImGui::GetContentRegionAvail().x - gap * static_cast<float>(count - 1)) / static_cast<float>(count);
    int pressed = -1;
    for (int i = 0; i < count; ++i) {
        if (i) ImGui::SameLine();
        const auto& p = theme::pal();
        const bool on = i == selected;
        ImGui::PushStyleColor(ImGuiCol_Button, on ? p.btn_primary : p.btn_neutral);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, on ? p.btn_primary_hov : p.btn_neutral_hov);
        ImGui::PushStyleColor(ImGuiCol_Text, theme::contrastText(on ? p.btn_primary : p.btn_neutral));
        if (ImGui::Button(labels[i], ImVec2(w, 30.0f))) pressed = i;
        ImGui::PopStyleColor(3);
    }
    return pressed;
}

void renderContents(const SettingsSectionContext& ctx, StepsCalibration& cal, const core::TelemetrySnapshot& t, bool settled) {
    using Step = StepsCalibration::Step;
    using Move = StepsCalibration::Move;
    using Hint = StepsCalibration::Hint;
    auto& controller = ctx.controller;
    const auto cfg = controller.getConfigShared();
    const bool fw = t.board_firmware_planned;

    // The axes that can be calibrated: a slaved A motor moves (and is corrected) with its master
    int axes = std::min(ctx.axis_count, static_cast<int>(ctx.board_caps.axis_count));
    if (cfg->gantryMasterAxis() >= 0) axes = std::min(axes, 3);
    axes = std::clamp(axes, 1, 4);
    if (static_cast<int>(cal.axis) >= axes) {
        cal.axis = 0;
        cal.close();
    }
    cal.update(t);

    const bool rotary = cal.axis == 3;
    const bool inch = cfg->linear_units == core::LinearUnits::Imperial && !rotary;
    const double k = inch ? 1.0 / 25.4 : 1.0;           // mm -> shown
    const char* unit = rotary ? "deg" : inch ? "in" : "mm";
    const int dec = inch ? 3 : 2;
    const char ax = "XYZA"[cal.axis];
    const auto current = readStepsPerMm(controller, fw, cal.axis);
    const auto stepsText = [&](double v) {
        char b[48];
        std::snprintf(b, sizeof(b), "%.3f steps/%s", v / k, rotary ? "deg" : inch ? "inch" : "mm");
        return std::string(b);
    };
    const auto& pal = theme::pal();

    if (cal.step() == Step::Off) {
        ImGui::TextWrapped("Moves an axis by a set distance. You measure how far it really went, and the wizard works out "
                           "the right Steps/mm.");
        ImGui::Spacing();
        // The simulator stands in for the machine, but not for a board's own settings
        const bool ready = StepsCalibration::canMove(t) && !(fw && t.simulator_mode);
        ImGui::BeginDisabled(!ready);
        if (mainButton("START CALIBRATION")) {
            if (inch && cal.distance_mm == 100.0) cal.distance_mm = 4.0 * 25.4; // A round number in inches
            cal.begin(t);
        }
        ImGui::EndDisabled();
        if (!ready && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Connect the machine and clear the E-stop first");
        }
        return;
    }

    // Progress
    const char* titles[] = {"", "Axis and distance", "Take up the play", "Measured move", "Enter what you measured", "Saved"};
    ImGui::TextColored(pal.text_info, "Step %d of 5: %s", static_cast<int>(cal.step()), titles[static_cast<int>(cal.step())]);
    ImGui::Spacing();
    if (!cal.note().empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(pal.text_warn, "%s", cal.note().c_str());
        ImGui::PopTextWrapPos();
        ImGui::Spacing();
    }

    if (cal.moving() != Move::None) {
        ImGui::TextWrapped("%c is moving. Position: %.*f %s", ax, dec, t.machine_pos_mm[cal.axis] * k, unit);
        ImGui::Spacing();
        if (colorButton("STOP", pal.btn_danger, pal.btn_danger_hov, pal.btn_danger_act, 42.0f)) controller.jogStop();
        return;
    }

    const bool idle = StepsCalibration::canMove(t);
    const bool can_move = idle && settled;
    char label[96];
    // Move back to where the test started (steps 2, 4 and 5)
    const auto backButton = [&] {
        if (std::abs(cal.backMm()) < 0.01) return;
        std::snprintf(label, sizeof(label), "MOVE BACK %c %+.*f %s###CalBack", ax, dec, cal.backMm() * k, unit);
        ImGui::BeginDisabled(!can_move);
        if (ImGui::Button(label, ImVec2(-1.0f, 32.0f))) cal.startMove(controller, Move::Back);
        ImGui::EndDisabled();
    };

    switch (cal.step()) {
        case Step::Setup: {
            static const char* const kAxes[] = {"X", "Y", "Z", "A"};
            ImGui::TextUnformatted("Axis");
            if (const int a = choiceRow(kAxes, axes, static_cast<int>(cal.axis)); a >= 0) cal.axis = static_cast<size_t>(a);
            ImGui::TextUnformatted("Direction");
            static const char* const kDirs[] = {"-##n", "+##p"};
            if (const int d = choiceRow(kDirs, 2, cal.positive ? 1 : 0); d >= 0) cal.positive = d == 1;

            ImGui::Text("Test distance (%s)", unit);
            const double presets_mm[] = {10.0, 50.0, 100.0, 200.0};
            const double presets_in[] = {1.0, 2.0, 4.0, 10.0};
            const double presets_deg[] = {45.0, 90.0, 180.0, 360.0};
            const double* presets = rotary ? presets_deg : inch ? presets_in : presets_mm;
            char names[4][16];
            const char* name_ptr[4];
            int chosen = -1;
            for (int i = 0; i < 4; ++i) {
                std::snprintf(names[i], sizeof(names[i]), "%.0f", presets[i]);
                name_ptr[i] = names[i];
                if (std::abs(cal.distance_mm * k - presets[i]) < 1e-6) chosen = i;
            }
            ImGui::PushID("dist");
            if (const int i = choiceRow(name_ptr, 4, chosen); i >= 0) cal.distance_mm = presets[i] / k;
            ImGui::PopID();
            double dist = cal.distance_mm * k;
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputDouble("Distance##Cal", &dist, inch ? 0.5 : 10.0, inch ? 2.0 : 50.0, inch ? "%.3f" : "%.2f")) {
                cal.distance_mm = std::clamp(dist / k, StepsCalibration::kMinDistanceMm, StepsCalibration::kMaxDistanceMm);
            }
            double feed = cal.feed_mm_min * k;
            std::snprintf(label, sizeof(label), "Speed (%s/min)##Cal", unit);
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputDouble(label, &feed, inch ? 2.0 : 50.0, inch ? 10.0 : 200.0, inch ? "%.1f" : "%.0f")) {
                cal.feed_mm_min = std::clamp(feed / k, 1.0, 20000.0);
            }
            ImGui::PushTextWrapPos(0.0f);
            if (current.value > 0.0) ImGui::Text("%c now: %s", ax, stepsText(current.value).c_str());
            else ImGui::TextColored(pal.text_warn, "The board's settings are not read yet.");
            ImGui::TextDisabled("A longer distance gives a better result: reading a ruler 0.5 mm wrong is 5 %% of 10 mm, but only "
                                "0.25 %% of 200 mm. For short distances use a dial gauge.");
            ImGui::PopTextWrapPos();
            ImGui::Spacing();
            ImGui::BeginDisabled(!(current.value > 0.0));
            if (mainButton("NEXT")) cal.next();
            ImGui::EndDisabled();
            break;
        }
        case Step::TakeUp: {
            const double take = StepsCalibration::kTakeUpMm * k, total = take + cal.distance_mm * k;
            const char sign = cal.positive ? '+' : '-';
            ImGui::TextWrapped("%c first moves a little in the test direction, so that play in the screw or belt is not "
                               "measured. Make sure nothing is in the way: %c needs %.*f %s of free travel towards %c%c in total.",
                               ax, ax, dec, total, unit, ax, sign);
            ImGui::Spacing();
            std::snprintf(label, sizeof(label), "MOVE %c %c%.*f %s###CalTake", ax, sign, dec, take, unit);
            ImGui::BeginDisabled(!can_move);
            if (mainButton(label)) cal.startMove(controller, Move::TakeUp);
            ImGui::EndDisabled();
            backButton();
            break;
        }
        case Step::Test: {
            ImGui::TextWrapped("Mark where the axis is now, or set your ruler, caliper or dial gauge to zero. Do not move "
                               "the axis in between.");
            ImGui::Spacing();
            std::snprintf(label, sizeof(label), "MOVE %c %c%.*f %s###CalTest", ax, cal.positive ? '+' : '-', dec,
                          cal.distance_mm * k, unit);
            ImGui::BeginDisabled(!can_move);
            if (mainButton(label)) cal.startMove(controller, Move::Test);
            ImGui::EndDisabled();
            break;
        }
        case Step::Measure: {
            ImGui::TextWrapped("The machine counted %.*f %s. Measure how far %c really moved from your mark.", dec,
                               std::abs(cal.travelledMm()) * k, unit, ax);
            double m = cal.measured_mm * k;
            std::snprintf(label, sizeof(label), "Measured (%s)##Cal", unit);
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputDouble(label, &m, 0.0, 0.0, inch ? "%.4f" : "%.3f")) cal.measured_mm = std::max(0.0, m / k);
            const double n = cal.newSteps();
            ImGui::PushTextWrapPos(0.0f);
            if (cal.movedSinceTest()) {
                ImGui::TextColored(pal.text_warn, "%c was moved after the test. Enter the distance only if you measured it before "
                                   "that; otherwise repeat the test.", ax);
            }
            if (cal.measured_mm > 0.0 && !(n > 0.0)) {
                ImGui::TextColored(pal.text_warn, "This gives an impossible Steps/mm. Check the number and its unit.");
            } else if (n > 0.0) {
                ImGui::Text("Now: %s", stepsText(current.value).c_str());
                ImGui::TextColored(pal.text_ok, "New: %s (%+.2f %%)", stepsText(n).c_str(), (n / current.value - 1.0) * 100.0);
                switch (StepsCalibration::hint(current.value, n)) {
                    case Hint::Matches:
                        ImGui::TextColored(pal.text_ok, "The distance is right: there is nothing to change.");
                        break;
                    case Hint::Microsteps:
                        ImGui::TextColored(pal.text_warn, "The value is off by a whole factor. Usually the microstepping switches "
                                           "of the driver, or the pitch of the screw, are not what was assumed.");
                        break;
                    case Hint::Inches:
                        ImGui::TextColored(pal.text_warn, "The value is off by about 25.4: millimetres and inches are mixed up. "
                                           "Check the unit of the number you entered.");
                        break;
                    case Hint::Large:
                        ImGui::TextColored(pal.text_warn, "This is a large correction. Check the measurement before saving; "
                                           "a motor that lost steps gives a wrong value too.");
                        break;
                    case Hint::None: break;
                }
            }
            ImGui::PopTextWrapPos();
            ImGui::Spacing();
            ImGui::BeginDisabled(!(n > 0.0) || !can_move);
            if (mainButton("SAVE NEW STEPS/MM") && cal.save(controller) && !fw && ctx.mark_dirty) ctx.mark_dirty();
            ImGui::EndDisabled();
            if (ImGui::Button("REPEAT THE TEST", ImVec2(-1.0f, 32.0f))) cal.next();
            backButton();
            break;
        }
        case Step::Done: {
            ImGui::PushTextWrapPos(0.0f);
            const bool stored = std::abs(current.value - cal.savedSteps()) < 0.0006;
            if (!stored && t.board_busy) {
                ImGui::TextDisabled("Writing to the board...");
            } else if (!stored) {
                ImGui::TextColored(pal.text_danger, "The board has not taken the value. %s", current.error.c_str());
            } else if (cal.undone()) {
                ImGui::TextColored(pal.text_ok, "%c is back at %s.", ax, stepsText(current.value).c_str());
            } else {
                ImGui::TextColored(pal.text_ok, "%c: %s saved (before: %s).", ax, stepsText(current.value).c_str(),
                                   stepsText(cal.oldSteps()).c_str());
            }
            if (!fw && cfg->gantryMasterAxis() == static_cast<int>(cal.axis)) {
                ImGui::TextDisabled("The A motor of the gantry has the same value.");
            }
            if (fw && controller.getFirmwareSettings().yaml) {
                ImGui::TextColored(pal.text_warn, "FluidNC forgets this value when it restarts: put it into its configuration "
                                   "file as well.");
            }
            ImGui::TextColored(pal.text_warn, "Machine zero and work zero no longer fit. Home the machine and set zero again "
                               "before running a program.");
            ImGui::TextDisabled("Repeat the test to check the result.");
            ImGui::PopTextWrapPos();
            ImGui::Spacing();
            if (mainButton("TEST AGAIN")) cal.next();
            backButton();
            if (!cal.undone()) {
                ImGui::BeginDisabled(!can_move);
                if (ImGui::Button("UNDO", ImVec2(-1.0f, 32.0f)) && cal.undo(controller) && !fw && ctx.mark_dirty) ctx.mark_dirty();
                ImGui::EndDisabled();
            }
            if (ImGui::Button("ANOTHER AXIS", ImVec2(-1.0f, 32.0f))) cal.backToSetup();
            break;
        }
        case Step::Off: break;
    }
    if (!idle && cal.step() != Step::Setup) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("The machine must be connected and idle.");
        ImGui::PopTextWrapPos();
    }
    if (ImGui::Button("CLOSE", ImVec2(-1.0f, 32.0f))) cal.close();
}

} // namespace

void renderStepsCalibrationCard(const SettingsSectionContext& ctx) {
    static StepsCalibration cal;
    // A new step brings the card into view: its buttons could be below the edge. A few frames, until its height is known
    static auto  shown_step = StepsCalibration::Step::Off;
    static int   scroll_frames = 0;
    if (cal.step() != shown_step) {
        shown_step = cal.step();
        scroll_frames = shown_step == StepsCalibration::Step::Off ? 0 : 3;
    }
    if (scroll_frames > 0) {
        --scroll_frames;
        ImGui::SetScrollHereY(0.0f);
    }
    ImGui::PushStyleColor(ImGuiCol_ChildBg, theme::pal().card_bg);
    ImGui::PushStyleColor(ImGuiCol_Border, theme::pal().card_border);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 10.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f, 6.0f));
    ImGui::BeginChild("##StepsCalibrationCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY,
                      ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(theme::pal().heading, "STEPS/MM CALIBRATION");
    ImGui::Spacing();
    // The buttons of the next step appear where the last one was pressed: a double click on NEXT or STOP must not start
    // a move
    static auto   last_step = StepsCalibration::Step::Off;
    static auto   last_move = StepsCalibration::Move::None;
    static double changed_at = 0.0;
    if (cal.step() != last_step || cal.moving() != last_move) {
        last_step = cal.step();
        last_move = cal.moving();
        changed_at = ImGui::GetTime();
    }
    renderContents(ctx, cal, ctx.controller.getTelemetry(), ImGui::GetTime() - changed_at > 0.7);
    ImGui::EndChild();
    ImGui::PopStyleVar(4);
    ImGui::PopStyleColor(2);
    ImGui::Spacing();
}

} // namespace rnr::ui
