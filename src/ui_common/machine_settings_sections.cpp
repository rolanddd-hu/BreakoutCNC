// Settings sections both applications show the same way (BreakoutMill: 4 axes, BreakoutCut: 3)
#include "ui_common/machine_settings_sections.h"
#include "ui_common/board_panels.h"
#include "ui_common/mach3_migration_dialog.h"
#include "ui_common/theme.h"
#include "ui_common/imgui_text_helpers.h"
#include "ui_common/corner_settings.h"
#include "ui_common/gantry_slave_combo.h"
#include "ui_common/program_start_settings.h"
#include "ui_common/steps_calibration_card.h"
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace rnr::ui {

namespace {

// Squaring a dual-motor gantry on homing. Shown while A follows another axis. The A home switch is set here as well:
// BreakoutCut has no card for the A axis.
bool renderGantrySquareCard(core::MachineConfig& cfg, const core::TelemetrySnapshot& telemetry) {
    const int master = cfg.gantryMasterAxis();
    if (master < 0) return false;
    const char* m_name = (master == 0) ? "X" : (master == 1) ? "Y" : "Z";
    bool changed = false;
    ImGui::BeginChild("##GantrySquareCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY,
                      ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(theme::pal().heading, "DUAL-MOTOR GANTRY (%s + A)", m_name);
    ImGui::Spacing();
    if (ImGui::Checkbox("Square the gantry when homing", &cfg.gantry_square)) changed = true;
    ImGui::PushTextWrapPos(0.0f);
    if (!cfg.gantry_square) {
        ImGui::TextDisabled("Off: both motors move together and stop at the %s home switch.", m_name);
    } else {
        ImGui::TextDisabled("Each motor stops at its own home switch: %s at the switch of the %s motor, A at the switch of "
                            "the A motor. The gantry is as square as the two switches are placed.", m_name, m_name);
    }
    ImGui::PopTextWrapPos();
    if (cfg.gantry_square) {
        ImGui::Spacing();
        auto pinRow = [&](const char* label, const char* invert_label, core::AxisConfig& ax) {
            int pin = ax.home_pin;
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::SliderInt(label, &pin, 0, 12)) {
                ax.home_pin = static_cast<uint8_t>(pin);
                changed = true;
            }
            ui::sameLineIfFits(ui::checkboxWidth(invert_label));
            if (ImGui::Checkbox(invert_label, &ax.home_invert)) changed = true;
        };
        char label[48];
        std::snprintf(label, sizeof(label), "%s Home Pin (0=Off)##SqM", m_name);
        pinRow(label, "Active Low##SqM", cfg.axes[static_cast<size_t>(master)]);
        pinRow("A Home Pin (0=Off)##SqA", "Active Low##SqA", cfg.axes[3]);

        const bool imperial = cfg.linear_units == core::LinearUnits::Imperial;
        const double k = imperial ? 1.0 / 25.4 : 1.0;
        float max_corr = static_cast<float>(cfg.gantry_square_max_mm * k);
        ImGui::SetNextItemWidth(140.0f);
        if (ImGui::InputFloat(imperial ? "Max Correction (in)" : "Max Correction (mm)", &max_corr, imperial ? 0.02f : 0.5f,
                              imperial ? 0.1f : 2.0f, imperial ? "%.3f" : "%.1f")) {
            cfg.gantry_square_max_mm = std::clamp(static_cast<double>(max_corr) / k, core::MachineConfig::kMinGantrySquareMm,
                                                  core::MachineConfig::kMaxGantrySquareMm);
            changed = true;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("How far one motor may move alone to reach its switch. Homing stops with a message beyond\n"
                              "that: it protects the gantry when a switch or its cable fails.");
        }
        ImGui::PushTextWrapPos(0.0f);
        if (!cfg.gantrySquareSwitchesSet()) {
            ImGui::TextColored(theme::pal().text_warn, "Homing %s is refused until %s and A have a home pin each, on different "
                               "inputs.", m_name, m_name);
        } else if (telemetry.gantry_squared) {
            const double c = telemetry.gantry_square_correction_mm;
            if (std::abs(c) < 0.05) {
                ImGui::TextColored(theme::pal().text_ok, "Last homing: both switches triggered together.");
            } else {
                ImGui::TextColored(theme::pal().text_ok, imperial ? "Last homing: the %s motor moved %.3f in further than the other."
                                                                  : "Last homing: the %s motor moved %.1f mm further than the other.",
                                   c > 0.0 ? "A" : m_name, std::abs(c) * k);
            }
        }
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
    ImGui::Spacing();
    return changed;
}

// End stop check: homing stays locked until each switch was pressed once and only its own input reacted
void renderEndStopCheckCard(const SettingsSectionContext& ctx, const core::TelemetrySnapshot& telemetry) {
    auto& controller = ctx.controller;
    const auto st = controller.getSwitchCheck();
    // Checks are part of the machine settings: save them as they are made
    static uint64_t saved_revision = controller.getConfigShared()->switch_check_revision;
    if (const uint64_t rev = controller.getConfigShared()->switch_check_revision; rev != saved_revision) {
        saved_revision = rev;
        if (ctx.mark_dirty) ctx.mark_dirty();
    }
    ImGui::BeginChild("##EndStopCheckCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY,
                      ImGuiWindowFlags_NoScrollbar);
    ImGui::TextColored(theme::pal().heading, "END STOP CHECK");
    ImGui::Spacing();
    size_t done = 0;
    for (const auto& it : st.items) done += it.checked ? 1 : 0;
    const bool all_done = !st.items.empty() && done == st.items.size();

    ImGui::PushTextWrapPos(0.0f);
    if (st.items.empty()) {
        ImGui::TextDisabled("No home or limit switch inputs are configured. Homing needs a home pin for each axis.");
    } else if (telemetry.simulator_mode) {
        ImGui::TextDisabled("Not needed in the simulator. On the machine, homing is locked until every switch below was checked.");
    } else if (all_done) {
        ImGui::TextColored(theme::pal().text_ok, "Every end stop was checked: homing is unlocked.");
    } else if (!st.active) {
        ImGui::TextColored(theme::pal().text_warn, "Homing is locked until every end stop was checked (%zu of %zu done).",
                           done, st.items.size());
        ImGui::TextDisabled("You press each switch by hand when asked. The machine is put in E-stop first, so nothing can move.");
    }
    ImGui::PopTextWrapPos();

    if (!st.items.empty()) {
        ImGui::Spacing();
        if (ImGui::BeginTable("##EndStops", 3, ImGuiTableFlags_SizingStretchProp)) {
            for (size_t i = 0; i < st.items.size(); ++i) {
                const auto& it = st.items[i];
                const bool now = st.active && st.current == i;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                if (now) ImGui::TextColored(theme::pal().text_info, "> %s", it.label.c_str());
                else ImGui::Text("%s", it.label.c_str());
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", it.input.c_str());
                ImGui::TableNextColumn();
                if (it.checked) ImGui::TextColored(theme::pal().text_ok, "works");
                else if (now) ImGui::TextColored(theme::pal().text_info, "checking");
                else ImGui::TextColored(theme::pal().text_warn, "not checked");
            }
            ImGui::EndTable();
        }
    }

    ImGui::PushTextWrapPos(0.0f);
    if (st.active && st.current < st.items.size()) {
        const auto& it = st.items[st.current];
        ImGui::Spacing();
        switch (st.phase) {
            case core::SwitchCheckPhase::WaitReleased:
                ImGui::TextColored(theme::pal().text_warn, "%s (%s) reads as pressed. Release it. If nothing presses it, the "
                                   "Active Low setting is wrong or the wire is broken.", it.label.c_str(), it.input.c_str());
                break;
            case core::SwitchCheckPhase::WaitPressed:
                ImGui::TextColored(theme::pal().text_info, "Press the %s switch now (%s).", it.label.c_str(), it.input.c_str());
                break;
            case core::SwitchCheckPhase::WaitFreed:
                ImGui::TextColored(theme::pal().text_ok, "%s reacts. Release it again.", it.label.c_str());
                break;
            case core::SwitchCheckPhase::None: break;
        }
    }
    if (!st.notice.empty()) {
        ImGui::TextColored(st.active ? theme::pal().text_warn : theme::pal().text_muted, "%s", st.notice.c_str());
    }
    ImGui::PopTextWrapPos();
    ImGui::Spacing();

    if (st.active) {
        if (ImGui::Button("CANCEL CHECK", ImVec2(-1.0f, 32.0f))) controller.cancelSwitchCheck();
    } else if (!st.items.empty()) {
        ImGui::BeginDisabled(telemetry.simulator_mode || !telemetry.usb_connected);
        if (all_done) {
            if (ImGui::Button("CHECK AGAIN", ImVec2(-1.0f, 32.0f))) controller.startSwitchCheck(true);
        } else if (ImGui::Button("START END STOP CHECK", ImVec2(-1.0f, 32.0f))) {
            controller.startSwitchCheck(false);
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            if (telemetry.simulator_mode || !telemetry.usb_connected) ImGui::SetTooltip("Connect the machine first");
            else if (all_done) ImGui::SetTooltip("Locks homing until every switch was checked again");
        }
    }
    ImGui::EndChild();
    ImGui::Spacing();
}

} // namespace

void renderLimitsHomingSection(const SettingsSectionContext& ctx) {
    auto& controller = ctx.controller;
    const auto& board_caps = ctx.board_caps;
    const bool host_board = board_caps.family == board::Family::HostPlanned;
    auto& ui_settings = ctx.ui_settings;
    auto markSettingsDirty = [&] { if (ctx.mark_dirty) ctx.mark_dirty(); };
    (void)host_board;
    (void)ui_settings;
    core::MachineConfig cfg = *controller.getConfigShared();
    bool changed = false;

    ImGui::PushStyleColor(ImGuiCol_ChildBg, ui::theme::pal().card_bg);
    ImGui::PushStyleColor(ImGuiCol_Border,  ui::theme::pal().card_border);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 10.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f, 6.0f));

    renderEndStopCheckCard(ctx, controller.getTelemetry());

    if (host_board) {
    // HARDWARE E-STOP INPUT PIN
    ImGui::BeginChild("##EStopLimitCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ui::theme::pal().heading, "E-STOP INPUT");
        ImGui::Spacing();

        int estop_pin = cfg.estop_pin;
        ImGui::SetNextItemWidth(140.0f);
        if (ImGui::SliderInt("E-Stop Pin (0=Off, IN1..12)", &estop_pin, 0, 12)) {
            cfg.estop_pin = static_cast<uint8_t>(estop_pin);
            changed = true;
        }
        ui::sameLineIfFits(ui::checkboxWidth("Active Low##EStop"));
        if (ImGui::Checkbox("Active Low##EStop", &cfg.estop_invert)) changed = true;
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Active Low: Checked = Normally-Closed (NC) switch connected to COM/GND.\nTriggers E-Stop when opened or pulled low. Unchecked = Active High (NO switch).");
        }
    }
    ImGui::EndChild();

    ImGui::Spacing();

    }
    // HOMING REQUIREMENT
    ImGui::BeginChild("##HomingRequiredCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ui::theme::pal().heading, "HOMING");
        ImGui::Spacing();
        if (ImGui::Checkbox("Require homing for G53 / G28 / G30##ReqHome", &cfg.require_homing)) changed = true;
        ImGui::PushTextWrapPos(0.0f);
        if (cfg.require_homing) {
            ImGui::TextDisabled("Programs and MDI commands that move in machine coordinates (G53, G28, G30) "
                                "are refused until those axes are homed.");
        } else {
            ImGui::TextColored(ui::theme::pal().text_warn,
                               "Machine coordinates are then not tied to switches: they continue from the position saved when the app last closed. "
                               "If the axes were moved by hand or lost steps, G53 / G28 / G30 moves go to the wrong place. "
                               "Use this only on a machine without home switches.");
        }
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();

    ImGui::Spacing();

    // Automatic Z lift at program start
    ImGui::BeginChild("##ProgramStartCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ui::theme::pal().heading, "PROGRAM START");
        ImGui::Spacing();
        if (ui::renderProgramStartSettings(cfg)) changed = true;
    }
    ImGui::EndChild();

    ImGui::Spacing();

    if (host_board) {
    // Constant velocity: corner tolerance and curve speed limit
    ImGui::BeginChild("##CornersCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ui::theme::pal().heading, "CORNERS & CURVES");
        ImGui::Spacing();
        if (ui::renderCornerSettings(cfg)) changed = true;
    }
    ImGui::EndChild();

    ImGui::Spacing();

    }
    if (!host_board) {
        ui::renderNotUsedByBoardNote("Limit switches, homing speeds, pull-off and soft limits", board_caps);
    } else {
    const char* ax_names[4] = {"X AXIS LIMITS & HOMING", "Y AXIS LIMITS & HOMING", "Z AXIS LIMITS & HOMING", "A AXIS LIMITS & HOMING"};
    if (renderGantrySquareCard(cfg, controller.getTelemetry())) changed = true;
    const char* card_ids[4] = {"##LimitsXCard", "##LimitsYCard", "##LimitsZCard", "##LimitsACard"};
    for (int a = 0; a < ctx.axis_count; ++a) {
        ImGui::PushID(100 + a);
        ImGui::BeginChild(card_ids[a], ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
        {
            ImGui::TextColored(ui::theme::pal().heading, "%s", ax_names[a]);
            ImGui::Spacing();

            int home_pin = cfg.axes[a].home_pin;
            int lim_m    = cfg.axes[a].limit_minus_pin;
            int lim_p    = cfg.axes[a].limit_plus_pin;

            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::SliderInt("Home Pin (0=Off, IN1..12)", &home_pin, 0, 12)) {
                cfg.axes[a].home_pin = static_cast<uint8_t>(home_pin);
                changed = true;
            }
            ui::sameLineIfFits(ui::checkboxWidth("Active Low##H"));
            if (ImGui::Checkbox("Active Low##H", &cfg.axes[a].home_invert)) changed = true;
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Active Low: Checked = Switch connects to COM/GND when triggered.\nUnchecked = Active High.");
            }

            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::SliderInt("Limit- Pin (0=Off, IN1..12)", &lim_m, 0, 12)) {
                cfg.axes[a].limit_minus_pin = static_cast<uint8_t>(lim_m);
                changed = true;
            }
            ui::sameLineIfFits(ui::checkboxWidth("Active Low##LM"));
            if (ImGui::Checkbox("Active Low##LM", &cfg.axes[a].limit_minus_invert)) changed = true;
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Active Low: Checked = Switch connects to COM/GND when triggered.\nUnchecked = Active High.");
            }

            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::SliderInt("Limit+ Pin (0=Off, IN1..12)", &lim_p, 0, 12)) {
                cfg.axes[a].limit_plus_pin = static_cast<uint8_t>(lim_p);
                changed = true;
            }
            ui::sameLineIfFits(ui::checkboxWidth("Active Low##LP"));
            if (ImGui::Checkbox("Active Low##LP", &cfg.axes[a].limit_plus_invert)) changed = true;
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Active Low: Checked = Switch connects to COM/GND when triggered.\nUnchecked = Active High.");
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            if (ImGui::Checkbox("Home Dir (-)", &cfg.axes[a].homing_dir_negative)) {
                changed = true;
            }

            bool is_imp = (cfg.linear_units == core::LinearUnits::Imperial);
            double dist_scale = is_imp ? (1.0 / 25.4) : 1.0;

            float pulloff = static_cast<float>(cfg.axes[a].home_pulloff_mm * dist_scale);
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(is_imp ? "Home Pull-Off (in)" : "Home Pull-Off (mm)", &pulloff, is_imp ? 0.02f : 0.5f, is_imp ? 0.1f : 2.0f, is_imp ? "%.3f" : "%.2f")) {
                cfg.axes[a].home_pulloff_mm = std::max(0.01, static_cast<double>(pulloff) / dist_scale);
                changed = true;
            }

            float h_feed = static_cast<float>(cfg.axes[a].homing_feed_mm_min * dist_scale);
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(is_imp ? "Homing Speed (IPM)" : "Homing Speed (mm/min)", &h_feed, is_imp ? 2.0f : 50.0f, is_imp ? 10.0f : 200.0f, is_imp ? "%.1f" : "%.0f")) {
                cfg.axes[a].homing_feed_mm_min = std::max(1.0, static_cast<double>(h_feed) / dist_scale);
                changed = true;
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            if (ImGui::Checkbox("Enable Soft Limits", &cfg.axes[a].soft_limits_enabled)) {
                changed = true;
            }
            if (cfg.axes[a].soft_limits_enabled) {
                float smin = static_cast<float>(cfg.axes[a].soft_limit_min_mm * dist_scale);
                float smax = static_cast<float>(cfg.axes[a].soft_limit_max_mm * dist_scale);
                ImGui::SetNextItemWidth(140.0f);
                if (ImGui::InputFloat(is_imp ? "Soft Limit Min (in)" : "Soft Limit Min (mm)", &smin, is_imp ? 0.2f : 5.0f, is_imp ? 1.0f : 25.0f, is_imp ? "%.2f" : "%.1f")) {
                    cfg.axes[a].soft_limit_min_mm = static_cast<double>(smin) / dist_scale;
                    changed = true;
                }
                ImGui::SetNextItemWidth(140.0f);
                if (ImGui::InputFloat(is_imp ? "Soft Limit Max (in)" : "Soft Limit Max (mm)", &smax, is_imp ? 0.2f : 5.0f, is_imp ? 1.0f : 25.0f, is_imp ? "%.2f" : "%.1f")) {
                    cfg.axes[a].soft_limit_max_mm = static_cast<double>(smax) / dist_scale;
                    changed = true;
                }
            }
        }
        ImGui::EndChild();
        ImGui::PopID();
        ImGui::Spacing();
    }

    }
    ImGui::PopStyleVar(4);
    ImGui::PopStyleColor(2);

    if (changed) {
        controller.applyConfig(cfg);
        markSettingsDirty();
    }
}

void renderMotorsSection(const SettingsSectionContext& ctx) {
    auto& controller = ctx.controller;
    const auto& board_caps = ctx.board_caps;
    const bool host_board = board_caps.family == board::Family::HostPlanned;
    auto& ui_settings = ctx.ui_settings;
    auto markSettingsDirty = [&] { if (ctx.mark_dirty) ctx.mark_dirty(); };
    (void)host_board;
    (void)ui_settings;
    core::MachineConfig cfg = *controller.getConfigShared();
    bool changed = false;

    ImGui::PushStyleColor(ImGuiCol_ChildBg, ui::theme::pal().card_bg);
    ImGui::PushStyleColor(ImGuiCol_Border,  ui::theme::pal().card_border);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 10.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f, 6.0f));

    // GLOBAL SYSTEM OF MEASUREMENT & VELOCITY CONFIGURATION
    ImGui::BeginChild("##MotorUnitCard", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ui::theme::pal().heading, "UNITS & MACH3 IMPORT");
        ImGui::Spacing();

        // Mach3 Migration Action Button
        ImGui::PushStyleColor(ImGuiCol_Button,        ui::theme::pal().btn_primary);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::theme::pal().btn_primary_hov);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ui::theme::pal().btn_primary_act);
        ImGui::PushStyleColor(ImGuiCol_Text, ui::theme::contrastText(ui::theme::pal().btn_primary));
        if (ImGui::Button("MIGRATE FROM MACH3 XML...", ImVec2(-1.0f, 30.0f))) {
            if (ctx.mach3_wizard) ctx.mach3_wizard->openMigrationWizard(*controller.getConfigShared());
        }
        ImGui::PopStyleColor(4);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Import motor tuning (steps/unit, velocity, acceleration), pin assignments,\ninversions, homing speeds, soft limits, and spindle / torch outputs directly from a Mach3 XML profile\nfollowed by the interactive 5-Stage Post-Migration Machine Verification Routine.");
        }

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        // Unit Selector
        ImGui::Text("Unit of Measurement:");
        ImGui::SameLine();
        const bool is_metric = (cfg.linear_units == core::LinearUnits::Metric);
        const bool is_imperial = (cfg.linear_units == core::LinearUnits::Imperial);

        if (is_metric) {
            ImGui::PushStyleColor(ImGuiCol_Button, ui::theme::pal().btn_primary);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::theme::pal().btn_primary_hov);
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ui::theme::pal().btn_neutral);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::theme::pal().btn_neutral_hov);
        }
        ImGui::PushStyleColor(ImGuiCol_Text, ui::theme::contrastText(ImGui::GetStyleColorVec4(ImGuiCol_Button)));
        if (ImGui::Button("  METRIC (mm)  ")) {
            if (!is_metric) {
                cfg.linear_units = core::LinearUnits::Metric;
                ui_settings.speed_unit_idx = 0;
                changed = true;
            }
        }
        ImGui::PopStyleColor(3);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Set system-wide machine units to Metric (Millimeters, mm/min, mm/s).");
        }

        ImGui::SameLine();

        if (is_imperial) {
            ImGui::PushStyleColor(ImGuiCol_Button, ui::theme::pal().btn_primary);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::theme::pal().btn_primary_hov);
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ui::theme::pal().btn_neutral);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::theme::pal().btn_neutral_hov);
        }
        ImGui::PushStyleColor(ImGuiCol_Text, ui::theme::contrastText(ImGui::GetStyleColorVec4(ImGuiCol_Button)));
        if (ImGui::Button("  IMPERIAL (Inches)  ")) {
            if (!is_imperial) {
                cfg.linear_units = core::LinearUnits::Imperial;
                ui_settings.speed_unit_idx = 0;
                changed = true;
            }
        }
        ImGui::PopStyleColor(3);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Set system-wide machine units to Imperial (Inches, in/min [IPM], in/s).");
        }

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        // Filtered velocity configuration unit based on global unit
        const char* metric_speed_units[] = {
            "mm/min (Metric mm/m)",
            "mm/sec (Metric mm/s)"
        };
        const char* imperial_speed_units[] = {
            "in/min (Imperial IPM)",
            "in/sec (Imperial in/s)"
        };

        int current_speed_idx = std::clamp(ui_settings.speed_unit_idx, 0, 1);

        ImGui::SetNextItemWidth(220.0f);
        if (is_metric) {
            if (ImGui::Combo("Velocity Unit", &current_speed_idx, metric_speed_units, IM_ARRAYSIZE(metric_speed_units))) {
                ui_settings.speed_unit_idx = current_speed_idx;
                markSettingsDirty();
            }
        } else {
            if (ImGui::Combo("Velocity Unit", &current_speed_idx, imperial_speed_units, IM_ARRAYSIZE(imperial_speed_units))) {
                ui_settings.speed_unit_idx = current_speed_idx;
                markSettingsDirty();
            }
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Configure the units used for max velocity and feedrate tuning for all axes.");
        }
    }
    ImGui::EndChild();

    ImGui::Spacing();

    const bool is_imperial = (cfg.linear_units == core::LinearUnits::Imperial);
    const int speed_sub_idx = std::clamp(ui_settings.speed_unit_idx, 0, 1);

    double to_disp_factor = 60.0;
    const char* speed_label = "Max Speed (mm/m)";
    const char* speed_fmt = "%.0f";
    float speed_step = 100.0f;
    float speed_step_fast = 500.0f;

    const char* steps_label = "Steps/mm";
    const char* accel_label = "Acceleration (mm/s^2)";
    const char* decel_label = "Deceleration (mm/s^2)";
    double steps_mult = 1.0;
    double accel_mult = 1.0;

    if (!is_imperial) {
        if (speed_sub_idx == 1) {
            to_disp_factor = 1.0;
            speed_label = "Max Speed (mm/s)";
            speed_fmt = "%.1f";
            speed_step = 5.0f;
            speed_step_fast = 25.0f;
        } else {
            to_disp_factor = 60.0;
            speed_label = "Max Speed (mm/m)";
            speed_fmt = "%.0f";
            speed_step = 100.0f;
            speed_step_fast = 500.0f;
        }
        steps_label = "Steps/mm";
        accel_label = "Acceleration (mm/s^2)";
        decel_label = "Deceleration (mm/s^2)";
        steps_mult = 1.0;
        accel_mult = 1.0;
    } else {
        if (speed_sub_idx == 1) {
            to_disp_factor = 1.0 / 25.4;
            speed_label = "Max Speed (in/s)";
            speed_fmt = "%.2f";
            speed_step = 0.5f;
            speed_step_fast = 2.0f;
        } else {
            to_disp_factor = 60.0 / 25.4;
            speed_label = "Max Speed (IPM)";
            speed_fmt = "%.1f";
            speed_step = 10.0f;
            speed_step_fast = 50.0f;
        }
        steps_label = "Steps/inch";
        accel_label = "Acceleration (in/s^2)";
        decel_label = "Deceleration (in/s^2)";
        steps_mult = 25.4;
        accel_mult = 1.0 / 25.4;
    }

    renderStepsCalibrationCard(ctx);

    const char* ax_names[4] = {"X AXIS MOTOR TUNING", "Y AXIS MOTOR TUNING", "Z AXIS MOTOR TUNING", "A AXIS MOTOR TUNING"};
    const char* motor_card_ids[4] = {"##MotorXCard", "##MotorYCard", "##MotorZCard", "##MotorACard"};
    for (int a = 0; a < ctx.axis_count; ++a) {
        ImGui::PushID(200 + a);
        ImGui::BeginChild(motor_card_ids[a], ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoScrollbar);
        {
            ImGui::TextColored(ui::theme::pal().heading, "%s", ax_names[a]);
            ImGui::Spacing();

            float steps = static_cast<float>(cfg.axes[a].steps_per_mm * steps_mult);
            float disp_v = static_cast<float>(cfg.axes[a].max_velocity_mm_s * to_disp_factor);
            float acc   = static_cast<float>(cfg.axes[a].acceleration_mm_s2 * accel_mult);
            float dec   = static_cast<float>(cfg.axes[a].deceleration_mm_s2 * accel_mult);

            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(steps_label, &steps, 1.0f, 10.0f, "%.2f")) {
                cfg.axes[a].steps_per_mm = std::max(0.1, static_cast<double>(steps) / steps_mult);
                changed = true;
            }
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(speed_label, &disp_v, speed_step, speed_step_fast, speed_fmt)) {
                cfg.axes[a].max_velocity_mm_s = std::max(0.01, static_cast<double>(disp_v) / to_disp_factor);
                changed = true;
            }
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(accel_label, &acc, is_imperial ? 1.0f : 25.0f, is_imperial ? 5.0f : 100.0f, "%.1f")) {
                cfg.axes[a].acceleration_mm_s2 = std::max(0.5, static_cast<double>(acc) / accel_mult);
                changed = true;
            }
            ImGui::SetNextItemWidth(140.0f);
            if (ImGui::InputFloat(decel_label, &dec, is_imperial ? 1.0f : 25.0f, is_imperial ? 5.0f : 100.0f, "%.1f")) {
                cfg.axes[a].deceleration_mm_s2 = std::max(0.5, static_cast<double>(dec) / accel_mult);
                changed = true;
            }

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            if (ImGui::Checkbox("Step Active Low", &cfg.axes[a].step_active_low)) {
                changed = true;
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Invert step pulse polarity (Active Low vs Active High) for stepper driver optocoupler.");
            }
            ImGui::SameLine();
            if (ImGui::Checkbox("Dir Invert (Active Low)", &cfg.axes[a].dir_active_low)) {
                changed = true;
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Invert direction signal polarity to reverse motor rotation without swapping motor wires.");
            }
        }
        ImGui::EndChild();
        ImGui::PopID();
        ImGui::Spacing();
    }

    if (ui::renderGantrySlaveCombo(cfg)) {
        changed = true;
    }

    ImGui::PopStyleVar(4);
    ImGui::PopStyleColor(2);

    if (changed) {
        controller.applyConfig(cfg);
        markSettingsDirty();
    }
}

} // namespace rnr::ui
