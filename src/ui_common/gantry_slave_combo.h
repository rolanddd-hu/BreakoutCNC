#pragma once
#include "core/controller/motion_controller.h"
#include <imgui.h>

namespace rnr::ui {

// Dual-motor axis selector shared by the machine settings of both applications.
// Returns true when the selection changed.
inline bool renderGantrySlaveCombo(core::MachineConfig& cfg) {
    static const char* kItems[] = {
        "None (A is an independent axis)",
        "A motor follows X (dual-motor X gantry)",
        "A motor follows Y (dual-motor Y gantry)",
        "A motor follows Z (dual-motor Z axis)",
    };
    ImGui::TextUnformatted("Dual-Motor Gantry (A Motor Slaving)");
    int idx = static_cast<int>(cfg.gantry_slave);
    bool changed = false;
    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::Combo("##GantrySlave", &idx, kItems, IM_ARRAYSIZE(kItems))) {
        cfg.gantry_slave = static_cast<core::GantrySlave>(idx);
        changed = true;
    }
    if (cfg.gantry_slave != core::GantrySlave::None) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("The A motor copies every step of its master axis, so give it the same Steps/mm and "
                            "use its Invert Dir setting to match the motor's mounting. Homing moves both motors "
                            "together, or squares the gantry with a switch for each motor (Limits & Homing). A cannot be jogged or programmed on its own. Its "
                            "position and zero are those of the master axis, so A is not shown in the readout. Both "
                            "motors keep within the lower Max Speed of the two.");
        ImGui::PopTextWrapPos();
    } else {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("A is an independent (rotary) axis: it has its own jog pad and the Home / End keys.");
        ImGui::PopTextWrapPos();
    }
    return changed;
}

} // namespace rnr::ui
