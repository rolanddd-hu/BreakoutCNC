#pragma once
#include "core/controller/motion_controller.h"

namespace rnr::ui {

// --fake-board only: a small window with the switches, buttons and faults of the emulated board that is selected, to
// try how the application reacts to them (limit alarms, E-stop input, door, probe, failed homing, lost connection)
void renderFakeBoardPanel(const core::IMotionController& controller);

} // namespace rnr::ui
