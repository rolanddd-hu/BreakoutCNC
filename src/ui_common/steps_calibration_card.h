#pragma once
#include "ui_common/machine_settings_sections.h"

namespace rnr::ui {

// "Steps/mm calibration" in the Motors section: a guided test move, the measured distance, and the corrected value.
// On GRBL-family boards the value is read from and written to the board.
void renderStepsCalibrationCard(const SettingsSectionContext& ctx);

} // namespace rnr::ui
