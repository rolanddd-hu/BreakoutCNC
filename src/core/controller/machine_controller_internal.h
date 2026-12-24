#pragma once
// Shared by the machine_controller*.cpp files (one class, split by topic). Not for other code.
#include "core/controller/machine_controller.h"
#include "core/controller/firmware_backend.h"
#include "core/controller/slice_backend.h"
#include "core/diagnostics.h"
#include "core/io/io_map.h"
#include "core/scripting/script_runner.h"
#include "core/scripting/script_path_helper.h"
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <algorithm>
#include <filesystem>

#ifdef _WIN32
// Raise the Windows scheduler resolution to 1 ms for the 25 ms motion tick (default granularity is 15.6 ms)
extern "C" __declspec(dllimport) unsigned int __stdcall timeBeginPeriod(unsigned int uPeriod);
extern "C" __declspec(dllimport) unsigned int __stdcall timeEndPeriod(unsigned int uPeriod);
#endif

namespace rnr::core::mc_detail {


// The program with Z warped to the probed surface; the bounding box follows the warped moves
inline std::shared_ptr<const gcode::ParseResult> warpProgram(const gcode::ParseResult& base, const SurfaceHeightMap& map) {
    auto warped = std::make_shared<gcode::ParseResult>(base);
    warped->segments = planner::TrajectoryPlanner::warpToolpathWithHeightMap(base.segments, map, 2.0);
    bool first = true;
    for (const auto& seg : warped->segments) {
        if (seg.type == SegmentType::RapidMove && seg.hasMachineTarget()) continue;
        if (first) {
            warped->bbox_min_mm = {seg.start_xyza_mm[0], seg.start_xyza_mm[1], seg.start_xyza_mm[2]};
            warped->bbox_max_mm = warped->bbox_min_mm;
            first = false;
        }
        for (int i = 0; i < 3; ++i) {
            warped->bbox_min_mm[i] = std::min({warped->bbox_min_mm[i], seg.start_xyza_mm[i], seg.end_xyza_mm[i]});
            warped->bbox_max_mm[i] = std::max({warped->bbox_max_mm[i], seg.start_xyza_mm[i], seg.end_xyza_mm[i]});
        }
    }
    return warped;
}

constexpr auto   kTickInterval        = std::chrono::milliseconds(25); // 40 Hz engine loop
constexpr double kDtSec               = 0.025;
static_assert(kDtSec == board::IBoardDriver::kSlicePeriodSec, "The engine tick must match the slice period");
constexpr size_t kRefillThreshold     = 20;  // Re-plan when fewer than this many slices are queued
constexpr size_t kRefillAmount        = 40;
constexpr size_t kOverrideKeepSlices  = 12;  // Slices kept when a feed override change re-plans the queue
constexpr auto   kAckTimeout          = std::chrono::milliseconds(1500);
constexpr auto   kReportTimeout       = std::chrono::milliseconds(500);
constexpr auto   kFirstReportTimeout  = std::chrono::milliseconds(2000);
constexpr auto   kSettleTimeout       = std::chrono::milliseconds(400);
constexpr double kPi = 3.14159265358979323846;
constexpr double kFloatingHeadPierceHeightMm = 3.8;
constexpr double kMaxMdiSeconds = 4.0 * 3600.0;
constexpr double kMaxProbeTravelMm = 2000.0; // Longer than any axis would search; all of the way is planned at once
// Spindle speed range without a VFD (the 0-10 V output scales to this), and the speed a resumed job spins up to
// when no speed was ever programmed
constexpr uint32_t kDefaultSpindleMaxRpm = 24000;
constexpr uint32_t kDefaultSpindleMinRpm = 1000;
constexpr uint16_t kFallbackSpindleRpm   = 12000;
inline constexpr const char* kAxisNames[4] = {"X", "Y", "Z", "A"};

inline bool finitePositive(double v) {
    return std::isfinite(v) && v > 0.0;
}

/// Largest work offset (mm, A in degrees). A larger one is a typing mistake or a damaged file.
inline constexpr double kMaxWorkOffset = 1e6;

// A number that is not one (nan, inf) becomes `fallback`, one out of any reason the nearest limit
template <typename T>
void keepWithin(T& v, double lo, double hi, double fallback) {
    v = static_cast<T>(std::isfinite(v) ? std::clamp(static_cast<double>(v), lo, hi) : fallback);
}

// Replace invalid / dangerous values so the motion code can rely on sane numbers
inline void sanitizeConfig(MachineConfig& c) {
    io::sanitize(c.io);
    for (auto& ax : c.axes) {
        if (!finitePositive(ax.steps_per_mm))        ax.steps_per_mm = 200.0;
        if (!finitePositive(ax.max_velocity_mm_s))   ax.max_velocity_mm_s = 10.0;
        if (!finitePositive(ax.acceleration_mm_s2))  ax.acceleration_mm_s2 = 100.0;
        if (!finitePositive(ax.deceleration_mm_s2))  ax.deceleration_mm_s2 = ax.acceleration_mm_s2;
        if (!finitePositive(ax.homing_feed_mm_min))  ax.homing_feed_mm_min = 300.0;
        if (!finitePositive(ax.homing_max_travel_mm)) ax.homing_max_travel_mm = 1500.0;
        if (!std::isfinite(ax.home_pulloff_mm) || ax.home_pulloff_mm < 0.0) ax.home_pulloff_mm = 2.5;
        // Far beyond any machine: only damaged settings or a damaged Mach3 profile have such numbers
        ax.steps_per_mm         = std::clamp(ax.steps_per_mm, 1e-3, 1e6);
        ax.max_velocity_mm_s    = std::clamp(ax.max_velocity_mm_s, 1e-3, 1e4);
        ax.acceleration_mm_s2   = std::clamp(ax.acceleration_mm_s2, 1e-2, 1e6);
        ax.deceleration_mm_s2   = std::clamp(ax.deceleration_mm_s2, 1e-2, 1e6);
        ax.homing_feed_mm_min   = std::clamp(ax.homing_feed_mm_min, 1e-1, 1e6);
        ax.homing_max_travel_mm = std::min(ax.homing_max_travel_mm, 1e5);
        ax.home_pulloff_mm      = std::min(ax.home_pulloff_mm, 1e3);
        if (!std::isfinite(ax.soft_limit_min_mm) || !std::isfinite(ax.soft_limit_max_mm)) ax.soft_limits_enabled = false;
        keepWithin(ax.soft_limit_min_mm, -1e6, 1e6, 0.0);
        keepWithin(ax.soft_limit_max_mm, -1e6, 1e6, 0.0);
        if (ax.limit_plus_pin > 12)  ax.limit_plus_pin = 0;
        if (ax.limit_minus_pin > 12) ax.limit_minus_pin = 0;
        if (ax.home_pin > 12)        ax.home_pin = 0;
        if (ax.soft_limits_enabled && !(ax.soft_limit_min_mm < ax.soft_limit_max_mm)) {
            ax.soft_limits_enabled = false;
        }
    }
    c.pulse_rate_khz = MachineConfig::snapPulseRateKhz(c.pulse_rate_khz);
    if (c.estop_pin > 12) c.estop_pin = 0;
    c.gantry_square_max_mm = std::isfinite(c.gantry_square_max_mm)
        ? std::clamp(c.gantry_square_max_mm, MachineConfig::kMinGantrySquareMm, MachineConfig::kMaxGantrySquareMm)
        : 5.0;
    c.start_safe_z_mm = std::isfinite(c.start_safe_z_mm) ? std::clamp(c.start_safe_z_mm, 0.0, 1000.0) : 25.0;
    c.corner_tolerance_mm = std::isfinite(c.corner_tolerance_mm)
        ? std::clamp(c.corner_tolerance_mm, MachineConfig::kMinCornerToleranceMm, MachineConfig::kMaxCornerToleranceMm)
        : 0.02;
    c.curve_accel_pct = std::clamp(c.curve_accel_pct, MachineConfig::kMinCurveAccelPct, MachineConfig::kMaxCurveAccelPct);
    if (c.probe.probe_pin > 12) c.probe.probe_pin = 0;
    c.probe.touch_off_search_mm = std::isfinite(c.probe.touch_off_search_mm)
        ? std::clamp(c.probe.touch_off_search_mm, ProbeConfig::kMinTouchOffSearchMm, ProbeConfig::kMaxTouchOffSearchMm)
        : ProbeConfig{}.touch_off_search_mm;
    c.probe.floating_head_travel_mm = std::isfinite(c.probe.floating_head_travel_mm)
        ? std::clamp(c.probe.floating_head_travel_mm, 0.0, ProbeConfig::kMaxFloatingHeadTravelMm)
        : 0.0;
    const ProbeConfig pd;
    keepWithin(c.probe.plate_thickness_mm, -1e3, 1e3, pd.plate_thickness_mm);
    keepWithin(c.probe.tool_diameter_mm, 0.0, 1e3, pd.tool_diameter_mm);
    keepWithin(c.probe.fast_feed_mm_min, 0.1, 1e5, pd.fast_feed_mm_min);
    keepWithin(c.probe.slow_feed_mm_min, 0.1, 1e5, pd.slow_feed_mm_min);
    keepWithin(c.probe.max_travel_mm, 0.0, kMaxProbeTravelMm, pd.max_travel_mm);
    keepWithin(c.probe.retract_mm, 0.0, 1e3, pd.retract_mm);
    keepWithin(c.probe.approx_hole_diam_mm, 0.0, 1e4, pd.approx_hole_diam_mm);
    keepWithin(c.probe.xy_clearance_mm, 0.0, 1e3, pd.xy_clearance_mm);
    keepWithin(c.probe.probe_depth_mm, 0.0, 1e3, pd.probe_depth_mm);
    keepWithin(c.probe.approx_size_x_mm, 0.0, 1e4, pd.approx_size_x_mm);
    keepWithin(c.probe.approx_size_y_mm, 0.0, 1e4, pd.approx_size_y_mm);
    keepWithin(c.probe.surface_max_depth_below_zero_mm, 0.0, 1e3, pd.surface_max_depth_below_zero_mm);
    keepWithin(c.probe.surface_clearance_z_mm, 0.0, 1e3, pd.surface_clearance_z_mm);
    const ToolChangeConfig td;
    keepWithin(c.tool_change.safe_z_mm, -1e4, 1e4, td.safe_z_mm);
    keepWithin(c.tool_change.park_x_mm, -1e6, 1e6, td.park_x_mm);
    keepWithin(c.tool_change.park_y_mm, -1e6, 1e6, td.park_y_mm);
    keepWithin(c.tool_change.atc_dwell_seconds, 0.0, 600.0, td.atc_dwell_seconds);
    const ThcConfig hd;
    keepWithin(c.thc.adjust_speed_mm_s, 0.0, 1e3, hd.adjust_speed_mm_s);
    keepWithin(c.thc.min_xy_feed_pct, 0.0, 100.0, hd.min_xy_feed_pct);
    keepWithin(c.thc.delay_after_pierce_s, 0.0, 600.0, hd.delay_after_pierce_s);
    keepWithin(c.thc.z_min_mm, -1e4, 1e4, hd.z_min_mm);
    keepWithin(c.thc.z_max_mm, -1e4, 1e4, hd.z_max_mm);
    const LaserConfig ld;
    keepWithin(c.laser.pwm_frequency_khz, 0.01, 100.0, ld.pwm_frequency_khz);
    keepWithin(c.laser.min_duty_pct, 0.0, 100.0, ld.min_duty_pct);
    keepWithin(c.laser.max_duty_pct, 0.0, 100.0, ld.max_duty_pct);
    keepWithin(c.laser.corner_power_floor_pct, 0.0, 100.0, ld.corner_power_floor_pct);
    keepWithin(c.laser.air_preflow_s, 0.0, 600.0, ld.air_preflow_s);
    keepWithin(c.laser.air_postflow_s, 0.0, 600.0, ld.air_postflow_s);
    keepWithin(c.laser.framing_power_pct, 0.0, 100.0, ld.framing_power_pct);
    keepWithin(c.laser.framing_speed_mm_min, 1.0, 1e6, ld.framing_speed_mm_min);
    keepWithin(c.laser.pulse_duration_ms, 0.0, 1e4, ld.pulse_duration_ms);
    keepWithin(c.laser.pulse_power_pct, 0.0, 100.0, ld.pulse_power_pct);
    keepWithin(c.laser.red_dot_offset_x_mm, -1e4, 1e4, 0.0);
    keepWithin(c.laser.red_dot_offset_y_mm, -1e4, 1e4, 0.0);
    keepWithin(c.spindle_pwm_ratio, 0.0, 100.0, 1.0);
    for (auto& offset : c.workspace_offsets_mm) {
        for (double& v : offset) keepWithin(v, -kMaxWorkOffset, kMaxWorkOffset, 0.0);
    }
    c.spindle_ramp_up_s   = std::clamp(std::isfinite(c.spindle_ramp_up_s) ? c.spindle_ramp_up_s : 0.0, 0.0, 30.0);
    c.spindle_ramp_down_s = std::clamp(std::isfinite(c.spindle_ramp_down_s) ? c.spindle_ramp_down_s : 0.0, 0.0, 30.0);
    if (!c.is_mill) {
        // A torch / laser switches instantly: a spin-down delay (e.g. imported from a Mach3 profile) would keep
        // OUT1 on after M5 and ramp the PWM output with spindle RPM values
        c.spindle_ramp_up_s   = 0.0;
        c.spindle_ramp_down_s = 0.0;
    }
    if (c.vfd.max_rpm == 0) c.vfd.max_rpm = 24000;
    if (c.vfd.min_rpm > c.vfd.max_rpm) c.vfd.min_rpm = c.vfd.max_rpm;
    if (!finitePositive(c.vfd.max_freq_hz)) c.vfd.max_freq_hz = 400.0f;
    c.vfd.speed_margin_pct    = std::clamp<uint8_t>(c.vfd.speed_margin_pct, 1, 50);
    c.vfd.bad_speed_threshold = std::max<uint8_t>(c.vfd.bad_speed_threshold, 1);
    c.vfd.tracking_threshold  = std::max<uint8_t>(c.vfd.tracking_threshold, 1);
    for (float* lim : {&c.vfd.limit_out_freq_hz, &c.vfd.limit_current_a, &c.vfd.limit_rpm,
                       &c.vfd.limit_dc_volts, &c.vfd.limit_ac_volts, &c.vfd.limit_temp_c}) {
        if (!std::isfinite(*lim) || *lim < 0.0f) *lim = 0.0f;
    }
    c.active_workspace = std::min<uint8_t>(c.active_workspace, 5);
    // Tool table: valid tool numbers and plausible lengths only
    for (auto it = c.tool_table.tools.begin(); it != c.tool_table.tools.end();) {
        auto& e = it->second;
        if (it->first == 0 || it->first > 255 || !std::isfinite(e.length_mm) || std::abs(e.length_mm) > 1000.0) {
            it = c.tool_table.tools.erase(it);
            continue;
        }
        if (!std::isfinite(e.diameter_mm) || e.diameter_mm < 0.0) e.diameter_mm = 0.0;
        ++it;
    }
    if (c.tool_table.reference_tool == 0 || c.tool_table.reference_tool > 255) c.tool_table.reference_tool = 1;
}

inline uint16_t clampRpm(uint32_t rpm) {
    return static_cast<uint16_t>(std::min<uint32_t>(rpm, 65535u));
}

inline uint16_t rpmToDuty(uint32_t rpm, uint32_t max_rpm) {
    max_rpm = std::max<uint32_t>(1, max_rpm);
    return static_cast<uint16_t>((static_cast<uint64_t>(std::min(rpm, max_rpm)) * 1000u) / max_rpm);
}

inline double dist3(const std::array<double, 4>& a, const std::array<double, 4>& b) {
    const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}


} // namespace rnr::core::mc_detail
