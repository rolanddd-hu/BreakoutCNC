// A workpiece the probe tip can touch, and one probing routine run on it: where does the zero end up, and did the probe
// hit anything on its way? Used on the RNR board (regression_tests) and on the emulated GRBL boards (board_tests).
#pragma once
#include "core/controller/machine_controller.h"
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace rnr::test {

struct Workpiece {
    enum Shape { Block, Pocket, Hole, Boss, Table };
    Shape  shape = Block;
    double tip_radius = 3.0, top_z = 0.0;
    double x0 = 0.0, x1 = 0.0, y0 = 0.0, y1 = 0.0; // Hole and Boss: x0, y0 is the center
    double radius = 0.0, plate = 0.0;
    std::atomic<bool> there{false}; // Not while the probe goes to its start

    // The tip touches it with its center here (machine coordinates)
    bool touches(double x, double y, double z) const {
        const double r = tip_radius;
        if (!there) return false;
        if (z < top_z - 20.0) return true;
        if (z >= top_z + plate) return false;
        switch (shape) {
            case Block:  return x > x0 - r && x < x1 + r && y > y0 - r && y < y1 + r;
            case Pocket: return x < x0 + r || x > x1 - r || y < y0 + r || y > y1 - r;
            case Hole:   return std::hypot(x - x0, y - y0) > radius - r;
            case Boss:   return std::hypot(x - x0, y - y0) < radius + r;
            case Table:  return true;
        }
        return false;
    }
};

struct ProbingCase {
    std::string script;                    // Name in scripts/mill/probing, or a file in scripts
    Workpiece   part;
    std::array<double, 3> start{}, zero{}; // Machine coordinates
    std::array<bool, 3>   sets{};          // The axes that get a new zero
};

// Every script of scripts/mill/probing, and scripts/mill/probe_z.lua
constexpr int kProbingRoutines = 24;

// Sizes, tip, distances and the start are random within what the user manual allows. narrow: hardly wider than the tip
inline void makeProbingCase(ProbingCase& c, int routine, bool narrow, uint32_t seed, core::MachineConfig& cfg) {
    std::mt19937 rng(seed * 101u + static_cast<uint32_t>(routine));
    auto u = [&](double a, double b) { return a + (b - a) * (static_cast<double>(rng()) / 4294967296.0); };
    Workpiece& w = c.part;
    auto& p = cfg.probe;
    w.tip_radius = std::array{1.0, 1.5, 3.0}[rng() % 3];
    const double r = w.tip_radius;
    p.probe_pin = 5;
    p.tool_diameter_mm = 2.0 * r;
    p.retract_mm = std::array{1.0, 2.0, 3.0}[rng() % 3];
    p.fast_feed_mm_min = u(250, 500);
    p.slow_feed_mm_min = u(50, 90);
    p.max_travel_mm = 25.0;
    p.xy_clearance_mm = u(6, 12);
    p.probe_depth_mm = u(4, 6);
    p.plate_thickness_mm = u(2, 20);
    const double cx = u(-20, 20), cy = u(-20, 20), hint = u(-3, 3), away = u(4, 10), below = u(1.5, 3);
    w.top_z = u(-4, 2);
    c.zero = {cx, cy, w.top_z};
    static const char* const kSides[] = {"left", "right", "bottom", "top"};
    static const char* const kCorners[] = {"bottom_left", "bottom_right", "top_left", "top_right"};
    auto rect = [&](double width, double height) {
        w.x0 = cx - width / 2; w.x1 = cx + width / 2; w.y0 = cy - height / 2; w.y1 = cy + height / 2;
    };

    if (routine < 16) { // Edges and corners, from outside (0 ... 7) and from inside (8 ... 15)
        const bool inside = routine >= 8, corner = routine % 8 >= 4;
        const int  k = routine % 4;
        const double sign = inside ? -1.0 : 1.0; // Outwards from the edge
        w.shape = inside ? Workpiece::Pocket : Workpiece::Block;
        rect(u(inside ? 42 : 18, 70), u(inside ? 42 : 18, 70));
        c.script = std::string(inside ? "inside_" : "outside_") + (corner ? "corner_" : "edge_") + (corner ? kCorners[k] : kSides[k]);
        const bool on_x = corner || k < 2, on_y = corner || k >= 2;
        const bool right = corner ? (k & 1) != 0 : k == 1, top = corner ? (k & 2) != 0 : k == 3;
        c.sets = {on_x, on_y, false};
        c.zero[0] = right ? w.x1 : w.x0;
        c.zero[1] = top ? w.y1 : w.y0;
        c.start = {cx + u(-3, 3), cy + u(-3, 3), w.top_z - below};
        if (on_x) c.start[0] = c.zero[0] + (right ? 1.0 : -1.0) * sign * (r + away);
        if (corner && !inside) c.start[1] = c.zero[1] + (top ? -1.0 : 1.0) * u(0, p.xy_clearance_mm); // Beside the X edge
        else if (on_y) c.start[1] = c.zero[1] + (top ? 1.0 : -1.0) * sign * (r + u(4, 10));
    } else if (routine < 18) { // Hole, round part
        const bool hole = routine == 16;
        const double d = hole && narrow ? 2 * r + u(3.2, 6) : u(12, 40);
        w.shape = hole ? Workpiece::Hole : Workpiece::Boss;
        w.x0 = cx; w.y0 = cy; w.radius = d / 2;
        c.script = hole ? "center_bore_xy" : "center_boss_xy";
        c.sets = {true, true, false};
        p.approx_hole_diam_mm = std::max(4.0, d + hint);
        p.approx_size_x_mm = p.approx_size_y_mm = d + hint;
        const double off = hole ? std::min(2.0, (w.radius - r - 1.0) * 0.7) : 1.0;
        c.start = {cx + u(-off, off), cy + u(-off, off), hole ? w.top_z - below : w.top_z + u(1, 2)};
    } else if (routine < 22) { // Bar, slot
        const bool slot = routine >= 20, along_y = routine % 2 != 0;
        const double width = slot ? 2 * r + (narrow ? u(3.2, 6) : u(6, 40)) : u(5, 50);
        w.shape = slot ? Workpiece::Pocket : Workpiece::Block;
        rect(along_y ? 80.0 : width, along_y ? width : 80.0);
        c.script = std::string(slot ? "center_slot_" : "center_web_") + (along_y ? "y" : "x");
        c.sets[along_y ? 1 : 0] = true;
        (along_y ? p.approx_size_y_mm : p.approx_size_x_mm) = std::max(1.0, width + hint);
        const double off = slot ? std::min(2.0, (width / 2 - r - 1.0) * 0.7) : 1.0;
        c.start = {cx + u(-off, off), cy + u(-off, off), slot ? w.top_z - below : w.top_z + u(1, 2)};
    } else { // Plate on the workpiece
        w.shape = Workpiece::Table;
        w.plate = p.plate_thickness_mm;
        c.script = routine == 22 ? "probe_z" : "scripts/mill/probe_z.lua";
        c.sets = {false, false, true};
        c.start = {cx, cy, w.top_z + w.plate + u(2, 18)};
    }
}

struct ProbingRig { // What differs between the boards
    core::MachineController& c;
    std::function<double(size_t)> at;  // Where the board really is (machine coordinates)
    std::function<int()>          crashes;
    std::function<bool(int)>      idle; // Within so many milliseconds
};

// Empty when the zero is right, nothing else has moved and nothing was hit
inline std::string runProbingCase(ProbingCase& c, const ProbingRig& rig) {
    std::string why;
    char buf[200];
    auto fail = [&](const char* format, auto... args) { std::snprintf(buf, sizeof(buf), format, args...); why += std::string("  ") + buf + "\n"; };
    auto mdi = [&](const std::string& line) { if (!rig.c.executeMdiCommand(line) || !rig.idle(20000)) fail("refused: %s", line.c_str()); };
    auto pause = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    const uint8_t wcs = 2; // G56, all with another offset
    for (uint8_t w = 0; w < 6; ++w) rig.c.setWorkspaceOffset(w, {1.5 + w, -2.25 * w, 0.5 * w - 3.0, 0.0});
    mdi("G56");
    std::snprintf(buf, sizeof(buf), "G53 G0 Z%.3f", std::max(c.start[2], c.part.top_z + 6.0));
    mdi(buf);
    std::snprintf(buf, sizeof(buf), "G53 G0 X%.3f Y%.3f", c.start[0], c.start[1]);
    mdi(buf);
    std::snprintf(buf, sizeof(buf), "G53 G0 Z%.3f", c.start[2]);
    mdi(buf);
    const auto before = rig.c.getTelemetry();
    c.part.there = true;
    pause(300);
    rig.c.runScriptFile(c.script.find('/') != std::string::npos ? c.script : "scripts/mill/probing/" + c.script + ".lua", true);
    pause(80);
    if (!rig.idle(80000)) fail("not finished");
    pause(300);
    const auto t = rig.c.getTelemetry();
    for (size_t a = 0; a < 3; ++a) {
        const char axis = "XYZ"[a];
        const double want = c.sets[a] ? c.zero[a] : before.machine_pos_mm[a] - before.work_pos_mm[a];
        const double got = t.machine_pos_mm[a] - t.work_pos_mm[a];
        if (std::abs(got - want) > 0.012) fail("%c zero at %.3f, not %.3f", axis, got, want);
        if (std::abs(t.machine_pos_mm[a] - rig.at(a)) > 0.02) fail("readout %c%.3f, board %.3f", axis, t.machine_pos_mm[a], rig.at(a));
        for (size_t w = 0; w < 6; ++w) {
            if (w != wcs && t.workspace_offsets_mm[w][a] != before.workspace_offsets_mm[w][a]) fail("G%d %c changed", static_cast<int>(54 + w), axis);
        }
    }
    if (rig.crashes() != 0) fail("drove into the workpiece");
    if (t.probe_contact_active) fail("still in contact");
    if (!t.active_fault_message.empty()) fail("message: %s", t.active_fault_message.c_str());
    if (!why.empty()) why = "  " + c.script + ":\n" + why;
    c.part.there = false;
    return why;
}

// An uneven surface with a clamp beside it, and the way the tool takes through it
struct UnevenSurface {
    enum Stage { Nothing, Probing, Engraving };
    std::atomic<int>  stage{Nothing};
    static constexpr double kX = 7.0, kY = -4.0, kZ = -6.0; // Machine position of work zero
    static double height(double x, double y) { // Work coordinates, 0 at the work zero
        return 0.02 * x - 0.03 * y + 0.15 * std::sin(x / 8.0) + 0.1 * std::sin(y / 9.0);
    }
    bool touches(double mx, double my, double mz) {
        const double x = mx - kX, y = my - kY, z = mz - kZ;
        if (stage == Probing) return z < height(x, y) || (x > -12.0 && x < -4.0 && z < 20.0); // The clamp
        if (stage == Engraving && z < height(x, y) + 1.0) {
            std::lock_guard<std::mutex> lock(mutex);
            way.push_back({x, y, z});
        }
        return false;
    }
    std::mutex mutex;
    std::vector<std::array<double, 3>> way;
};

inline void surfaceSettings(core::MachineConfig& cfg) {
    cfg.probe.probe_pin = 5;
    cfg.probe.fast_feed_mm_min = 300.0;
    cfg.probe.surface_clearance_z_mm = 3.0;
    cfg.probe.surface_max_depth_below_zero_mm = 3.0;
}

// Measures the surface from a start high up beside the clamp, then engraves 0.2 mm deep. Empty when all of it is right
inline std::string runHeightMapCase(UnevenSurface& s, const ProbingRig& rig) {
    std::string why;
    char buf[200];
    auto fail = [&](const char* format, auto... args) { std::snprintf(buf, sizeof(buf), format, args...); why += std::string("  ") + buf + "\n"; };
    auto mdi = [&](const char* line) { if (!rig.c.executeMdiCommand(line) || !rig.idle(20000)) fail("refused: %s", line); };
    rig.c.setWorkspaceOffset(0, {s.kX, s.kY, s.kZ, 0.0});
    if (!rig.c.loadGCodeString("G21 G90 G54\nG0 Z5\nG0 X0 Y0\nM3 S10000\nG1 Z-0.2 F300\nG1 X24 F900\nG1 Y18\nG1 X0 Y0\nG0 Z5\nM30\n")) fail("not loaded");
    mdi("G0 Z30");
    mdi("G0 X-16 Y-2");
    s.stage = UnevenSurface::Probing;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const double smooth = 0.5;
    rig.c.startSurfaceProbing(0.0, 24.0, 0.0, 18.0, 5, 4, smooth);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(100);
    while (rig.c.getTelemetry().surface_probing_active && std::chrono::steady_clock::now() < end) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!rig.idle(5000)) fail("height map not finished");
    const auto map = rig.c.getSurfaceHeightMap();
    double worst = 0.0;
    for (int j = 0; map.is_valid && j < 4; ++j) {
        for (int i = 0; i < 5; ++i) worst = std::max(worst, std::abs(map.grid_z[static_cast<size_t>(j * 5 + i)] - s.height(i * 6.0, j * 6.0)));
    }
    if (!map.is_valid) fail("no height map: %s", rig.c.getTelemetry().active_fault_message.c_str());
    if (worst > 0.012) fail("height map is up to %.3f mm off", worst);
    if (rig.crashes() != 0) fail("drove into the clamp");
    if (!rig.c.getTelemetry().surface_compensation_active) fail("the program does not follow the surface");
    s.stage = UnevenSurface::Engraving;
    rig.c.startJob();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    if (!rig.idle(60000)) fail("the job did not end");
    std::lock_guard<std::mutex> lock(s.mutex);
    double deep = -1e9, high = 1e9;
    size_t cuts = 0;
    for (const auto& p : s.way) {
        const double depth = s.height(p[0], p[1]) - p[2];
        deep = std::max(deep, depth);
        if (std::hypot(p[0], p[1]) < 0.3) continue; // Goes down and up here
        ++cuts;
        high = std::min(high, depth);
    }
    if (cuts < 40 || deep > 0.225 || high < 0.175) fail("0.2 mm deep in the program, %.3f to %.3f mm on the workpiece (%zu points)", high, deep, cuts);
    return why;
}

} // namespace rnr::test
