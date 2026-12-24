// Regression tests for the findings of docs/CODE_REVIEW_FINDINGS.md (one block per finding).
// The checks use CHECK(): unlike assert() they are never compiled out, and a failure names the line.
#include "core/controller/motion_controller.h"
#include "core/controller/rnr_controller.h"
#include "core/gcode/gcode_parser.h"
#include "core/controller/program_check.h"
#include "core/planner/trajectory_planner.h"
#include "core/scripting/script_runner.h"
#include "ui_common/keyboard_jog.h"
#include "ui_common/lua_guide_examples.h"
#include "ui_common/manual_doc.h"
#include "ui_common/mdi_history.h"
#include "ui_common/settings_match.h"
#include "ui_common/steps_calibration.h"
#include "host_watch.h"
#include "core/board/board_registry.h"
#include "core/transport/byte_stream.h"
#include "core/board/board_driver.h"
#include "core/util/png_decode.h"
#include "core/util/utf8_path.h"
#include "core/config/settings_manager.h"
#include "core/config/mach3_xml_importer.h"
#include "core/board/grbl/grbl_messages.h"
#include "core/scripting/script_path_helper.h"
#include "core/gcode/gcode_parser.h"
#include "gcode_reference.h"
#include "virtual_workpiece.h"
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <deque>
#include <functional>
#include <optional>
#include <tuple>
#include <mutex>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

std::atomic<int> g_checks{0}; // Some tests run several machines side by side
std::atomic<int> g_failures{0};

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        ++g_checks;                                                                              \
        if (!(cond)) {                                                                           \
            ++g_failures;                                                                        \
            std::fprintf(stderr, "  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                                        \
    } while (0)

// For checks that only hold on a computer that keeps up with the emulated board (host_watch.h)
template <typename Body>
void keepingUp(const Body& body) { whileHostKeepsUp(g_checks, g_failures, body); }

bool waitUntil(const std::function<bool()>& pred, int timeout_ms = 5000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}

using rnr::core::ControllerState;
using rnr::gcode::GCodeParser;

// A laser controller in the simulator with the interlock inputs off, ready to run
void makeLaser(rnr::core::RnRController& c, uint16_t s_max = 1000) {
    auto cfg = c.getConfig();
    cfg.is_mill = false;
    cfg.operation_mode = rnr::core::OperationMode::Laser;
    cfg.laser.chiller_flow_pin = 0;
    cfg.laser.door_interlock_pin = 0;
    cfg.laser.laser_fault_pin = 0;
    cfg.laser.dynamic_power_m4 = false;
    cfg.laser.s_max = s_max;
    c.applyConfig(cfg);
    c.resetFromEStop();
}

// Runs the loaded program and records the laser power seen on every program line
std::vector<std::vector<float>> runAndSamplePower(rnr::core::RnRController& c, size_t lines) {
    std::vector<std::vector<float>> per_line(lines);
    c.startJob();
    waitUntil([&] { return c.getTelemetry().state == ControllerState::RunningGCode; }, 2000);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (std::chrono::steady_clock::now() < deadline) {
        const auto t = c.getTelemetry();
        if (t.state != ControllerState::RunningGCode && t.state != ControllerState::DwellPierce) break;
        if (t.active_gcode_line_index < lines) per_line[t.active_gcode_line_index].push_back(t.live_laser_power_pct);
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
    return per_line;
}

void testA1LaserS0() {
    std::cout << "[A1] Laser S0 is beam off, no S is full power, S max is configurable\n";
    // Parser: S0 is a programmed value
    {
        const auto r = GCodeParser::parse("G21 G90\nG1 X1 F100\nM4 S0\nG1 X10\nS250\nG1 X20\n");
        CHECK(!r.hasErrors());
        CHECK(r.segments.size() == 3);
        CHECK(!r.segments[0].spindle_s_set);
        CHECK(r.segments[1].spindle_s_set && r.segments[1].spindle_rpm == 0);
        CHECK(r.segments[2].spindle_s_set && r.segments[2].spindle_rpm == 250);
    }
    // Power helpers
    {
        rnr::core::LaserConfig lz;
        CHECK(rnr::core::laserPowerPctForS(lz, false, 0) == 100.0);
        CHECK(rnr::core::laserPowerPctForS(lz, true, 0) == 0.0);
        CHECK(rnr::core::laserPowerPctForS(lz, true, 500) == 50.0);
        CHECK(rnr::core::laserPowerPctForS(lz, true, 2000) == 100.0);
        lz.s_max = 255;
        CHECK(std::abs(rnr::core::laserPowerPctForS(lz, true, 255) - 100.0) < 1e-9);
        lz.min_duty_pct = 10.0f;
        CHECK(rnr::core::laserDutyPctForPower(lz, 0.0) == 0.0);   // Off stays off despite the striking threshold
        CHECK(rnr::core::laserDutyPctForPower(lz, 100.0) == 100.0);
        CHECK(std::abs(rnr::core::laserDutyPctForPower(lz, 50.0) - 55.0) < 1e-9);
    }
    // Controller (simulator, RNR slice path): no power on the S0 line
    {
        rnr::core::RnRController c;
        makeLaser(c);
        CHECK(c.loadGCodeString("G21 G90\nM3 S500\nG1 X10 F1200\nG1 X20 S0\nG1 X30 S500\nM5\n"));
        const auto p = runAndSamplePower(c, 6);
        float max_s0 = 0.0f, max_s500 = 0.0f;
        for (float v : p[3]) max_s0 = std::max(max_s0, v);
        for (float v : p[2]) max_s500 = std::max(max_s500, v);
        CHECK(!p[3].empty());
        CHECK(max_s0 == 0.0f);
        CHECK(max_s500 > 49.0f && max_s500 < 51.0f);
    }
    // S for 100 % power = 255
    {
        rnr::core::RnRController c;
        makeLaser(c, 255);
        CHECK(c.loadGCodeString("G21 G90\nM3 S255\nG1 X10 F1200\nM5\n"));
        const auto p = runAndSamplePower(c, 4);
        float mx = 0.0f;
        for (float v : p[2]) mx = std::max(mx, v);
        CHECK(mx > 99.0f);
    }
    // Program check warns about S above S max in laser mode
    {
        rnr::core::MachineConfig cfg;
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Laser;
        cfg.laser.s_max = 255;
        rnr::core::MachineCheckInput in;
        const auto r = std::make_shared<const rnr::gcode::ParseResult>(GCodeParser::parse("G21\nM3 S1000\nG1 X10 F500\nM5\n"));
        const auto check = rnr::core::buildProgramCheck(r, &cfg, in);
        bool warned = false;
        for (const auto& w : check.issues) warned = warned || w.text.find("S1000 is above") != std::string::npos;
        CHECK(warned);
    }
}


// A3: HOME ALL with the home script enabled runs home_all.lua, which homes with cnc.home()
void testA3HomeScript() {
    std::cout << "[A3] Home script homes every axis through cnc.home()\n";
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.scripting.home_script_enabled = true;
    cfg.scripting.home_script_path = "scripts/mill/home_all.lua";
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    std::vector<std::string> errors;
    std::mutex m;
    c.setScriptLogCallback([&](const std::string& msg, bool is_err) {
        if (is_err) { std::lock_guard<std::mutex> lock(m); errors.push_back(msg); }
    });
    c.homeAllAxes();
    CHECK(waitUntil([&] { return c.isScriptRunning(); }, 2000));
    CHECK(waitUntil([&] { return !c.isScriptRunning(); }, 30000));
    const auto t = c.getTelemetry();
    CHECK(t.axis_homed[0] && t.axis_homed[1] && t.axis_homed[2]);
    CHECK(errors.empty());
    for (const auto& e : errors) std::cout << "  script error: " << e << "\n";
    // A single axis always uses the built-in cycle (no script)
    c.homeAxis(rnr::core::Axis::X);
    CHECK(!c.isScriptRunning());
    CHECK(c.getTelemetry().state == ControllerState::Homing);
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 20000));
}

// Every cnc.<name> used by a shipped script or a Lua guide example exists
void testScriptsUseOnlyTheApi() {
    std::cout << "[A3] Shipped scripts and guide examples call only registered cnc.* functions\n";
    std::set<std::string> used;
    const std::regex re(R"(cnc\.([a-z_]+))");
    auto scan = [&](const std::string& text) {
        for (std::sregex_iterator it(text.begin(), text.end(), re), end; it != end; ++it) used.insert((*it)[1]);
    };
    size_t files = 0;
    std::error_code ec;
    for (const auto& e : std::filesystem::recursive_directory_iterator("scripts", ec)) {
        if (e.path().extension() != ".lua") continue;
        std::ifstream f(e.path());
        std::stringstream ss;
        ss << f.rdbuf();
        scan(ss.str());
        ++files;
    }
    for (const auto& ex : rnr::ui::guide_examples::kAll) scan(ex.code);
    CHECK(files > 10);
    rnr::core::RnRController c;
    rnr::scripting::ScriptRunner runner(&c);
    for (const auto& name : used) {
        std::string err;
        const bool ok = runner.runStringBlocking("assert(cnc." + name + " ~= nil)", &err);
        CHECK(ok);
        if (!ok) std::cout << "  missing: cnc." << name << "\n";
    }
}

// What a script gives the program is checked: 0/0 became an offset, 0 switched the spindle on, tool 65537 was tool 1, and a
// zero refused because the machine moved went unnoticed
void testScriptArguments() {
    std::cout << "[Scripts] Wrong values are errors, 0 means off, a refused zero stops the script\n";
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.probe.probe_pin = 5;
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    rnr::scripting::ScriptRunner runner(&c);
    std::string err;
    for (const char* wrong : {"cnc.set_work_pos('X', 0/0)", "cnc.set_work_pos('X', math.huge)", "cnc.set_feed_override(0/0)", "cnc.probe('Z', 0/0, 100)",
                              "cnc.probe('Z', -5, 0)", "cnc.probe('Z', -5, 0/0)", "cnc.set_output(5, true)", "cnc.set_output(1, 'off')",
                              "cnc.get_output(0)", "cnc.get_input(13)", "cnc.set_spindle('off')", "cnc.measure_tool_length(65537)",
                              "cnc.get_tool_length(-1)", "cnc.wait_idle(0/0)", "cnc.input_number('a', 'b', 0/0)"}) {
        const bool refused = !runner.runStringBlocking(wrong, &err);
        CHECK(refused);
        if (!refused) std::cout << "  accepted: " << wrong << "\n";
    }
    CHECK(c.getTelemetry().feed_override_pct == 100.0f && std::isfinite(c.getTelemetry().work_offset_mm[0]));
    CHECK(runner.runStringBlocking("cnc.set_spindle(true); assert(cnc.is_spindle_on()); cnc.set_spindle(0); assert(not cnc.is_spindle_on())", &err));
    CHECK(runner.runStringBlocking("cnc.set_output(3, 1); assert(cnc.get_output(3)); cnc.set_output(3, 0); assert(not cnc.get_output(3))", &err));
    std::thread user([&] { // Presses OK
        rnr::scripting::PromptRequest req;
        if (waitUntil([&] { return runner.pendingPrompt(req); }, 5000)) runner.submitPromptResponse("OK", req.input_default);
    });
    CHECK(runner.runStringBlocking("assert(cnc.input_number('a', 'b', 1234.5678) == 1234.5678)", &err));
    user.join();
    CHECK(!runner.runStringBlocking("cnc.gcode('G1 X5 F600'); cnc.zero_axis('X')", &err));
    CHECK(err.find("the machine is moving") != std::string::npos);
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 5000));
    CHECK(runner.runStringBlocking("cnc.zero_axis('X'); cnc.set_work_pos('Y', 12.5); assert(math.abs(cnc.get_work_pos().y - 12.5) < 0.001)", &err));
    // Nearly 1.6 s with a coarse system clock: every 10 ms were waited for on their own
    const auto start = std::chrono::steady_clock::now();
    CHECK(runner.runStringBlocking("cnc.sleep_ms(1000)", &err));
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    CHECK(s >= 0.999 && s < 1.3);
    // A typing error that would take days: all of the move was planned at once, which took all memory
    CHECK(!c.executeMdiCommand("G1 X99999999 F1") && !c.executeMdiCommand("G4 P9000000"));
    CHECK(c.getTelemetry().active_fault_message.find("hours") != std::string::npos);
    CHECK(c.getTelemetry().state == ControllerState::Idle);
}

// A4: an unknown axis is an error, not X
void testA4Axis() {
    std::cout << "[A4] Lua axis arguments are checked\n";
    rnr::core::RnRController c;
    CHECK(c.resetFromEStop());
    rnr::scripting::ScriptRunner runner(&c);
    std::string err;
    CHECK(!runner.runStringBlocking("cnc.zero_axis('B')", &err));
    CHECK(err.find("axis must be") != std::string::npos);
    CHECK(!runner.runStringBlocking("cnc.set_work_pos(nil, 0)", &err));
    CHECK(!runner.runStringBlocking("cnc.zero_axis(4)", &err));
    CHECK(!runner.runStringBlocking("cnc.set_spindle_rpm(-1)", &err));
    CHECK(runner.runStringBlocking("cnc.set_work_pos('y', 12.5)", &err));
    CHECK(runner.runStringBlocking("cnc.set_work_pos(2.0, 3)", &err));
    const auto t = c.getTelemetry();
    CHECK(std::abs(t.work_pos_mm[1] - 12.5) < 1e-9);
    CHECK(std::abs(t.work_pos_mm[2] - 3.0) < 1e-9);
}

// A12 / A13: cancellation cannot be caught, and every run starts from a fresh Lua state
void testA12A13Sandbox() {
    std::cout << "[A12/A13] Script cancel cannot be caught; no globals leak between runs\n";
    rnr::core::RnRController c;
    rnr::scripting::ScriptRunner runner(&c);
    std::string err;
    CHECK(runner.runStringBlocking("leaked_global = 5", &err));
    CHECK(runner.runStringBlocking("assert(leaked_global == nil)", &err));
    CHECK(runner.runStringBlocking("cnc.gcode = nil", &err));
    CHECK(runner.runStringBlocking("assert(type(cnc.gcode) == 'function')", &err));
    CHECK(runner.runStringBlocking("assert(debug.sethook == nil and type(debug.traceback) == 'function')", &err));
    // load / loadfile: text chunks only; an environment table is passed on
    CHECK(runner.runStringBlocking("assert(load('return 7')() == 7)\n"
                                   "local e = {}\n"
                                   "load('x = 1', 'c', 't', e)()\n"
                                   "assert(e.x == 1 and x == nil)\n"
                                   "assert(not load(string.dump(function() end)))", &err));
    CHECK(runner.runStringBlocking("assert(select('#', pcall(function() return 1, 2 end)) == 3)", &err));
    for (const char* code : {"while true do pcall(function() cnc.sleep_ms(1) end) end",
                             "while true do pcall(function() local x = 0 for i = 1, 1000 do x = x + i end end) end",
                             "while true do coroutine.resume(coroutine.create(function() cnc.sleep_ms(1) end)) end",
                             "while true do xpcall(function() cnc.sleep_ms(1) end, function(e) return e end) end"}) {
        CHECK(runner.runStringAsync(code));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        CHECK(runner.isRunning());
        runner.cancel();
        const bool stopped = waitUntil([&] { return !runner.isRunning(); }, 2000);
        CHECK(stopped);
        if (!stopped) std::cout << "  not cancellable: " << code << "\n";
        waitUntil([&] { return runner.runStringBlocking("x = 1"); }, 2000);
    }
}

// A6: many small feed override steps add up
void testA6FeedOverrideSteps() {
    std::cout << "[A6] Small feed override steps reach the planner\n";
    rnr::core::RnRController c;
    CHECK(c.resetFromEStop());
    CHECK(c.loadGCodeString("G21 G90\nG1 X900 F3000\n"));
    c.startJob();
    CHECK(waitUntil([&] { return c.getTelemetry().current_feed_mm_min > 2950.0; }, 5000));
    for (int i = 1; i <= 20; ++i) {
        c.setFeedOverride(100.0f + 0.3f * static_cast<float>(i)); // 0.3 % steps up to 106 %
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    const double feed = c.getTelemetry().current_feed_mm_min;
    CHECK(feed > 3150.0 && feed < 3210.0);
    if (!(feed > 3150.0)) std::cout << "  feed " << feed << " mm/min\n";
    c.stopJob();
}

// A9: a probe sequence ending during a tool change hold returns to the hold, not to Idle
void testA9RestState() {
    std::cout << "[A9] Probing cancelled during a tool change hold returns to the hold\n";
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.scripting.m6_script_enabled = false;
    cfg.tool_change.move_to_park_xy = false;
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    CHECK(c.loadGCodeString("G21 G90\nG0 X5\nT2 M6\nG0 X10\n"));
    c.startJob();
    CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::ToolChangeHold; }, 8000));
    CHECK(c.getTelemetry().pending_tool_number == 2);
    c.startSurfaceProbing(0.0, 10.0, 0.0, 10.0, 2, 2);
    CHECK(waitUntil([&] { return c.getTelemetry().surface_probing_active; }, 2000));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    c.cancelSurfaceProbing();
    CHECK(waitUntil([&] { return !c.getTelemetry().surface_probing_active; }, 5000));
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::ToolChangeHold; }, 3000)); // Once the axes rest
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto t = c.getTelemetry();
    CHECK(t.state == ControllerState::ToolChangeHold);
    CHECK(t.pending_tool_number == 2);
}

// A tool change typed in the MDI field ends with the new tool in place. It must never start the loaded program: the M6
// script and Cycle Start both ended a tool change by starting the job, also when no program had asked for it.
void testTypedToolChange() {
    std::cout << "[M6] A typed tool change does not start the loaded program\n";
    const std::string program = "G21 G90\nG1 X5 F1500\nG1 X10\nG1 X15\nG1 X20\n";
    const auto setup = [](rnr::core::RnRController& c, bool script) {
        auto cfg = c.getConfig();
        cfg.is_mill = true;
        cfg.scripting.m6_script_enabled = script;
        cfg.tool_change.move_to_park_xy = false;
        c.applyConfig(cfg);
        CHECK(c.resetFromEStop());
    };
    const auto idle = [](rnr::core::RnRController& c) {
        return waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle && !c.isScriptRunning(); }, 8000);
    };
    // Nothing starts by itself afterwards, and the program stays on its line
    const auto staysIdle = [](rnr::core::RnRController& c, size_t line, size_t segment) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
        bool ok = true;
        while (ok && std::chrono::steady_clock::now() < until) {
            const auto t = c.getTelemetry();
            ok = t.state == ControllerState::Idle && std::abs(t.work_pos_mm[0]) < 1e-6 && t.active_gcode_line_index == line &&
                 t.active_segment_index == segment;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const auto t = c.getTelemetry();
        if (!ok) {
            std::cout << "  state " << static_cast<int>(t.state) << ", X " << t.work_pos_mm[0] << ", line " << t.active_gcode_line_index
                      << " (was " << line << "), segment " << t.active_segment_index << " (was " << segment << ")\n";
        }
        return ok && t.current_tool_number == 2 && t.pending_tool_number == 0;
    };

    for (const bool script : {true, false}) {
        rnr::core::RnRController c;
        setup(c, script);
        CHECK(c.loadGCodeString(program));
        c.setNextGCodeLine(3);
        const auto before = c.getTelemetry();
        CHECK(before.active_gcode_line_index == 3);
        CHECK(c.executeMdiCommand("T2 M6"));
        if (script) {
            CHECK(waitUntil([&] { return c.getTelemetry().has_script_prompt; }, 8000));
            CHECK(c.getTelemetry().state == ControllerState::ToolChangeHold);
            c.submitScriptPromptResponse("T2 already probed");
        } else {
            CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::ToolChangeHold; }, 8000));
            c.startJob(); // The button in the bar and Cycle Start: the tool is in
        }
        CHECK(idle(c));
        CHECK(staysIdle(c, before.active_gcode_line_index, before.active_segment_index));
        // The next Cycle Start is an ordinary one, from the line that was set
        c.startJob();
        CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::RunningGCode; }, 2000));
        CHECK(c.getTelemetry().active_segment_index >= before.active_segment_index);
        CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::Idle && std::abs(t.work_pos_mm[0] - 20.0) < 1e-3; }, 15000));
    }
    {
        // Without a program the change can be confirmed too
        rnr::core::RnRController c;
        setup(c, false);
        CHECK(c.executeMdiCommand("T2 M6"));
        CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::ToolChangeHold; }, 8000));
        c.startJob();
        CHECK(idle(c));
        CHECK(c.getTelemetry().current_tool_number == 2);
    }
    for (const bool script : {true, false}) {
        // A change the program asked for still continues the program. Another one typed meanwhile is refused.
        rnr::core::RnRController c;
        setup(c, script);
        CHECK(c.loadGCodeString("G21 G90\nG1 X5 F1500\nT2 M6\nG1 X10\n"));
        c.startJob();
        CHECK(waitUntil([&] {
            const auto t = c.getTelemetry();
            return t.state == ControllerState::ToolChangeHold && (!script || t.has_script_prompt);
        }, 10000));
        const auto held = c.getTelemetry();
        CHECK(!c.executeMdiCommand("T3 M6"));
        CHECK(c.getTelemetry().active_fault_message.find("tool change") != std::string::npos);
        CHECK(c.getTelemetry().pending_tool_number == 2);
        CHECK(c.getTelemetry().active_segment_index == held.active_segment_index);
        if (script) c.submitScriptPromptResponse("T2 already probed");
        else c.startJob();
        CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::Idle && std::abs(t.work_pos_mm[0] - 10.0) < 1e-3; }, 15000));
        CHECK(c.getTelemetry().current_tool_number == 2);
    }
}

// M6 Mode "Auto Toolchanger" and "Ignore M6" on the RNR board, and the tool the readout shows
void testToolChangeModes() {
    std::cout << "[M6] Auto toolchanger, ignored M6, and the tool in the spindle\n";
    const std::string program = "G21 G90\nM3 S1000\nG1 X5 F1500\nT2 M6\nM3\nG1 X10\n";
    const std::string script = (std::filesystem::temp_directory_path() / "breakout_test_atc.lua").string();
    { std::ofstream(script) << "cnc.gcode('G90 G1 Z3 F1500')\ncnc.wait_idle()\nreturn true\n"; }
    struct Case { rnr::core::ToolChangeMode mode; bool script; };
    for (const Case k : {Case{rnr::core::ToolChangeMode::IgnoreM6, true}, Case{rnr::core::ToolChangeMode::AutoAtc, false},
                         Case{rnr::core::ToolChangeMode::AutoAtc, true}}) {
        for (const bool typed : {false, true}) {
            rnr::core::RnRController c;
            auto cfg = c.getConfig();
            cfg.is_mill = true;
            cfg.spindle_ramp_up_s = 0.1;
            cfg.tool_change.mode = k.mode;
            cfg.tool_change.atc_dwell_seconds = 0.6;
            cfg.scripting.m6_script_enabled = k.script;
            cfg.scripting.m6_script_path = script;
            c.applyConfig(cfg);
            CHECK(c.resetFromEStop());
            c.selectToolInSpindle(7);
            if (typed) {
                CHECK(c.executeMdiCommand("M3 S1000"));
                CHECK(c.executeMdiCommand("T2 M6"));
            } else {
                CHECK(c.loadGCodeString(program));
                c.startJob();
            }
            bool held = false, off = false;
            const double end_x = typed ? 0.0 : 10.0;
            const bool runs_script = k.mode == rnr::core::ToolChangeMode::AutoAtc && k.script;
            const double end_z = (runs_script && typed) ? 3.0 : 0.0; // The program goes back to its own height
            double top_z = 0.0;
            const int tool = (typed && k.mode == rnr::core::ToolChangeMode::IgnoreM6) ? 7 : 2;
            std::this_thread::sleep_for(std::chrono::milliseconds(60));
            const bool done = waitUntil([&] {
                const auto t = c.getTelemetry();
                held = held || (t.state == ControllerState::ToolChangeHold && !runs_script);
                top_z = std::max(top_z, t.work_pos_mm[2]);
                off = off || (!t.torch_or_spindle_on && t.state != ControllerState::Idle && (typed || t.work_pos_mm[0] > 4.999));
                return t.state == ControllerState::Idle && !c.isScriptRunning() && std::abs(t.work_pos_mm[0] - end_x) < 1e-3 &&
                       std::abs(t.work_pos_mm[2] - end_z) < 1e-3 && t.current_tool_number == tool;
            }, 8000);
            CHECK(done);
            CHECK(!held);
            CHECK((top_z > 2.9) == runs_script);
            CHECK(off == (k.mode == rnr::core::ToolChangeMode::AutoAtc));
            if (!done || held) {
                const auto t = c.getTelemetry();
                std::cout << "  mode " << static_cast<int>(k.mode) << ", script " << k.script << ", typed " << typed << ": state "
                          << static_cast<int>(t.state) << ", X " << t.work_pos_mm[0] << ", Z " << t.work_pos_mm[2] << ", tool "
                          << t.current_tool_number << ", " << t.active_fault_message << "\n";
            }
        }
    }
    {
        // A program without a tool change does not say which tool is in the spindle
        rnr::core::RnRController c;
        CHECK(c.resetFromEStop());
        c.selectToolInSpindle(3);
        CHECK(c.loadGCodeString("G21 G90\nG1 X5 F1500\nG1 X10\n"));
        c.startJob();
        CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::Idle && std::abs(t.work_pos_mm[0] - 10.0) < 1e-3; }, 8000));
        CHECK(c.getTelemetry().current_tool_number == 3);
    }
    std::error_code ec;
    std::filesystem::remove(script, ec);
}

// A10: a refused MDI line changes nothing (no work offset switch)
void testA10MdiRollback() {
    std::cout << "[A10] A refused MDI line does not switch the work offset\n";
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.axes[0].soft_limits_enabled = true;
    cfg.axes[0].soft_limit_min_mm = -1.0;
    cfg.axes[0].soft_limit_max_mm = 100.0;
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    c.homeAllAxes();
    CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.axis_homed[0] && t.state == ControllerState::Idle; }, 20000));
    CHECK(c.getTelemetry().active_workspace == 0);
    CHECK(!c.executeMdiCommand("G55 G1 X500 F100")); // Outside the soft limits
    CHECK(c.getTelemetry().active_workspace == 0);
    CHECK(!c.executeMdiCommand("G56 G1 X10 Q"));      // Bad word
    CHECK(c.getTelemetry().active_workspace == 0);
    CHECK(c.executeMdiCommand("G55"));                // Accepted: switches
    CHECK(c.getTelemetry().active_workspace == 1);
}

// A15: opening a slow connection never blocks the machine lock (UI, motion tick)
class SlowStream : public rnr::transport::IByteStream {
public:
    bool open(const rnr::transport::ConnectionTarget&, const rnr::transport::StreamOptions&, std::string* err) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        if (err) *err = "Cannot connect to 10.0.0.99:23";
        return false;
    }
    void close() override {}
    bool isOpen() const override { return false; }
    long read(uint8_t*, size_t, uint32_t) override { return -1; }
    bool write(const uint8_t*, size_t) override { return false; }
    bool accessesRealHardware() const override { return false; }
};

void testA15AsyncConnect() {
    std::cout << "[A15] Connecting to a slow board does not block the controller\n";
    rnr::transport::registerStreamFactory("slow", [] { return std::make_unique<SlowStream>(); });
    {
        rnr::core::MachineController c(nullptr, false);
        auto cfg = c.getConfig();
        cfg.board_id = rnr::board::kGrblHalBoardId;
        auto& prof = cfg.board_profiles[cfg.board_id];
        prof.set("transport", "slow");
        prof.set("address", "10.0.0.99:23");
        c.applyConfig(cfg);
        const auto t0 = std::chrono::steady_clock::now();
        c.connect();
        const auto connect_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        CHECK(connect_ms < 500);
        const auto t1 = std::chrono::steady_clock::now();
        (void)c.getTelemetry();
        CHECK(std::chrono::steady_clock::now() - t1 < std::chrono::milliseconds(200));
        CHECK(c.getTelemetry().board_connecting);
        CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Disconnected; }, 5000));
        const auto msg = c.getTelemetry().active_fault_message;
        CHECK(msg.find("Cannot connect") != std::string::npos);
        if (msg.find("Cannot connect") == std::string::npos) std::cout << "  message: " << msg << "\n";
    }
    rnr::transport::unregisterStreamFactory("slow");
}

// A17: a file without moves keeps the loaded program
void testA17EmptyProgram() {
    std::cout << "[A17] A program without moves does not replace the loaded one\n";
    rnr::core::RnRController c;
    CHECK(c.loadGCodeString("G21 G90\nG1 X10 F500\n"));
    const auto before = c.getProgram();
    CHECK(!c.loadGCodeString("(only a comment)\n%\n"));
    CHECK(c.getProgram() == before);
    CHECK(c.getTelemetry().active_fault_message.find("no moves") != std::string::npos);
    CHECK(c.loadGCodeString("G21\nG1 X10\n")); // Errors (no feed): loaded so the errors can be shown
    CHECK(c.getProgram() != before && c.getProgram()->hasErrors());
}

// A5: file names are UTF-8 everywhere, including names outside the Windows code page
void testA5Utf8Paths() {
    std::cout << "[A5] UTF-8 file names: scripts, programs, legacy names\n";
    using rnr::util::isValidUtf8;
    CHECK(isValidUtf8("plain.nc"));
    CHECK(isValidUtf8("\xC3\xA9\xC5\x91")); // e acute, o double acute
    CHECK(!isValidUtf8("\xE9.nc"));          // Latin-1 e acute
    CHECK(!isValidUtf8("\xC3"));             // Truncated
    CHECK(rnr::util::utf8FromLegacy("plain.nc") == "plain.nc");
#ifdef _WIN32
    CHECK(isValidUtf8(rnr::util::utf8FromLegacy("\xE9.nc")));
#endif
    // A folder named with e acute, o double acute and a Cyrillic letter (not in any single ANSI code page)
    const std::string dir_utf8 = rnr::util::pathToUtf8(std::filesystem::temp_directory_path()) +
                                 "/BreakoutCNC_t\xC3\xA9st_\xC5\x91_\xD0\x96";
    const auto dir = rnr::util::pathFromUtf8(dir_utf8);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    CHECK(!ec);
    {
        std::ofstream lib(dir / "lib.lua");
        lib << "return { value = 42 }\n";
        std::ofstream main(dir / "main.lua");
        main << "local here = ...\nlocal lib = dofile(cnc.resolve_path(DIR .. '/lib.lua'))\nassert(lib.value == 42)\n";
    }
    const std::string script = dir_utf8 + "/main.lua";
    CHECK(rnr::scripting::resolveScriptPath(script) == rnr::util::pathToUtf8(std::filesystem::absolute(rnr::util::pathFromUtf8(script))));
    rnr::core::RnRController c;
    rnr::scripting::ScriptRunner runner(&c);
    std::string err;
    CHECK(runner.runStringBlocking("DIR = [[" + dir_utf8 + "]]\nlocal f = assert(loadfile([[" + script + "]]))\nf()", &err));
    if (!err.empty()) std::cout << "  " << err << "\n";
    CHECK(runner.runFileBlocking(rnr::scripting::resolveScriptPath(script), &err) == false); // DIR is not set in a fresh run
    std::filesystem::remove_all(dir, ec);
}

// A11: a modal G2 / G3 line with only I / J is an arc
void testA11ModalArc() {
    std::cout << "[A11] A modal arc line without X / Y is executed\n";
    const auto r = rnr::gcode::GCodeParser::parse("G21 G90\nG0 X10 Y0\nG2 X10 Y0 I-10 J0 F500\nI-10 J0\n");
    CHECK(!r.hasErrors());
    CHECK(r.arcs.size() == 2);
}

// P2: copies of a program share its source lines; a tool change finds its description by tool number
void testP2SharedProgram() {
    std::cout << "[P2] Program copies share the source lines; tool descriptions by tool number\n";
    const auto r = rnr::gcode::GCodeParser::parse("(T2 D=6 flat end mill)\nG21 G90\nG0 X1\nT2 M6\nG0 X2\n");
    const rnr::gcode::ParseResult copy = r;
    CHECK(copy.lines.data() == r.lines.data());
    CHECK(copy.lines.size() == 5 && copy.lines[3] == "T2 M6");
    CHECK(r.tool_descriptions.count(2) == 1);
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.scripting.m6_script_enabled = false;
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    CHECK(c.loadGCodeString("(T2 D=6 flat end mill)\nG21 G90\nG0 X1\nT2 M6\nG0 X2\n"));
    c.startJob();
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::ToolChangeHold; }, 8000));
    CHECK(c.getTelemetry().pending_tool_description.find("flat end mill") != std::string::npos);
    c.stopJob();
}

// P2: G53 / G28 end points live in ParseResult::machine_targets. A job resolves them through its frame when it runs
// (the work offset changed after loading must not move the machine target), and a frame without the table refuses
// the job instead of running to the parse-time preview.
void testP2MachineTargetTable() {
    std::cout << "[P2] Machine-coordinate targets in a side table\n";
    using namespace rnr::core;
    CHECK(sizeof(ToolpathSegment) <= 136);
    const auto r = rnr::gcode::GCodeParser::parse("G21 G90\nG0 X5\nG53 G0 Z-3\nG28 G91 X0\nG90\nG0 X1\n");
    CHECK(!r.hasErrors());
    // G53 Z-3: Z held. G28 X0: X and Z held. G0 X1 names X again: only Z held.
    CHECK(r.machine_targets.size() == 3);
    size_t with_target = 0;
    for (const auto& s : r.segments) {
        if (!s.hasMachineTarget()) continue;
        ++with_target;
        CHECK(s.machine_target < r.machine_targets.size());
    }
    CHECK(with_target == 3);
    CHECK(r.machine_targets[0].axes_mask == 0x04 && r.machine_targets[0].mm[2] == -3.0);
    CHECK(r.machine_targets[1].axes_mask == 0x05 && r.machine_targets[1].mm[0] == 0.0 && r.machine_targets[1].mm[2] == -3.0);
    CHECK(r.machine_targets[2].axes_mask == 0x04 && r.machine_targets[2].mm[2] == -3.0);
    CHECK(r.segments.back().machine_target == 2);
    // Z named again (even at the parse-time preview height): back in work coordinates, the move is kept
    const auto named = rnr::gcode::GCodeParser::parse("G21 G90\nG53 G0 Z0\nG0 X5\nG0 Z0\nG1 X6 F100\n");
    CHECK(!named.hasErrors() && named.machine_targets.size() == 1);
    size_t held_moves = 0;
    for (const auto& s : named.segments) held_moves += s.hasMachineTarget() ? 1 : 0;
    CHECK(held_moves == 2);                                // G53 Z0 and G0 X5
    CHECK(named.segments.size() == 4);                     // G0 Z0 has no length at parse time but is kept
    CHECK(!named.segments.back().hasMachineTarget());
    // G91 on a held axis: moves by the increment from the machine position
    const auto inc = rnr::gcode::GCodeParser::parse("G21\nG53 G0 Z-10\nG91 G0 Z2 X1\nG90\n");
    CHECK(!inc.hasErrors() && inc.machine_targets.size() == 2);
    CHECK(inc.machine_targets[1].axes_mask == 0x04 && inc.machine_targets[1].mm[2] == -8.0);
    // A drilling cycle after G28 Z0: up to R if that is higher, the XY move at that height, then Z goes to R
    const auto drill = rnr::gcode::GCodeParser::parse("G21 G90\nG28 G91 Z0\nG90\nG81 X10 Y10 Z-2 R1 F100\nG80\n");
    CHECK(!drill.hasErrors());
    CHECK(drill.segments.size() >= 5);
    CHECK(drill.segments[1].hasMachineTarget() && drill.segments[1].end_xyza_mm[0] == 0.0);
    CHECK(drill.machine_targets[drill.segments[1].machine_target].z_floors.size() == 1);
    CHECK(drill.segments[2].hasMachineTarget() && drill.segments[2].end_xyza_mm[0] == 10.0); // XY at machine Z0
    CHECK(!drill.segments[3].hasMachineTarget() && drill.segments[3].end_xyza_mm[2] == 1.0); // to the R plane

    // A frame that does not carry the table: not resolvable, the program check blocks the start
    auto prog = std::make_shared<const rnr::gcode::ParseResult>(r);
    MachineCheckInput in;
    in.frame.enabled = true;
    in.simulator = true;
    const auto& g53 = prog->segments[2];
    CHECK(g53.hasMachineTarget());
    CHECK(!rnr::planner::TrajectoryPlanner::resolvable(g53, in.frame));
    MachineConfig cfg;
    CHECK(checkProgramAgainstMachine(*prog, cfg, in).start_refusal.find("internal error") != std::string::npos);
    in.frame.machine_targets = std::shared_ptr<const std::vector<MachineTarget>>(prog, &prog->machine_targets);
    CHECK(rnr::planner::TrajectoryPlanner::resolvable(g53, in.frame));
    CHECK(checkProgramAgainstMachine(*prog, cfg, in).start_refusal.empty());
    // Disabled frame (segment coordinates as they are): nothing to resolve
    CHECK(rnr::planner::TrajectoryPlanner::resolvable(g53, rnr::planner::FrameContext{}));

    // A job: the work offset changes after loading, G53 Z-3 still ends at machine Z-3
    RnRController c;
    CHECK(c.resetFromEStop());
    c.setWorkspaceOffset(0, {0.0, 0.0, 10.0, 0.0});
    CHECK(c.loadGCodeString("G21 G90\nG0 X5 Z2\nG53 G0 Z-3\nG0 X8\nM30\n"));
    c.setWorkspaceOffset(0, {0.0, 0.0, 20.0, 0.0});
    c.startJob();
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::RunningGCode; }, 3000));
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 15000));
    const auto t = c.getTelemetry();
    CHECK(std::abs(t.machine_pos_mm[2] - (-3.0)) < 1e-3);
    CHECK(std::abs(t.machine_pos_mm[0] - 8.0) < 1e-3);
}

// M5: every setting that is written is also read back. The defaults are saved, every value in the file is changed
// (booleans flipped, numbers moved, texts extended), loaded and saved again: a line that comes back different
// belongs to a key that is not read (or is limited when it is read).
std::string mutateValue(const std::string& key, const std::string& v) {
    if (v == "0" || v == "1") return v == "0" ? "1" : "0";
    if (v == "true" || v == "false") return v == "true" ? "false" : "true";
    char* end = nullptr;
    const double d = std::strtod(v.c_str(), &end);
    if (!v.empty() && end && *end == '\0') {
        std::ostringstream os;
        os << (v.find('.') != std::string::npos ? d + 0.5 : d + 1.0);
        return os.str();
    }
    (void)key;
    return v + "x";
}

// Damaged files and lines: a number that cannot be (nan, 1e308, a lost decimal point) must not get into the motion code.
// G83 with such a depth filled the memory while the program was read
void testDamagedNumbers() {
    std::cout << "[Damaged] Impossible numbers in programs, settings, Mach3 profiles and board messages\n";
    using rnr::gcode::GCodeParser;
    for (const char* line : {"G83 X1 Y1 Z-999999 R1 Q0.2 F100", "G73 X1 Z-99999999 R1 Q0.1 F100", "G1 X999999999999 F100", "G0 Z-99999999",
                             "G1 X5 F99999999999", "G92 X999999999999999999999", "G2 X10 Y0 I99999999999 J0 F100", "G4 P999999999999"}) {
        const auto r = GCodeParser::parse(std::string("G21 G90\nG0 X0 Y0 Z5\n") + line + "\nG0 X1\n");
        CHECK(r.errors.size() == 1 && r.errors[0].line == 2 && r.segments.size() < 8);
        if (r.errors.size() != 1) std::printf("  %s: %zu errors\n", line, r.errors.size());
    }
    // Large, but possible
    CHECK(GCodeParser::parse("O99999999\nN123456789 G21 G90\nG83 X1 Y1 Z-300 R1 Q0.2 F100\nG80\nG4 P3600\nM30\n").errors.empty());

    const auto sane = [](const rnr::core::MachineConfig& c) {
        bool ok = true;
        const auto within = [&](double v, double limit) { ok = ok && std::isfinite(v) && std::abs(v) <= limit; };
        for (const auto& a : c.axes) {
            for (double v : {a.steps_per_mm, a.max_velocity_mm_s, a.acceleration_mm_s2, a.deceleration_mm_s2, a.homing_feed_mm_min}) {
                within(v, 1e6);
                ok = ok && v > 0.0;
            }
            for (double v : {a.homing_max_travel_mm, a.home_pulloff_mm, a.soft_limit_min_mm, a.soft_limit_max_mm}) within(v, 1e6);
        }
        for (const auto& offset : c.workspace_offsets_mm) for (double v : offset) within(v, 1e6);
        for (double v : {c.probe.plate_thickness_mm, c.probe.fast_feed_mm_min, c.probe.max_travel_mm, c.probe.retract_mm,
                         c.tool_change.safe_z_mm, c.tool_change.park_x_mm, c.laser.framing_speed_mm_min, c.thc.z_max_mm}) within(v, 1e6);
        for (const auto& [number, tool] : c.tool_table.tools) { within(tool.length_mm, 1e3); within(tool.diameter_mm, 1e6); }
        return ok;
    };
    // Every decimal number of a settings file in turn: the value is left out, the rest is loaded
    const std::string path = "test_damaged_numbers.ini";
    rnr::config::PersistentSettings good;
    good.machine.tool_table.tools[3].length_mm = 12.5;
    good.machine.workspace_offsets_mm[1] = {1.5, 2.5, 3.5, 0.0};
    good.machine.axes[2].steps_per_mm = 321.0;
    CHECK(rnr::config::SettingsManager::saveToFile(path, good));
    std::vector<std::string> lines;
    { std::ifstream f(path); for (std::string l; std::getline(f, l);) lines.push_back(l); }
    std::filesystem::remove(path + ".bak");
    int tried = 0, bad = 0;
    for (const char* value : {"nan", "-inf", "1e308", "-1e308", "4294967296", "-4294967296"}) {
        std::ofstream f(path);
        for (const auto& l : lines) {
            const size_t eq = l.find(" = ");
            const bool number = eq != std::string::npos && l.find_first_not_of("0123456789.-;", eq + 3) == std::string::npos && l.size() > eq + 3;
            f << (number && l.rfind("complete", 0) != 0 ? l.substr(0, eq + 3) + value : l) << "\n";
            tried += number;
        }
        f.close();
        rnr::config::PersistentSettings read;
        rnr::config::SettingsManager::loadFromFile(path, read);
        rnr::core::MachineController c(nullptr, false);
        c.applyConfig(read.machine);
        const auto& ui = read.ui;
        bad += !sane(c.getConfig()) || !sane(read.machine) || ui.window_width < 800 || ui.window_height < 600 || ui.window_width > 16384;
    }
    std::filesystem::remove(path);
    std::filesystem::remove(path + ".bak");
    CHECK(tried > 400);
    CHECK(bad == 0);

    const std::string xml = "<profile><Preferences><Units>0</Units><Steps0>1e400</Steps0><Steps1>-1e308</Steps1><Steps2>nan</Steps2>"
                            "<Vel0>1e308</Vel0><Acc0>1e308</Acc0><M0Max>1e308</M0Max><M0Min>-1e308</M0Min><M1Max>999999999999999999999</M1Max>"
                            "<M2Min>-1e300</M2Min></Preferences></profile>";
    const auto report = rnr::config::Mach3XmlImporter::importFromString(xml, rnr::core::MachineConfig{});
    rnr::core::MachineController c(nullptr, false);
    c.applyConfig(report.migrated_config);
    CHECK(sane(c.getConfig()));

    rnr::core::RnRController typed;
    CHECK(typed.resetFromEStop());
    for (const char* line : {"G92 Z999999999999999999999", "G10 L2 P1 X99999999999", "G43 H99999999999", "G1 X5 F999999999999"}) {
        CHECK(!typed.executeMdiCommand(line));
        CHECK(typed.getTelemetry().active_fault_message.find("too large") != std::string::npos);
    }
    CHECK(typed.getTelemetry().work_offset_mm == (std::array<double, 4>{}));

    // A work offset that is too large is refused as a whole, wherever it comes from
    const auto refused = [&](const char* what, const std::function<void()>& set) {
        typed.setWorkspaceOffset(0, {1.0, 2.0, 3.0, 4.0});
        set();
        const auto t = typed.getTelemetry();
        const bool ok = t.workspace_offsets_mm[0] == (std::array<double, 4>{1.0, 2.0, 3.0, 4.0}) &&
                        t.active_fault_message.find("too large") != std::string::npos;
        CHECK(ok);
        if (!ok) std::printf("  %s: X%g, %s\n", what, t.workspace_offsets_mm[0][0], t.active_fault_message.c_str());
    };
    refused("dialog", [&] { typed.setWorkspaceOffset(0, {5.0, 5.0, 999999999.0, 5.0}); });
    refused("one axis", [&] { typed.setWorkspaceOffsetAxis(0, rnr::core::Axis::X, -2e6); });
    refused("position", [&] { typed.setWorkPosition(rnr::core::Axis::Y, 2e6); });
    refused("G10", [&] { CHECK(!typed.executeMdiCommand("G10 L2 P1 X7 Y2000000")); });
    refused("G92", [&] { CHECK(!typed.executeMdiCommand("G92 X7 Y2000000")); });
    typed.setWorkspaceOffset(0, {-1e6, 1e6, 0.0, 0.0});
    CHECK(typed.getTelemetry().workspace_offsets_mm[0] == (std::array<double, 4>{-1e6, 1e6, 0.0, 0.0}));

    // A file name that is not UTF-8 ended the program (Windows)
    std::error_code ec;
    for (const char* name : {"a\x97" "b.nc", "\xED\xA0\x80.nc", "\xF4\xBF\xBF\xBF", "\xC3"}) {
        CHECK(!std::filesystem::exists(rnr::util::pathFromUtf8(name), ec));
        CHECK(rnr::scripting::resolveScriptPath(name).empty());
    }

    using rnr::board::grbl::parseLine;
    auto m = parseLine("<Idle|MPos:1.000,nan,3.000|FS:inf,0|WCO:1.000,inf,0.000>");
    CHECK(m.status.axes_reported == 1 && m.status.mpos[0] == 1.0 && !m.status.has_wco && m.status.feed == 0.0);
    m = parseLine("[PRB:1.000,1e308,3.000:1]");
    CHECK(m.value_count == 1 && m.position[1] == 0.0);
}

void testM5SettingsRoundTrip() {
    std::cout << "[M5] Every saved setting is read back\n";
    const std::string f1 = "regression_settings_a.ini", f2 = "regression_settings_b.ini";
    rnr::config::PersistentSettings def;
    def.machine.is_mill = true;
    CHECK(rnr::config::SettingsManager::saveToFile(f1, def));
    std::vector<std::string> lines;
    {
        std::ifstream in(f1);
        std::string line, section;
        while (std::getline(in, line)) {
            const auto eq = line.find(" = ");
            if (!line.empty() && line[0] == '[') section = line;
            if (eq != std::string::npos && section != "[Integrity]" && line[0] != ';') {
                line = line.substr(0, eq + 3) + mutateValue(line.substr(0, eq), line.substr(eq + 3));
            }
            lines.push_back(line);
        }
    }
    {
        std::ofstream out(f1, std::ios::trunc);
        for (const auto& l : lines) out << l << "\n";
    }
    rnr::config::PersistentSettings loaded;
    loaded.machine.is_mill = true;
    CHECK(rnr::config::SettingsManager::loadFromFile(f1, loaded));
    CHECK(rnr::config::SettingsManager::saveToFile(f2, loaded));
    std::map<std::string, std::string> back;
    {
        std::ifstream in(f2);
        std::string line, section;
        while (std::getline(in, line)) {
            if (!line.empty() && line[0] == '[') section = line;
            const auto eq = line.find(" = ");
            if (eq != std::string::npos) back[section + line.substr(0, eq)] = line.substr(eq + 3);
        }
    }
    // Values the loader limits to a valid range or a fixed set (not lost: corrected)
    const std::set<std::string> limited = {
        "pulse_rate_khz", "active_workspace", "gantry_slave", "operation_mode", "linear_units", "board_id", "mode",
        "source_type", "framing_mode", "reference_tool", "dark_theme_id", "light_theme_id", "macro_button_count",
        "stream_bind_address", "transport", "flavour", "count", "curve_accel_pct", "corner_tolerance_mm",
        "speed_margin_pct", "baud_rate", "slave_address", "estop_pin", "limit_plus_pin", "limit_minus_pin", "home_pin",
        "probe_pin", "arc_ok_pin", "thc_up_pin", "thc_down_pin", "chiller_flow_pin", "door_interlock_pin",
        "laser_fault_pin", "output_pin", "stream_port", "slice_interval_ms", "start_safe_z_mm", "spindle_ramp_up_s",
        "spindle_ramp_down_s", "window_width", "width", "height", "overlay_opacity"};
    std::string section;
    size_t checked = 0, lost = 0;
    for (const auto& l : lines) {
        if (!l.empty() && l[0] == '[') section = l;
        const auto eq = l.find(" = ");
        if (eq == std::string::npos || section == "[Integrity]" || l[0] == ';') continue;
        const std::string key = l.substr(0, eq), val = l.substr(eq + 3);
        std::string base = key;
        while (!base.empty() && std::isdigit(static_cast<unsigned char>(base.back()))) base.pop_back();
        while (!base.empty() && base.back() == '_') base.pop_back();
        if (limited.count(key) || limited.count(base) || key.find("pin") != std::string::npos) continue;
        ++checked;
        const auto it = back.find(section + key);
        const bool same = it != back.end() && (it->second == val ||
            (std::strtod(it->second.c_str(), nullptr) == std::strtod(val.c_str(), nullptr) && !val.empty() &&
             std::isdigit(static_cast<unsigned char>(val.back()))));
        if (!same) {
            ++lost;
            std::cout << "  not read back: " << section << " " << key << " = " << val << " -> "
                      << (it == back.end() ? std::string("(missing)") : it->second) << "\n";
        }
    }
    CHECK(checked > 150);
    CHECK(lost == 0);
    std::error_code ec;
    for (const auto& f : {f1, f2, f1 + ".bak", f2 + ".bak"}) std::filesystem::remove(f, ec);
}

// RNR board on the bench (rnr_hardware_check): the RNR Eco Motion 2.0 ignores Set Axis Positions, clears its step
// counters when the E-stop is reset and reports "sequence active" whenever it is armed. This fake board does the same.
// It runs slices only in a run opened by Start Continuous Jog, Start Probe or Start Homing. A probe contact stops it at
// once, by itself, and ends the run, like Cancel and End of Motion do: slices sent after that are acknowledged and dropped
// (seen on the user's machine: the head stood still while the application counted on).
class RnrLikeBoard final : public rnr::board::IBoardDriver {
public:
    rnr::board::BoardCapabilities capabilities() const override {
        rnr::board::BoardCapabilities c;
        c.accesses_real_hardware = false;
        return c;
    }
    std::atomic<bool> homing_setup{false}; // Set up for homing: limit switches on the input of a home switch are ignored
    bool open() override { open_ = true; return true; }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    rnr::board::BoardInfo info() const override { return {"RNR-like test board", "TEST"}; }
    bool readStatus(rnr::board::BoardStatus& out, uint32_t timeout_ms) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min<uint32_t>(timeout_ms, 2)));
        struct Late { // The report is on its way while the machine moves on (declared before the lock: sleeps without it)
            int ms;
            ~Late() { if (ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
        } late{++reports_ % late_report_every == 0 ? late_report_ms.load() : 0};
        std::lock_guard<std::mutex> lock(m_);
        run();
        out = {};
        out.motion_active = armed_;            // Like the real board: set whenever it is armed, not only while moving
        const auto answered = std::chrono::steady_clock::now() - std::chrono::milliseconds(late_ack_ms.load());
        while (!unanswered_.empty() && unanswered_.front() <= answered) unanswered_.pop_front();
        out.ack_seq = static_cast<uint16_t>(seq_ - unanswered_.size());
        out.live_steps = steps_;
        out.latched_steps = latch_follows ? steps_ : latched_.value_or(std::array<int32_t, 4>{});
        if (probe_stuck || (contact() && (contact_reports < 0 || reports_in_contact_++ < contact_reports))) {
            out.inputs_bitmask |= 1u << 4; // IN5
        }
        if (switches) out.inputs_bitmask |= switches(travelledLocked());
        if (!contact()) reports_in_contact_ = 0;
        return true;
    }
    void configure(const rnr::core::MachineConfig&, bool homing) override { homing_setup = homing; }
    void emergencyStop() override { std::lock_guard<std::mutex> lock(m_); armed_ = false; closeRun(); }
    void clearEmergencyStop() override { std::lock_guard<std::mutex> lock(m_); armed_ = true; cleared_ = travelledLocked(); steps_ = {}; closeRun(); }
    void cancelMotion() override { std::lock_guard<std::mutex> lock(m_); run(); closeRun(); }
    void setOutputs(uint8_t mask, bool) override { std::lock_guard<std::mutex> lock(m_); torch(mask); }
    void setOutputsAfterMotion(uint8_t mask, bool) override {
        std::lock_guard<std::mutex> lock(m_);
        run();
        torch(mask);
        cut_short += static_cast<int>(pending_.size());
        closeRun();
    }
    void setSpindlePwm(uint16_t, bool) override {}
    void setAxisPositions(const std::array<int32_t, 4>&) override {} // Ignored, as on the real board
    void beginJog(rnr::core::Axis, bool) override { openRun(false); }
    void armHomeSwitchStop(rnr::core::Axis) override { openRun(false); }
    void armProbe(rnr::core::Axis) override { ++probes; openRun(true); }
    bool sendSlice(rnr::board::SliceStream, const rnr::core::StepSlice& slice, bool, uint16_t* out_seq) override {
        std::lock_guard<std::mutex> lock(m_);
        run();
        // The board ran dry in the middle of a move: the axes stop dead from their speed
        const int32_t speed = std::abs(last_run_[0]) + std::abs(last_run_[1]);
        const auto now = std::chrono::steady_clock::now();
        if (real_time && pending_.empty() && speed > 20 && now - next_run_ > std::chrono::milliseconds(25)) {
            // Not the program's fault when the computer had stopped it: nothing at all came from it, not even a read
            if (host_.heldUp() && now - silent_until_ < std::chrono::milliseconds(50)) ++starved;
            else hard_stop_steps = std::max(hard_stop_steps.load(), speed);
        }
        if (run_open_) {
            if (pending_.empty()) next_run_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(25);
            pending_.push_back(slice);
            if (!real_time) execute();
        } else if (slice.delta_steps != std::array<int32_t, 4>{}) {
            ++dropped_slices;
            if (std::chrono::steady_clock::now() - contact_at_ < std::chrono::milliseconds(30)) ++after_contact;
        }
        ++seq_;
        unanswered_.push_back(now);
        if (out_seq) *out_seq = seq_;
        return true;
    }
    std::atomic<int> late_ack_ms{0}; // Every slice is acknowledged this long after it was sent
    // Set before connecting: slices take their 25 ms and are acknowledged when they are buffered, as on the real board
    bool real_time = false;
    void run() {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_call_ > std::chrono::milliseconds(40)) silent_until_ = now; // Ticks come every 25 ms
        last_call_ = now;
        while (real_time && !pending_.empty() && std::chrono::steady_clock::now() >= next_run_) {
            execute();
            next_run_ += std::chrono::milliseconds(25);
        }
    }
    void execute() {
        const rnr::core::StepSlice slice = pending_.front();
        pending_.pop_front();
        const int32_t z_before = steps_[2];
        last_run_ = slice.delta_steps;
        // Whether the real board applies the outputs of a slice is not known: they must agree with the last command,
        // but for the few slices already buffered when a hold switches the torch off
        if ((slice.outputs_mask & 1u) != 0 && !torch_) ++stray_torch_slices;
        if (torch_ && slice.delta_steps == std::array<int32_t, 4>{}) ++still_torch_slices;
        const auto before = steps_;
        for (int a = 0; a < 4; ++a) steps_[a] += slice.delta_steps[a];
        if (steps_ != before) trail_.push_back(steps_);
        if (const auto trip = tripZ(); trip && z_before > *trip && steps_[2] <= *trip) {
            latched_ = steps_;
            (*latched_)[2] = *trip; // Latched where the switch tripped; Z runs on a little
        }
        if (insidePart(steps_) && !insidePart(before)) {
            if (!probing_) ++crashes; // Drove into the workpiece in a move that is not a probe move
            latched_ = steps_;
            for (int i = 1; solid && i < 64; ++i) { // Latched at the contact, not at the end of the slice
                std::array<int32_t, 4> p = before;
                for (int a = 0; a < 4; ++a) p[a] += static_cast<int32_t>(std::lround(slice.delta_steps[a] * i / 64.0));
                if (insidePart(p)) { latched_ = p; break; }
            }
        }
        if (probing_ && contact() && !probe_dead) {
            contact_at_ = std::chrono::steady_clock::now();
            closeRun();
        }
        if (probing_ && silent_stop_z && steps_[2] <= *silent_stop_z) closeRun();
    }
    void openRun(bool probing) {
        std::lock_guard<std::mutex> lock(m_);
        run();
        run_open_ = true;
        probing_ = probing;
        pending_.clear();
    }
    void closeRun() {
        run_open_ = probing_ = false;
        pending_.clear();
    }
    std::array<int32_t, 4> steps() { std::lock_guard<std::mutex> lock(m_); return steps_; }
    // Every place the axes were at, from the last restartTrail() on: a test that looks now and then misses some on a busy computer
    std::vector<std::array<int32_t, 4>> trail() { std::lock_guard<std::mutex> lock(m_); return trail_; }
    void restartTrail() { std::lock_guard<std::mutex> lock(m_); trail_.assign(1, steps_); }
    std::array<int32_t, 4> travelled() { std::lock_guard<std::mutex> lock(m_); return travelledLocked(); } // Since the start: never cleared
    std::function<uint16_t(const std::array<int32_t, 4>&)> switches; // Set before connecting: inputs that are on there (travelled steps)
    std::optional<int32_t> probe_trip_z_steps; // Set before connecting: the probe switch (IN5) trips at this Z
    std::atomic<int32_t> second_sheet_from_x{INT32_MAX}, second_trip_z{0}; // Another height from this X on
    std::atomic<bool> probe_dead{false}, probe_stuck{false};
    std::atomic<int> contact_reports{-1}; // A light touch: only so many reports show the input active (-1 = all)
    std::atomic<int> dropped_slices{0};   // Slices with steps that came outside a run
    std::atomic<int> after_contact{0};    // ...of these, sent before the report of the contact had arrived (harmless)
    std::atomic<int> late_report_ms{0}, late_report_every{1}; // So late, every so many reports
    std::chrono::steady_clock::time_point contact_at_{};
    std::atomic<int> cut_short{0};        // Slices an End of Motion threw away
    // A workpiece the probe tip can touch from the side: X min, X max, Y min, Y max in steps, grown by the tip radius
    std::optional<std::array<int32_t, 4>> part; // Set before connecting
    std::optional<std::array<int32_t, 3>> hole; // The tip is inside a round hole: centre X, Y and radius in steps
    std::atomic<int> crashes{0};
    std::function<bool(const std::array<int32_t, 4>&)> solid; // Set before connecting: any other shape, the tip touches it here
    bool latch_follows = false;                 // The "latched" position is only the present one
    int32_t part_top = INT32_MAX;               // The part is met only below this Z
    std::optional<int32_t> silent_stop_z;       // A probe move ends here, but no report ever shows why
    std::atomic<int> probes{0}, stray_torch_slices{0};
    std::atomic<int> still_torch_slices{0}; // 25 ms each: OUT1 on and no motion
    std::atomic<int32_t> hard_stop_steps{0}; // Largest XY steps per slice at which the board ran out of motion
    std::atomic<int> starved{0};             // Times it ran out because the computer held the program up
    std::vector<std::array<int32_t, 4>> torchOnAt() { std::lock_guard<std::mutex> lock(m_); return torch_on_at_; }
    bool torchOn() { std::lock_guard<std::mutex> lock(m_); return torch_; }
    using OutputLog = std::vector<std::pair<std::chrono::steady_clock::time_point, uint8_t>>;
    OutputLog outputsLog() { std::lock_guard<std::mutex> lock(m_); return outputs_log_; }
private:
    std::array<int32_t, 4> travelledLocked() const {
        auto t = cleared_;
        for (size_t a = 0; a < 4; ++a) t[a] += steps_[a];
        return t;
    }
    std::array<int32_t, 4> cleared_{};
    int reports_ = 0;
    HostWatch host_;
    std::chrono::steady_clock::time_point last_call_{}, silent_until_{}; // When the program last called, and last had not for long
    uint8_t last_outputs_ = 0;
    OutputLog outputs_log_;
    bool insidePart(const std::array<int32_t, 4>& s) const {
        if (solid) return solid(s);
        if (hole) return std::hypot(double(s[0] - (*hole)[0]), double(s[1] - (*hole)[1])) >= (*hole)[2];
        return part && s[2] < part_top && s[0] >= (*part)[0] && s[0] <= (*part)[1] && s[1] >= (*part)[2] && s[1] <= (*part)[3];
    }
    bool contact() const {
        const auto trip = tripZ();
        return (trip && steps_[2] <= *trip) || (!probe_dead && insidePart(steps_));
    }
    std::optional<int32_t> tripZ() const {
        if (probe_dead || !probe_trip_z_steps) return std::nullopt;
        return steps_[0] >= second_sheet_from_x ? second_trip_z.load() : *probe_trip_z_steps;
    }
    void torch(uint8_t mask) {
        const bool on = (mask & 1u) != 0; // OUT1
        if (mask != last_outputs_) outputs_log_.push_back({std::chrono::steady_clock::now(), mask});
        last_outputs_ = mask;
        if (on && !torch_) torch_on_at_.push_back(steps_);
        torch_ = on;
    }
    bool torch_ = false;
    bool run_open_ = false, probing_ = false;
    int  reports_in_contact_ = 0;
    std::vector<std::array<int32_t, 4>> torch_on_at_;
    std::optional<std::array<int32_t, 4>> latched_;
    std::deque<rnr::core::StepSlice> pending_;
    std::array<int32_t, 4> last_run_{};
    std::chrono::steady_clock::time_point next_run_{};
    std::mutex m_;
    bool open_ = false, armed_ = false;
    std::vector<std::array<int32_t, 4>> trail_;
    std::deque<std::chrono::steady_clock::time_point> unanswered_; // When the slices not yet acknowledged were sent
    uint16_t seq_ = 0;
    std::array<int32_t, 4> steps_{};
};

// Floating head: the tip touches the sheet, Z travels on and only then the switch trips. Work Z 0 must be the sheet
// surface, not the trip point, and the touch plate thickness (PROBE Z) must not change it.
void testFloatingHeadTouchOff() {
    std::cout << "[Plasma] Floating-head touch-off puts work Z 0 on the sheet surface\n";
    constexpr double kTripZ = -10.0;
    for (const double travel : {0.0, 3.2, 6.0}) { // Ohmic, a usual head, more travel than the pierce height
        auto board = std::make_unique<RnrLikeBoard>();
        auto* raw = board.get();
        rnr::core::MachineController c(std::move(board), false);
        auto cfg = c.getConfig();
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Plasma;
        cfg.require_homing = false;
        cfg.probe.probe_pin = 5;
        cfg.probe.plate_thickness_mm = 15.0;
        cfg.probe.floating_head_travel_mm = travel;
        raw->probe_trip_z_steps = static_cast<int32_t>(std::lround(kTripZ * cfg.axes[2].steps_per_mm));
        c.applyConfig(cfg);
        CHECK(c.connect());
        CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
        CHECK(c.resetFromEStop());
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        c.probeAxis(rnr::core::Axis::Z, -30.0, 400.0);
        CHECK(c.getTelemetry().state == ControllerState::Probing);
        CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 10000));
        const auto t = c.getTelemetry();
        const double tip_above_sheet = raw->steps()[2] / cfg.axes[2].steps_per_mm - (kTripZ + travel);
        std::printf("  travel %.1f mm: work Z %.3f, tip %.3f mm above the sheet\n", travel, t.work_pos_mm[2], tip_above_sheet);
        CHECK(t.last_probe_hit);
        CHECK(std::abs(t.work_pos_mm[2] - 3.8) < 0.01);
        CHECK(std::abs(tip_above_sheet - 3.8) < 0.15); // The emulated input is read once per tick
    }
    {   // The same as a script (macro button). It set work Z to 3.2 mm whatever the head was, and lit the torch at the end
        auto board = std::make_unique<RnrLikeBoard>();
        auto* raw = board.get();
        rnr::core::MachineController c(std::move(board), false);
        auto cfg = c.getConfig();
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Plasma;
        cfg.require_homing = false;
        cfg.probe.probe_pin = 5;
        cfg.probe.floating_head_travel_mm = 5.0;
        c.applyConfig(cfg);
        raw->probe_trip_z_steps = static_cast<int32_t>(std::lround(kTripZ * cfg.axes[2].steps_per_mm));
        CHECK(c.connect());
        CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
        CHECK(c.resetFromEStop());
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        c.runScriptFile("scripts/cut/m3_touch.lua", true);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle && !c.isScriptRunning(); }, 15000));
        const auto t = c.getTelemetry();
        const double tip_above_sheet = raw->steps()[2] / cfg.axes[2].steps_per_mm - (kTripZ + 5.0);
        std::printf("  script: work Z %.3f, tip %.3f mm above the sheet %s\n", t.work_pos_mm[2], tip_above_sheet, t.active_fault_message.c_str());
        CHECK(std::abs(t.work_pos_mm[2] - 3.8) < 0.01 && std::abs(tip_above_sheet - 3.8) < 0.15);
        CHECK(raw->torchOnAt().empty() && !t.torch_or_spindle_on);
        c.runScriptFile("scripts/mill/spindle_warmup.lua", true); // Refused: it would light the torch
        CHECK(waitUntil([&] { return !c.isScriptRunning(); }, 3000));
        CHECK(raw->torchOnAt().empty());
    }
    // Out-of-range values from a damaged settings file
    rnr::core::RnRController s;
    auto cfg = s.getConfig();
    CHECK(cfg.probe.floating_head_travel_mm == 0.0);
    for (const auto& [in, out] : std::vector<std::pair<double, double>>{{-2.0, 0.0}, {NAN, 0.0}, {500.0, 25.0}, {3.2, 3.2}}) {
        cfg.probe.floating_head_travel_mm = in;
        s.applyConfig(cfg);
        CHECK(s.getConfig().probe.floating_head_travel_mm == out);
    }
}

// Plasma: a job continued or started in the middle fires the torch only at the pierce point, never where it stands
void testPlasmaRestartFiresAtThePiercePoint() {
    std::cout << "[Plasma] Resume and Run From Line fire the torch only at the pierce point\n";
    const std::string gcode = "G21 G90\nG0 Z10\nG0 X10 Y0\nG0 Z4\nM3\nG4 P0.1\nG1 X20 F3000\nM5\nG0 Z10\n" // Hole 1
                              "G0 X60 Y0\nG0 Z4\nM3\nG4 P0.1\nG1 X70 F3000\nM5\nG0 Z10\nM30\n";          // Hole 2
    auto setup = [&](rnr::core::RnRController& c) {
        auto cfg = c.getConfig();
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Plasma;
        cfg.thc.enabled = false;
        c.applyConfig(cfg);
        CHECK(c.resetFromEStop());
        CHECK(c.loadGCodeString(gcode));
    };
    // Where the torch is on during a run: only on the two cuts (X10-20 and X60-70, Z 4)
    auto runAndWatch = [&](rnr::core::RnRController& c, const char* what) {
        int wrong = 0, on = 0;
        double wx = 0.0, wz = 0.0;
        CHECK(waitUntil([&] {
            const auto t = c.getTelemetry();
            if (t.torch_or_spindle_on) {
                ++on;
                const double x = t.work_pos_mm[0], z = t.work_pos_mm[2];
                const bool in_cut = ((x > 9.9 && x < 20.1) || (x > 59.9 && x < 70.1)) && std::abs(z - 4.0) < 0.1;
                if (!in_cut) { ++wrong; wx = x; wz = z; }
            }
            return t.state == ControllerState::Idle;
        }, 15000));
        std::printf("  %s: torch on in %d samples, %d in the wrong place (X%.1f Z%.1f)\n", what, on, wrong, wx, wz);
        CHECK(on > 0);
        CHECK(wrong == 0);
    };
    {
        rnr::core::RnRController c;
        setup(c);
        c.startJob();
        CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.work_pos_mm[0] > 30.0 && !t.torch_or_spindle_on; }, 10000));
        c.pauseJob(); // Feed hold on the way to hole 2
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        CHECK(c.getTelemetry().state == ControllerState::PausedHold);
        c.startJob();
        runAndWatch(c, "feed hold in a rapid");
    }
    for (const size_t line : {size_t{9}, size_t{11}, size_t{12}, size_t{13}}) { // G0 X60, M3, G4, G1 X70
        rnr::core::RnRController c;
        setup(c);
        c.setNextGCodeLine(line);
        c.startJob();
        runAndWatch(c, ("started at line " + std::to_string(line + 1)).c_str());
    }
}

// Setting "Touch off before each pierce": the sheet is found again before every torch start
void testTouchOffBeforeEachPierce() {
    std::cout << "[Plasma] Touch off before each pierce\n";
    constexpr double kTravel = 3.2, kSheet1 = -20.0, kSheet2 = -22.5; // Machine Z of the sheet at the two holes
    const std::string gcode = "G21 G90\nG0 Z10\nG0 X10 Y0\nG0 Z4\nM3\nG4 P0.1\nG1 X20 F1500\nM5\nG0 Z10\n"
                              "G0 X60 Y0\nG0 Z4\nM3\nG4 P0.1\nG1 X70 F1500\nM5\nG0 Z10\nM30\n";
    struct Machine {
        RnrLikeBoard* board = nullptr;
        std::unique_ptr<rnr::core::MachineController> c;
        rnr::core::MachineConfig cfg;
        rnr::core::TelemetrySnapshot t() const { return c->getTelemetry(); }
        bool reaches(ControllerState s, int ms = 20000) { return waitUntil([&] { return t().state == s; }, ms); }
        double mm(int32_t steps, size_t a) const { return steps / cfg.axes[a].steps_per_mm; }
    };
    auto make = [&](const std::function<void(rnr::core::MachineConfig&)>& change = {}) {
        Machine m;
        auto board = std::make_unique<RnrLikeBoard>();
        m.board = board.get();
        m.board->real_time = true;
        m.c = std::make_unique<rnr::core::MachineController>(std::move(board), false);
        m.cfg = m.c->getConfig();
        m.cfg.is_mill = false;
        m.cfg.operation_mode = rnr::core::OperationMode::Plasma;
        m.cfg.require_homing = false;
        m.cfg.thc.enabled = false;
        m.cfg.probe.probe_pin = 5;
        m.cfg.probe.floating_head_travel_mm = kTravel;
        m.cfg.probe.touch_off_before_pierce = true;
        m.cfg.probe.fast_feed_mm_min = 900.0;
        if (change) change(m.cfg);
        const double zs = m.cfg.axes[2].steps_per_mm;
        m.board->probe_trip_z_steps = static_cast<int32_t>(std::lround((kSheet1 - kTravel) * zs));
        m.board->second_trip_z = static_cast<int32_t>(std::lround((kSheet2 - kTravel) * zs));
        m.board->second_sheet_from_x = static_cast<int32_t>(std::lround(40.0 * m.cfg.axes[0].steps_per_mm));
        m.c->applyConfig(m.cfg);
        CHECK(m.c->connect());
        CHECK(waitUntil([&] { return m.t().usb_connected; }, 2000));
        CHECK(m.c->resetFromEStop());
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        m.c->setWorkPosition(rnr::core::Axis::Z, 19.0); // The operator's zero is 1 mm above the sheet
        CHECK(m.c->loadGCodeString(gcode));
        return m;
    };
    // Every torch start is at the pierce height above the sheet of its own hole
    auto checkFired = [&](Machine& m, const char* what, const std::vector<double>& at_x) {
        const auto fired = m.board->torchOnAt();
        std::printf("  %s: %d touch-offs, %zu torch starts", what, m.board->probes.load(), fired.size());
        for (const auto& f : fired) std::printf(" (X%.1f, %.2f mm above the sheet)", m.mm(f[0], 0), m.mm(f[2], 2) - (m.mm(f[0], 0) < 40.0 ? kSheet1 : kSheet2));
        std::printf("\n");
        CHECK(fired.size() == at_x.size());
        for (size_t i = 0; i < std::min(fired.size(), at_x.size()); ++i) {
            const double x = m.mm(fired[i][0], 0), sheet = x < 40.0 ? kSheet1 : kSheet2;
            CHECK(std::abs(x - at_x[i]) < 0.05);
            CHECK(std::abs(m.mm(fired[i][2], 2) - sheet - 4.0) < 0.02);
        }
        CHECK(!m.board->torchOn());
        CHECK(m.board->stray_torch_slices <= 6);
        // The app still knows where the machine is: nothing is lost at a touch-off
        if (m.t().state == ControllerState::Idle) {
            for (size_t a = 0; a < 3; ++a) CHECK(std::abs(m.mm(m.board->steps()[a], a) - m.t().machine_pos_mm[a]) < 0.01);
        }
    };
    {
        auto m = make();
        m.c->startJob();
        CHECK(waitUntil([&] { return m.t().pierce_touch_off_active; }, 10000));
        CHECK(m.t().jobRunning());
        CHECK(m.reaches(ControllerState::Idle));
        checkFired(m, "program", {10.0, 60.0});
        CHECK(m.board->probes == 2);
        CHECK(std::abs(m.t().work_offset_mm[2] - kSheet2) < 0.02);
    }
    {   // The sensor does not trip at hole 2: no torch, the job waits; Cycle Start tries again
        auto m = make();
        m.c->startJob();
        CHECK(waitUntil([&] { return m.t().work_pos_mm[0] > 30.0; }, 15000));
        m.board->probe_dead = true;
        CHECK(m.reaches(ControllerState::PausedHold));
        std::cout << "  message: " << m.t().active_fault_message << "\n";
        CHECK(m.t().active_fault_message.find("no contact") != std::string::npos);
        const double lowest = m.mm(m.board->steps()[2], 2);
        CHECK(lowest > kSheet1 - kTravel - m.cfg.probe.touch_off_search_mm - 0.5); // Not deeper than allowed
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        CHECK(m.board->torchOnAt().size() == 1);
        m.board->probe_dead = false;
        m.c->startJob();
        CHECK(m.reaches(ControllerState::Idle));
        checkFired(m, "retry after no contact", {10.0, 60.0});
    }
    {   // Sensor stuck: the head never goes down
        auto m = make();
        m.board->probe_stuck = true;
        m.c->startJob();
        CHECK(m.reaches(ControllerState::PausedHold));
        CHECK(m.t().active_fault_message.find("already active") != std::string::npos);
        CHECK(m.board->probes == 0);
        m.c->stopJob();
        CHECK(m.reaches(ControllerState::Idle, 3000));
        checkFired(m, "stuck sensor", {});
    }
    {   // Feed hold and Stop while it searches
        auto m = make();
        m.c->startJob();
        CHECK(waitUntil([&] { return m.t().pierce_touch_off_active; }, 10000));
        m.c->pauseJob();
        CHECK(m.reaches(ControllerState::PausedHold, 3000));
        const auto held = m.board->steps();
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        CHECK(held == m.board->steps());
        CHECK(!m.t().pierce_touch_off_active);
        m.c->startJob();
        CHECK(waitUntil([&] { return m.t().work_pos_mm[0] > 30.0; }, 15000));
        CHECK(waitUntil([&] { return m.t().pierce_touch_off_active; }, 10000));
        m.c->stopJob();
        CHECK(m.reaches(ControllerState::Idle, 3000));
        checkFired(m, "hold, continue, stop", {10.0});
    }
    keepingUp([&] { // Feed hold in the cut: the head is at its height, the torch lights again without a touch-off
        auto m = make();
        m.c->startJob();
        CHECK(waitUntil([&] { const auto t = m.t(); return t.torch_or_spindle_on && t.work_pos_mm[0] > 13.0; }, 15000));
        m.c->pauseJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        CHECK(m.t().state == ControllerState::PausedHold);
        const double x = m.mm(m.board->steps()[0], 0);
        m.c->startJob();
        CHECK(m.reaches(ControllerState::Idle));
        checkFired(m, "hold in the cut", {10.0, x, 60.0});
        std::printf("  dead stops: %d steps per slice (%d more on a computer that was too slow)\n", m.board->hard_stop_steps.load(), m.board->starved.load());
        CHECK(m.board->hard_stop_steps < 60); // 125 at full speed; the last slice of a normal slow-down has about 25
        CHECK(m.board->probes == 2);
    });
    {   // Run From Line in the middle of hole 2 (G1 X70)
        auto m = make();
        m.c->setNextGCodeLine(13);
        m.c->startJob();
        CHECK(m.reaches(ControllerState::Idle));
        checkFired(m, "run from line 14", {60.0});
        CHECK(m.board->probes == 1);
    }
    {   // E-stop while it searches
        auto m = make();
        m.c->startJob();
        CHECK(waitUntil([&] { return m.t().pierce_touch_off_active; }, 10000));
        m.c->triggerEStop();
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        CHECK(m.t().state == ControllerState::EStop);
        CHECK(!m.t().pierce_touch_off_active);
        checkFired(m, "E-stop", {});
    }
    {   // Dry run: no torch, so nothing to touch off
        auto m = make();
        m.c->setDryRunMode(true);
        m.c->startJob();
        CHECK(m.reaches(ControllerState::RunningGCode, 2000));
        CHECK(m.reaches(ControllerState::Idle));
        CHECK(m.board->probes == 0);
        checkFired(m, "dry run", {});
    }
    {   // Refused before anything moves
        auto m = make([](rnr::core::MachineConfig& cfg) { cfg.probe.probe_pin = 0; });
        m.c->startJob();
        CHECK(m.t().state == ControllerState::Idle);
        CHECK(m.t().active_fault_message.find("probe pin") != std::string::npos);
        auto cfg = m.c->getConfig();
        cfg.probe.probe_pin = 5;
        m.c->applyConfig(cfg);
        CHECK(m.c->loadGCodeString("G21 G90\nG0 Z10\nG0 X10 Y0\nG0 Z0\nM3\nG4 P0.1\nG1 X20 F1500\nM5\nG0 Z10\nM30\n"));
        CHECK(m.c->getProgramCheck()->blocker_count == 1);
        m.c->startJob();
        CHECK(m.t().state == ControllerState::Idle);
        std::cout << "  message: " << m.t().active_fault_message << "\n";
        CHECK(m.t().active_fault_message.find("sheet surface") != std::string::npos);
    }
    {   // Simulator: the sheet is where work Z 0 is, and stays there
        rnr::core::RnRController c;
        auto cfg = c.getConfig();
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Plasma;
        cfg.thc.enabled = false;
        cfg.probe.touch_off_before_pierce = true;
        cfg.probe.floating_head_travel_mm = kTravel;
        cfg.probe.touch_off_search_mm = 1000.0;
        c.applyConfig(cfg);
        CHECK(c.getConfig().probe.touch_off_search_mm == 60.0);
        CHECK(c.resetFromEStop());
        CHECK(c.loadGCodeString(gcode));
        const double z0 = c.getTelemetry().work_offset_mm[2];
        c.startJob();
        int touch_offs = 0;
        bool was = false;
        CHECK(waitUntil([&] {
            const auto t = c.getTelemetry();
            if (t.pierce_touch_off_active && !was) ++touch_offs;
            was = t.pierce_touch_off_active;
            return t.state == ControllerState::Idle;
        }, 20000));
        CHECK(touch_offs == 2);
        CHECK(std::abs(c.getTelemetry().work_offset_mm[2] - z0) < 0.01);
    }
}

// The user's machine: the head stood still after a contact while the Z readout went on. After every kind of probe the
// readout must be where the board really is. Slices take their real time here.
struct ProbeRig {
    RnrLikeBoard* board = nullptr;
    std::unique_ptr<rnr::core::MachineController> c;
    rnr::core::MachineConfig cfg;
    std::mutex log_mutex;
    std::string log;
    explicit ProbeRig(const std::function<void(rnr::core::MachineConfig&, RnrLikeBoard&)>& change = {}) {
        auto b = std::make_unique<RnrLikeBoard>();
        board = b.get();
        board->real_time = true;
        c = std::make_unique<rnr::core::MachineController>(std::move(b), false);
        cfg = c->getConfig();
        cfg.is_mill = true;
        cfg.require_homing = false;
        cfg.scripting.enabled = true;
        cfg.probe.probe_pin = 5;
        cfg.probe.fast_feed_mm_min = 600.0;
        cfg.probe.slow_feed_mm_min = 120.0;
        cfg.probe.max_travel_mm = 25.0;
        if (change) change(cfg, *board);
        c->applyConfig(cfg);
        c->setScriptLogCallback([this](const std::string& m, bool) {
            std::lock_guard<std::mutex> lock(log_mutex);
            log += m + "\n";
        });
        CHECK(c->connect());
        CHECK(waitUntil([&] { return t().usb_connected; }, 2000));
        CHECK(c->resetFromEStop());
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }
    rnr::core::TelemetrySnapshot t() const { return c->getTelemetry(); }
    bool idle(int ms = 90000) { return waitUntil([&] { return t().state == ControllerState::Idle && !c->isScriptRunning(); }, ms); }
    double at(size_t a) const { return board->steps()[a] / cfg.axes[a].steps_per_mm; } // Where the board really is
    int32_t steps(double mm, size_t a) const { return static_cast<int32_t>(std::lround(mm * cfg.axes[a].steps_per_mm)); }
    bool readoutIsTrue() const {
        const auto m = t().machine_pos_mm;
        bool ok = true;
        for (size_t a = 0; a < 3; ++a) ok = ok && std::abs(m[a] - at(a)) < 0.02;
        if (!ok) std::printf("  readout X%.3f Y%.3f Z%.3f, board X%.3f Y%.3f Z%.3f\n", m[0], m[1], m[2], at(0), at(1), at(2));
        return ok;
    }
    bool script(const std::string& call) {
        c->runScriptString("local p = dofile(cnc.resolve_path(\"scripts/mill/probing/probe_lib.lua\")); " + call, true);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        return idle();
    }
    std::string text() { std::lock_guard<std::mutex> lock(log_mutex); return log; }
};

// What a program does not name stays where it is, as on every other control. The parser takes the start for X0 Y0 Z0: a
// program beginning with "G0 X8 Y9" took Z to work zero as well, "G0 X0 Y0" was left out ("the tool is there already") and
// the first plunge went across the workpiece, and G91 counted from zero
struct StartRig : ProbeRig {
    std::vector<std::array<double, 3>> seen; // Every place the axes were at since forget(), machine coordinates
    StartRig() : ProbeRig([](rnr::core::MachineConfig& c, RnrLikeBoard& b) {
        b.real_time = false;
        c.start_lift_to_safe_z = false;
        c.scripting.m6_script_enabled = false;
        c.tool_change.mode = rnr::core::ToolChangeMode::IgnoreM6;
    }) {}
    void go(const std::string& mdi) {
        CHECK(c->executeMdiCommand(mdi));
        CHECK(idle(20000));
    }
    void forget() { board->restartTrail(); }
    void watch(const std::function<bool()>& until) {
        CHECK(waitUntil(until, 30000));
        seen.clear();
        for (const auto& p : board->trail()) seen.push_back({p[0] / cfg.axes[0].steps_per_mm, p[1] / cfg.axes[1].steps_per_mm, p[2] / cfg.axes[2].steps_per_mm});
    }
    void run(const std::string& program) {
        CHECK(c->loadGCodeString(program));
        start();
    }
    void start() {
        forget();
        c->startJob();
        CHECK(t().state != ControllerState::Idle);
        if (t().state == ControllerState::Idle) std::printf("  not started: %s\n", t().active_fault_message.c_str());
        watch([&] { return t().state == ControllerState::Idle; });
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
    bool isAt(double x, double y, double z) const {
        const bool ok = std::abs(at(0) - x) < 0.02 && std::abs(at(1) - y) < 0.02 && std::abs(at(2) - z) < 0.02;
        if (!ok) std::printf("  at X%.3f Y%.3f Z%.3f, not X%.3f Y%.3f Z%.3f\n", at(0), at(1), at(2), x, y, z);
        return ok;
    }
    double lowest() const { double z = 1e9; for (const auto& p : seen) z = std::min(z, p[2]); return z; }
};

void testAxesNotNamed() {
    std::cout << "[Program] Axes a program does not name stay where they are\n";
    std::vector<std::thread> threads;
    auto with = [&](const std::function<void(StartRig&)>& body) {
        threads.emplace_back([body] {
            StartRig r;
            r.go("G0 X4 Y5 Z10");
            body(r);
            CHECK(r.readoutIsTrue());
        });
    };
    with([](StartRig& r) { // Z is not named: it stays at 10
        r.run("G21 G90\nG0 X8 Y9\nG1 X9 F1200\nM30\n");
        CHECK(r.isAt(9, 9, 10) && r.lowest() > 9.98);
        r.run("G21 G90\nG0 X5\nG2 X9 I2 F1200\nM30\n"); // An arc as well, and Y stays
        CHECK(r.isAt(9, 9, 10) && r.lowest() > 9.98);
    });
    with([](StartRig& r) { // First to X0 Y0, then down
        r.run("G21 G90\nG0 X0 Y0\nM3 S1000\nG1 Z-1 F1200\nG1 X5\nM30\n");
        CHECK(r.isAt(5, 0, -1));
        for (const auto& p : r.seen) CHECK(p[2] > 9.98 || std::abs(p[1]) < 0.02);
    });
    with([](StartRig& r) { // G91 counts from where the tool is, and again from there the next time
        const std::string prog = "G21 G91\nG0 X2\nG1 Z-1 F1200\nG3 X2 Y2 J2\nG90 G0 Y3\nM30\n";
        r.run(prog);
        CHECK(r.isAt(8, 3, 9));
        CHECK(std::any_of(r.seen.begin(), r.seen.end(), [](const auto& p) { return std::abs(p[0] - 8) < 0.05 && std::abs(p[1] - 7) < 0.05; }));
        CHECK(!r.c->getProgram()->warnings.empty()); // The drawing cannot show where that will be
        r.start();
        CHECK(r.isAt(12, 3, 8));
    });
    with([](StartRig& r) { // Another work offset: only the named axes move, and Z is not taken along
        r.c->setWorkspaceOffset(1, {1.0, 1.0, -6.0, 0.0});
        r.run("G21 G90 G54\nG0 X4 Y6 Z10\nG55\nG0 X8 Y9\nG91 G0 X1\nM30\n");
        CHECK(r.isAt(10, 10, 10) && r.lowest() > 9.98);
        r.run("G21 G90 G54\nG0 X4 Y6 Z10\nG55\nG0 X8 Y9\nG0 Z10\nM30\n");
        CHECK(r.isAt(9, 10, 4));
    });
    with([](StartRig& r) { // G92 at the start: the tool stands at the zero point of the program
        r.run("G21 G90\nG92 X0 Y0 Z0\nG0 X3\nG1 Z-1 F1200\nG0 X0 Y1\nM30\n");
        CHECK(r.isAt(4, 6, 9));
        r.run("G21 G90\nG92 X0 Y0 Z0\nG0 X3\nG92.1\nG0 X1\nM30\n");
        CHECK(r.isAt(1, 6, 9));
    });
    with([](StartRig& r) { // Stopped and started again: the G91 program goes on where it was, and so does Z
        CHECK(r.c->loadGCodeString("G21 G91\nG0 X2\nG1 X6 F600\nG1 Y6 F600\nG1 X-6 F600\nM30\n"));
        r.c->startJob();
        CHECK(waitUntil([&] { return r.at(1) > 7.0; }, 20000));
        r.c->stopJob();
        CHECK(r.idle(5000));
        CHECK(r.at(1) < 10.5);
        r.go("G0 Z12"); // Lifted by hand, and Z is not in the program: it stays there
        r.start();
        CHECK(r.isAt(6, 11, 12));
    });
    for (auto& th : threads) th.join();
}

// G98 takes the drill back to the height it came from. After G53 G0 Z0 that was computed with the work offsets from
// when the program was loaded: the usual order (load, then touch off) drove from hole to hole just above the workpiece
void testDrillReturnHeight() {
    std::cout << "[Program] G98 returns to the height before the cycle\n";
    std::vector<std::thread> threads;
    auto with = [&](const std::function<void(StartRig&)>& body) {
        threads.emplace_back([body] {
            StartRig r;
            r.go("G0 X4 Y5 Z-2");
            body(r);
            CHECK(r.readoutIsTrue());
        });
    };
    auto travels = [](const StartRig& r, double z) { // Between the holes at X2 and X6
        bool ok = true;
        for (const auto& p : r.seen) if (p[0] > 2.1 && p[0] < 5.9 && p[1] < 0.5) ok = ok && std::abs(p[2] - z) < 0.02;
        return ok;
    };
    with([&](StartRig& r) {
        CHECK(r.c->loadGCodeString("G21 G90\nG53 G0 Z0\nG0 X2 Y0\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nG0 Y3\nM30\n"));
        r.c->setWorkspaceOffset(0, {0.0, 0.0, -12.0, 0.0}); // Z touched off after loading
        r.start();
        CHECK(travels(r, 0.0));
        CHECK(r.isAt(6, 3, 0));
        CHECK(std::abs(r.lowest() + 13.0) < 0.02);
    });
    with([&](StartRig& r) { // Z not named before the first hole: it stands at -2, above the R plane at -11...
        r.c->setWorkspaceOffset(0, {0.0, 0.0, -12.0, 0.0});
        r.run("G21 G90\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nM30\n");
        CHECK(travels(r, -2.0) && r.isAt(6, 0, -2));
    });
    with([&](StartRig& r) { // ...or below it: then never lower than the R plane
        r.run("G21 G90\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nM30\n");
        CHECK(travels(r, 1.0) && r.isAt(6, 0, 1));
        for (const auto& p : r.seen) CHECK(p[2] > 0.98 || std::abs(p[0] - 4) < 0.02 || std::abs(p[0] - 2) < 0.02 || std::abs(p[0] - 6) < 0.02);
    });
    with([&](StartRig& r) { // Another work offset, 6 mm lower: back to the height from G54
        r.c->setWorkspaceOffset(1, {0.0, 0.0, -6.0, 0.0});
        r.run("G21 G90 G54\nG0 X0 Y0 Z5\nG55\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nM30\n");
        CHECK(travels(r, 5.0) && r.isAt(6, 0, 5));
    });
    for (auto& th : threads) th.join();
}

// Random programs, read a second time by other code (gcode_reference.h)
void testProgramsReadTwice() {
    std::cout << "[Program] 4000 random programs, against a second reading of G-code\n";
    int shown = 0;
    for (uint64_t seed = 1; seed <= 4000; ++seed) {
        std::string program;
        const std::string difference = gcode_reference::compare(seed, &program);
        CHECK(difference.empty());
        if (!difference.empty() && shown++ < 3) std::cout << "  program " << seed << ": " << difference << "\n" << program;
    }
}

// A program without G54 ... G59 runs in the work offset that is active, as the manual says. It always ran in G54
void testProgramInTheActiveOffset() {
    std::cout << "[Program] A program without G54 ... G59 runs in the active work offset\n";
    StartRig r;
    r.c->setWorkspaceOffset(1, {3.0, 1.0, -2.0, 0.0});
    r.c->selectWorkspace(1);
    r.run("G21 G90\nG0 X5 Y5 Z5\nM30\n");
    CHECK(r.isAt(8, 6, 3));
    CHECK(r.t().active_workspace == 1);
    r.run("G21 G90 G54\nG0 X5 Y5 Z5\nM30\n");
    CHECK(r.isAt(5, 5, 5));
    CHECK(r.t().active_workspace == 0);
    // It goes on in another one: the next run begins where this one began
    r.c->setWorkspaceOffset(2, {0.0, 0.0, 1.0, 0.0});
    r.c->selectWorkspace(1);
    r.run("G21 G90\nG0 X5 Y5 Z5\nG56 G0 X1 Y1 Z1\nM30\n");
    CHECK(r.isAt(1, 1, 2));
    CHECK(r.t().active_workspace == 1);
    r.start();
    CHECK(std::any_of(r.seen.begin(), r.seen.end(), [](const auto& p) { return std::abs(p[0] - 8) < 0.05 && std::abs(p[1] - 6) < 0.05; }));
    CHECK(r.isAt(1, 1, 2));
}

// Feed Hold and Stop slow down along the path. They kept to the deceleration only: pressed in a rapid, the tool went round
// the next corner and into the cut at the speed of the rapid (70 mm/s in an arc with F1017). An A axis alone stopped dead,
// and so did all axes of a machine with a low deceleration, at the end of the motion that was queued
void testHoldKeepsToThePlannedSpeed() {
    std::cout << "[Stop] A feed hold is nowhere faster than the program\n";
    using rnr::planner::TrajectoryPlanner;
    rnr::core::MachineConfig cfg;
    cfg.is_mill = true;
    constexpr double dt = 0.025;
    const char* programs[] = {
        "G21 G90\nG0 X9.63 Y11.01 Z4.26\nG2 X10.5967 Y13.0209 Z4.53 I0.1441 J1.1686 F1017\nG0 X20\nM30\n",
        "G21 G90\nG0 X30\nG1 X31 F300\nG1 Y1 F3000\nG0 X0 Y0\nM30\n",
        "G21 G90\nG1 X10 F6000\nX10 Y10\nX0\nY0\nG0 A90\nG1 X20 A180 F2000\nM30\n",
        "G21 G90\nG0 A360\nM30\n"};
    for (const char* text : programs) {
        for (const double decel : {600.0, 150.0}) {
            for (auto& ax : cfg.axes) { ax.deceleration_mm_s2 = decel; ax.acceleration_mm_s2 = decel; }
            const auto plan = TrajectoryPlanner::sliceProgram(rnr::gcode::GCodeParser::parse(text).segments, cfg);
            double too_fast = 0.0, too_hard = 0.0, last_speed = 0.0;
            for (size_t at = 1; at < plan.size(); ++at) {
                const auto before = at > 1 ? plan[at - 2].target_pos_mm : std::array<double, 4>{};
                const auto from = plan[at - 1].target_pos_mm;
                const double v0 = TrajectoryPlanner::pathLength(before, from) / dt;
                std::deque<rnr::planner::PlannedSlice> q(plan.begin() + static_cast<std::ptrdiff_t>(at), plan.end());
                TrajectoryPlanner::planFeedHoldDeceleration(q, from, v0, cfg, dt);
                auto p = from;
                double v = v0;
                size_t i = at; // The planned slice the tool is in
                for (const auto& s : q) {
                    const double now = TrajectoryPlanner::pathLength(p, s.target_pos_mm) / dt;
                    // Never past the place the plan has reached after as many slices, and never more than one step of the
                    // deceleration (twice at the end of an acceleration) slower than before
                    double planned = 0.0;
                    auto pp = p;
                    for (size_t k = i; k < plan.size() && k <= i + 1; ++k) {
                        planned = std::max(planned, TrajectoryPlanner::pathLength(k > 0 ? plan[k - 1].target_pos_mm : pp, plan[k].target_pos_mm) / dt);
                    }
                    too_fast = std::max(too_fast, now - planned);
                    too_hard = std::max(too_hard, v - now);
                    while (i + 1 < plan.size() && plan[i].segment_index < s.segment_index) ++i;
                    while (i + 1 < plan.size() && plan[i].segment_index == s.segment_index && plan[i].segment_progress < s.segment_progress) ++i;
                    p = s.target_pos_mm;
                    v = now;
                }
                last_speed = std::max(last_speed, v);
            }
            const double step = decel * dt;
            const bool ok = too_fast < 0.1 && too_hard < 2.2 * step && last_speed <= 1.1 * step;
            if (!ok) std::printf("  %.40s decel %.0f: %.1f mm/s faster than planned, slows down by %.1f in a slice, ends at %.1f (one step %.1f)\n",
                                 text + 8, decel, too_fast, too_hard, last_speed, step);
            CHECK(ok);
        }
    }
    {   // On the board: 100 mm/s with 100 mm/s2 needs 50 mm, more than is queued
        ProbeRig r([](rnr::core::MachineConfig& c, RnrLikeBoard&) {
            c.start_lift_to_safe_z = false;
            for (auto& ax : c.axes) { ax.deceleration_mm_s2 = 100.0; ax.acceleration_mm_s2 = 1000.0; }
        });
        std::string many = "G21 G90\n";
        for (int i = 1; i <= 400; ++i) many += "G0 X" + std::to_string(i * 0.5) + "\n";
        CHECK(r.c->loadGCodeString(many + "M30\n"));
        r.c->startJob();
        CHECK(waitUntil([&] { return r.at(0) > 25.0; }, 5000));
        r.c->stopJob();
        CHECK(r.idle(8000));
        CHECK(r.at(0) > 60.0 && r.at(0) < 140.0);
        CHECK(r.readoutIsTrue());
        r.c->jogStep(rnr::core::Axis::Z, 0.1, 300.0);
        CHECK(r.idle(8000));
        CHECK(r.board->hard_stop_steps < 30);
    }
}

// Stopping a move made during a tool change (STOP JOG, a cancelled height map, ABORT SCRIPT) stops that move only. The
// tool change went with it: the job stood at Idle, and Cycle Start asked for the same tool again
void testStopDuringToolChange() {
    std::cout << "[M6] Stopping a move during a tool change keeps the tool change\n";
    const auto run = [](rnr::core::MachineController& c, const char* name) {
        auto cfg = c.getConfig();
        cfg.is_mill = true;
        cfg.require_homing = false;
        cfg.scripting.m6_script_enabled = false;
        cfg.tool_change.move_to_park_xy = false;
        cfg.tool_change.safe_z_mm = 5.0;
        c.applyConfig(cfg);
        const auto in = [&](ControllerState s, int ms) { return waitUntil([&] { return c.getTelemetry().state == s; }, ms); };
        const auto wait = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
        int bad = 0;
        for (int kind = 0; kind < 5; ++kind) {
            bool ok = c.loadGCodeString("G21 G90\nG0 X2\nT2 M6\nG0 X4\nM30\n");
            c.startJob();
            ok = ok && in(ControllerState::ToolChangeHold, 15000);
            wait(200);
            if (kind == 0 || kind == 4) {
                c.jogStep(rnr::core::Axis::X, 40.0, 600.0);
                ok = ok && in(ControllerState::Jogging, 1000);
                wait(200);
                c.jogStop();
                if (kind == 4) c.stopJob(); // Stop ends the job all the same
            } else if (kind == 1) {
                c.startSurfaceProbing(0.0, 10.0, 0.0, 10.0, 2, 2);
                ok = ok && waitUntil([&] { return c.getTelemetry().surface_probing_active; }, 2000);
                wait(300);
                c.cancelSurfaceProbing();
                ok = ok && waitUntil([&] { return !c.getTelemetry().surface_probing_active; }, 8000);
            } else if (kind == 2) {
                c.runScriptString("cnc.gcode('G1 X40 F600') cnc.wait_idle() cnc.gcode('G1 X60 F600')", true);
                ok = ok && in(ControllerState::Jogging, 3000);
                wait(200);
                c.cancelScript();
                ok = ok && waitUntil([&] { return !c.isScriptRunning(); }, 5000);
            } else {
                ok = ok && c.executeMdiCommand("G1 X40 F600");
                wait(200);
                c.jogStop();
            }
            const auto rest = kind == 4 ? ControllerState::Idle : ControllerState::ToolChangeHold;
            ok = ok && in(rest, 5000);
            wait(200);
            auto t = c.getTelemetry();
            ok = ok && t.state == rest && t.pending_tool_number == (kind == 4 ? 0 : 2) && t.work_pos_mm[0] < 20.0;
            if (kind != 4) {
                c.startJob(); // The tool is in: the program goes on after the M6
                ok = ok && waitUntil([&] { t = c.getTelemetry(); return t.state == ControllerState::Idle && std::abs(t.work_pos_mm[0] - 4.0) < 0.01; }, 15000);
                ok = ok && t.current_tool_number == 2;
            }
            if (!ok) {
                ++bad;
                t = c.getTelemetry();
                std::printf("  %s, case %d: state %d, tool %d, waiting for %d, X %.2f, \"%s\"\n", name, kind, int(t.state),
                            int(t.current_tool_number), int(t.pending_tool_number), t.work_pos_mm[0], t.active_fault_message.c_str());
                c.stopJob();
                in(ControllerState::Idle, 5000);
            }
        }
        return bad;
    };
    int bad_sim = 0, bad_board = 0;
    std::thread sim([&] {
        rnr::core::RnRController c;
        if (!c.resetFromEStop()) ++bad_sim;
        bad_sim += run(c, "simulator");
    });
    std::thread board([&] { ProbeRig r; bad_board = run(*r.c, "RNR board"); });
    sim.join();
    board.join();
    CHECK(bad_sim == 0);
    CHECK(bad_board == 0);
}

// The board acknowledges the last move before an M6 a little later. With the spindle already off nothing waited for that: the
// late answer set the program back to that move, and after the change it was made again and the same tool asked for again
void testToolChangeWaitsForTheBoard() {
    std::cout << "[M6] A board that answers late does not set the program back at a tool change\n";
    StartRig r;
    auto cfg = r.c->getConfig();
    cfg.tool_change.mode = rnr::core::ToolChangeMode::ManualPrompt;
    cfg.tool_change.move_to_park_xy = false;
    r.c->applyConfig(cfg);
    r.board->late_ack_ms = 60;
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nG1 X4 F1200\nT2 M6\nG0 X6\nT3 M6\nG0 X8\nM30\n"));
    r.c->startJob();
    for (int tool = 2; tool <= 3; ++tool) {
        CHECK(waitUntil([&] { return r.t().state == ControllerState::ToolChangeHold; }, 20000));
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(r.t().pending_tool_number == tool);
        CHECK(std::abs(r.at(0) - 2.0 * tool) < 0.02);
        r.forget();
        r.c->startJob();
        r.watch([&] { const auto t = r.t(); return t.state == ControllerState::Idle || t.state == ControllerState::ToolChangeHold; });
        CHECK(r.t().current_tool_number == tool);
        CHECK(std::all_of(r.seen.begin(), r.seen.end(), [&](const auto& p) { return p[0] > 2.0 * tool - 0.02; })); // Not back
    }
    CHECK(r.t().state == ControllerState::Idle && r.isAt(8, 0, r.at(2)));
    CHECK(r.readoutIsTrue());
}

// Stop at any moment: the axes come to rest without a jolt and the readout is still true. The board holds up to 75 ms of
// motion: Stop at the end of a cut (the last slice sent was at rest), a second Stop, Stop right after a hold, in a held jog
// or in a probe move cancelled it at once. The axes stopped dead and the readout was off by up to 1 mm from then on
void testStopKeepsThePosition() {
    std::cout << "[Stop] The position after Stop in programs, jogs and probe moves\n";
    using rnr::core::Axis;
    auto wait = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    auto rested = [&](ProbeRig& r, const char* what, int ms) {
        const bool idle = r.idle(8000);
        wait(120);
        const bool ok = idle && r.readoutIsTrue() && r.board->hard_stop_steps < 110; // The last slice of a slow-down: 75 per axis
        if (!ok) std::printf("  %s after %d ms: state %d, stopped dead at %d steps\n", what, ms, int(r.t().state), r.board->hard_stop_steps.load());
        r.board->hard_stop_steps = 0;
        return ok;
    };
    std::atomic<int> bad{0}, done{0};
    auto need = [&](bool ok, const char* what) {
        if (!ok) { ++bad; std::printf("  not so: %s\n", what); }
    };
    std::vector<std::thread> rigs;
    auto rig = [&](auto body) { rigs.emplace_back([&, body] { body(); }); };
    for (int kind = 0; kind < 3; ++kind) {
        rig([&, kind] { // 0: Stop, 1: Stop twice, 2: Feed Hold, then Stop
            ProbeRig r;
            for (int i = 0; i < 16; ++i) {
                need(r.c->loadGCodeString("G21 G90\nG1 X8 F3000\nG4 P0.03\nG1 Y6\nM3 S5000\nG0 X0\nM5\nG1 Y0\nG4 P0.05\nM30\n"), "program loaded");
                r.c->startJob();
                const int ms = 60 + i * 83;
                wait(ms);
                if (kind == 2) { r.c->pauseJob(); wait(i * 7 % 90); }
                r.c->stopJob();
                if (kind == 1) { wait(i * 11 % 100); r.c->stopJob(); }
                bad += !rested(r, kind == 0 ? "Stop" : kind == 1 ? "Stop twice" : "hold and Stop", ms);
                ++done;
            }
        });
    }
    rig([&] {
        ProbeRig r;
        for (int i = 0; i < 12; ++i) {
            r.c->jogStartContinuous(Axis(i % 3), i % 2 == 0, 1.0);
            wait(120 + i * 23);
            r.c->stopJob();
            bad += !rested(r, "Stop in a held jog", 120 + i * 23);
            need(r.c->executeMdiCommand(i % 2 ? "G91 G0 X6" : "G91 G0 X-6"), "typed move accepted");
            wait(40 + i * 19);
            if (i % 3) r.c->stopJob(); else r.c->jogStop();
            bad += !rested(r, "Stop in a typed move", 40 + i * 19);
            ++done;
        }
    });
    rig([&] {
        ProbeRig r;
        for (int i = 0; i < 12; ++i) {
            const auto offset = r.t().work_offset_mm;
            if (i % 3 == 2) r.c->runScriptString("cnc.probe('Z', -5, 600)", true);
            else r.c->probeAxis(Axis::Z, i % 2 ? 5.0 : -5.0, 600.0);
            wait(150 + i * 21);
            if (i % 3 == 2) r.c->cancelScript(); else r.c->stopJob();
            bad += !rested(r, "Stop in a probe move", 150 + i * 21);
            need(r.t().work_offset_mm == offset, "no new work zero");
            ++done;
        }
    });
    rig([&] {
        ProbeRig r([](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            b.hole = std::array<int32_t, 3>{0, 0, static_cast<int32_t>(std::lround(6.0 * cfg.axes[0].steps_per_mm))};
        });
        for (int i = 0; i < 12; ++i) { // On the way to a wall, at the wall, and on the way back
            r.c->probeHoleCenterXY(14.0);
            wait(250 + i * 131);
            r.c->stopJob();
            bad += !rested(r, "Stop in hole probing", 250 + i * 131);
            r.c->executeMdiCommand("G53 G0 X0 Y0");
            bad += !rested(r, "back to the middle", 0);
            ++done;
        }
        CHECK(r.board->crashes == 0);
    });
    rig([&] {
        ProbeRig r([](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            b.probe_trip_z_steps = static_cast<int32_t>(std::lround(-2.0 * cfg.axes[2].steps_per_mm));
        });
        for (int i = 0; i < 8; ++i) {
            r.c->startSurfaceProbing(0.0, 6.0, 0.0, 6.0, 2, 2);
            wait(300 + i * 171);
            if (i % 2) r.c->cancelSurfaceProbing(); else r.c->stopJob();
            need(waitUntil([&] { return !r.t().surface_probing_active; }, 5000), "height map ended");
            bad += !rested(r, "cancelled height map", 300 + i * 171);
            ++done;
        }
    });
    rig([&] {
        ProbeRig r([](rnr::core::MachineConfig& cfg, RnrLikeBoard&) {
            cfg.axes[2].home_pin = 4; // Its end stop check is done
            cfg.axes[2].home_checked = rnr::core::AxisConfig::switchCode(4, cfg.axes[2].home_invert);
        });
        r.c->homeAxisBuiltIn(Axis::Z);
        wait(300);
        need(r.board->homing_setup, r.t().active_fault_message.c_str());
        r.c->stopJob();
        need(r.idle(3000), "idle after homing");
        need(!r.board->homing_setup, "set up for normal work"); // Limit switches count again
        ++done;
    });
    for (auto& t : rigs) t.join();
    CHECK(done == 3 * 16 + 3 * 12 + 8 + 1);
    CHECK(bad == 0);
}

// M0 as the last thing in a program: Cycle Start stopped at the same M0 again, for ever (on a GRBL-family board it started
// the whole program again). And a feed override changed during an M0 had the program stop there a second time
void testProgramStopAtTheEnd() {
    std::cout << "[Program] Cycle Start after an M0 at the end, and after a feed change during an M0\n";
    StartRig r;
    auto atStop = [&] { return waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 20000); };
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nG1 X3 F1200\nM8\nM0\nM5\nM30\n"));
    r.c->startJob();
    CHECK(atStop());
    r.forget();
    r.c->startJob();
    r.watch([&] { return r.t().state == ControllerState::Idle; });
    CHECK(r.isAt(3, 0, 0));
    CHECK(r.t().active_segment_index == r.t().total_segments);
    CHECK(r.t().active_fault_message.empty());
    CHECK((r.t().outputs_bitmask & rnr::core::OutputBit::OUT3_FloodCoolant) == 0); // M30
    CHECK(std::all_of(r.seen.begin(), r.seen.end(), [](const auto& p) { return std::abs(p[0] - 3) < 0.02; })); // Not run again

    // The same with a tool change as the last thing
    auto cfg = r.c->getConfig();
    cfg.tool_change.mode = rnr::core::ToolChangeMode::ManualPrompt;
    r.c->applyConfig(cfg);
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nG1 X4 F1200\nM8\nT5 M6\nM30\n"));
    r.c->startJob();
    CHECK(waitUntil([&] { return r.t().state == ControllerState::ToolChangeHold; }, 20000));
    r.c->startJob();
    r.forget();
    r.watch([&] { return r.t().state == ControllerState::Idle; });
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(r.t().state == ControllerState::Idle && r.t().current_tool_number == 5 && r.t().pending_tool_number == 0);
    CHECK(r.t().active_segment_index == r.t().total_segments);
    CHECK((r.t().outputs_bitmask & rnr::core::OutputBit::OUT3_FloodCoolant) == 0);
    CHECK(std::all_of(r.seen.begin(), r.seen.end(), [](const auto& p) { return std::abs(p[0] - 4) < 0.02; }) && std::abs(r.at(0) - 4) < 0.02);

    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nM0\nG1 X5 F1200\nM30\n"));
    r.c->startJob();
    CHECK(atStop());
    r.c->setFeedOverride(60.0f);
    r.c->startJob();
    CHECK(r.idle(20000));
    CHECK(std::abs(r.at(0) - 5) < 0.02 && std::abs(r.at(1)) < 0.02);
}

// A hold that ends just before a corner: the program went on with the line after the corner. The corner was left out and that
// whole line ran at a slant, up to 0.5 mm off
void testHoldNearACorner() {
    std::cout << "[Stop] Feed holds near corners keep to the path\n";
    std::string text = "G21 G90\n";
    std::vector<std::array<double, 3>> path{{0, 0, 0}};
    auto to = [&](double x, double y) {
        path.push_back({x, y, 0});
        text += "G1 X" + std::to_string(x) + " Y" + std::to_string(y) + " F5400\n";
    };
    for (int i = 0; i < 6; ++i) { // Corners of 90 and 30 degrees, and short moves
        to(4.0, i * 1.3 + 0.0); to(4.0, i * 1.3 + 0.65); to(2.0, i * 1.3 + 0.65); to(1.0, i * 1.3 + 1.1); to(0.0, i * 1.3 + 1.1); to(0.0, i * 1.3 + 1.3);
    }
    auto offPath = [&](const std::array<double, 3>& p) {
        double best = 1e9;
        for (size_t k = 1; k < path.size(); ++k) {
            const double dx = path[k][0] - path[k - 1][0], dy = path[k][1] - path[k - 1][1], len2 = dx * dx + dy * dy;
            const double t = len2 > 1e-12 ? std::clamp(((p[0] - path[k - 1][0]) * dx + (p[1] - path[k - 1][1]) * dy) / len2, 0.0, 1.0) : 0.0;
            best = std::min(best, std::hypot(path[k - 1][0] + t * dx - p[0], path[k - 1][1] + t * dy - p[1]));
        }
        return best;
    };
    std::vector<std::thread> rigs;
    std::array<double, 4> worst{}, missed{};
    for (int n = 0; n < 4; ++n) {
        rigs.emplace_back([&, n] {
            StartRig r;
            for (int run = 0; run < 3; ++run) {
                CHECK(r.c->loadGCodeString(text + "G0 X0 Y0\nM30\n"));
                r.forget();
                r.c->startJob();
                auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(60 + 23 * n + 11 * run);
                r.watch([&] {
                    const auto s = r.t().state;
                    if (std::chrono::steady_clock::now() > next && s == ControllerState::RunningGCode) {
                        r.c->pauseJob();
                        next = std::chrono::steady_clock::now() + std::chrono::milliseconds(90 + 7 * n + 13 * run);
                        if ((n + run) % 2) r.c->startJob(); // At once: it goes on when it has stopped
                    } else if (s == ControllerState::PausedHold && std::chrono::steady_clock::now() > next) {
                        r.c->startJob();
                        next = std::chrono::steady_clock::now() + std::chrono::milliseconds(70 + 17 * n + 5 * run);
                    }
                    return s == ControllerState::Idle;
                });
                for (const auto& p : r.seen) if (p[0] > 0.01 || p[1] > 0.01) worst[size_t(n)] = std::max(worst[size_t(n)], std::min(offPath(p), std::abs(p[0])));
                for (const auto& c : path) {
                    double best = 1e9;
                    for (size_t k = 1; k < r.seen.size(); ++k) {
                        const auto &a = r.seen[k - 1], &b = r.seen[k];
                        const double dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy;
                        const double t = len2 > 1e-12 ? std::clamp(((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / len2, 0.0, 1.0) : 0.0;
                        best = std::min(best, std::hypot(a[0] + t * dx - c[0], a[1] + t * dy - c[1]));
                    }
                    missed[size_t(n)] = std::max(missed[size_t(n)], best);
                }
            }
        });
    }
    for (auto& t : rigs) t.join();
    const double off = *std::max_element(worst.begin(), worst.end()), miss = *std::max_element(missed.begin(), missed.end());
    std::printf("  at most %.3f mm off the path, corners missed by %.3f mm\n", off, miss);
    CHECK(off < 0.07 && miss < 0.12); // Corners: between the ends of two slices
}

// Feed Hold again while the spindle spins up after the first one: the tool still stands in the cut. It went up, back to the
// start of the line and cut it a second time
void testHoldWhileTheSpindleSpinsUp() {
    std::cout << "[Stop] A second feed hold while the spindle spins up in the cut\n";
    ProbeRig r([](rnr::core::MachineConfig& c, RnrLikeBoard&) { c.spindle_ramp_up_s = 0.5; c.spindle_ramp_down_s = 0.0; });
    CHECK(r.c->loadGCodeString("G21 G90\nM3 S8000\nG1 Z-1 F600\nG1 X20 F1200\nM5\nM30\n"));
    r.c->startJob();
    CHECK(waitUntil([&] { return r.at(0) > 5.0; }, 8000));
    r.c->pauseJob();
    CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold && !r.t().torch_or_spindle_on; }, 3000));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const double x = r.at(0);
    for (int i = 0; i < 2; ++i) {
        r.c->startJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(200)); // Spinning up
        r.c->pauseJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(std::abs(r.at(0) - x) < 0.01);
    }
    r.c->startJob();
    double low_x = 1e9, high_z = -1e9;
    CHECK(waitUntil([&] {
        low_x = std::min(low_x, r.at(0));
        if (r.at(0) < 19.9) high_z = std::max(high_z, r.at(2));
        return r.t().state == ControllerState::Idle;
    }, 8000));
    CHECK(low_x > x - 0.01 && high_z < -0.99);
    CHECK(std::abs(r.at(0) - 20.0) < 0.01 && r.readoutIsTrue());
}

// Run From Line with "Ignore M6": the spindle ran before the ignored tool change, so it must run after it
void testStartAfterIgnoredToolChange() {
    std::cout << "[Program] Started in the middle, after a tool change that is ignored: the spindle runs\n";
    StartRig r;
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X0 Y0 Z5\nM3 S9000\nG1 X2 F1200\nT2 M6\nG1 X4\nG1 X12\nM5\nM30\n"));
    r.c->setNextGCodeLine(6);
    r.c->startJob();
    bool ran = false;
    CHECK(waitUntil([&] {
        const double x = r.at(0);
        if (x > 5 && x < 11) ran = ran || r.board->torchOn();
        return r.t().state == ControllerState::Idle;
    }, 20000));
    CHECK(ran);
    CHECK(!r.board->torchOn());
}

int32_t zSteps(const rnr::core::MachineConfig& cfg, double mm) {
    return static_cast<int32_t>(std::lround(mm * cfg.axes[2].steps_per_mm));
}

void testReadoutAfterAProbeContact() {
    std::cout << "[Probe] After a contact the readout is where the machine really is\n";
    using rnr::core::Axis;
    constexpr double kSurface = -6.0;
    // A lasting contact, and one too short for any status report: then the application needs a moment to notice the stop,
    // and the slices it sends until then are lost. The readout must be put right afterwards
    for (const int reports : {-1, 0}) {
        const char* touch = reports < 0 ? "lasting" : "light";
        auto surface = [&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            b.probe_trip_z_steps = zSteps(cfg, kSurface);
            b.contact_reports = reports;
        };
        // PROBE Z dialog: on the plate, and straight on the workpiece. The same, but for the plate thickness
        for (const bool on_workpiece : {false, true}) {
            ProbeRig r(surface);
            CHECK(r.script(on_workpiece ? "p.probe_z(true)" : "p.probe_z(false)"));
            const double want = r.at(2) - kSurface + (on_workpiece ? 0.0 : r.cfg.probe.plate_thickness_mm);
            std::printf("  %s touch, %s: work Z %.3f, true height %.3f, %d slices lost\n", touch,
                        on_workpiece ? "workpiece" : "plate", r.t().work_pos_mm[2], want, r.board->dropped_slices.load());
            CHECK(r.t().last_probe_hit);
            CHECK(std::abs(r.t().work_pos_mm[2] - want) < 0.1);
            CHECK(std::abs(r.at(2) - kSurface - (r.cfg.probe.retract_mm + 5.0)) < 0.1);
            CHECK(r.readoutIsTrue());
            CHECK((r.board->dropped_slices == r.board->after_contact || reports == 0) && r.board->cut_short == 0);
        }
        {   // The built-in tool setter probe: retracts by itself
            ProbeRig r(surface);
            r.c->probeZWithToolSetter();
            CHECK(r.idle());
            CHECK(r.t().last_probe_hit);
            CHECK(std::abs(r.t().work_pos_mm[2] - (r.at(2) - kSurface + r.cfg.probe.plate_thickness_mm)) < 0.15);
            CHECK(r.readoutIsTrue());
            CHECK(r.board->dropped_slices == r.board->after_contact || reports == 0);
        }
        {   // Height map: a lift and a move to the next point after every contact
            ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
                surface(cfg, b);
                cfg.probe.surface_clearance_z_mm = 2.0;
                cfg.probe.surface_max_depth_below_zero_mm = 10.0;
                b.second_sheet_from_x = static_cast<int32_t>(std::lround(5.0 * cfg.axes[0].steps_per_mm));
                b.second_trip_z = zSteps(cfg, kSurface - 0.5);
            });
            r.c->startSurfaceProbing(0.0, 10.0, 0.0, 10.0, 2, 2);
            CHECK(waitUntil([&] { return !r.t().surface_probing_active; }, 60000));
            const auto map = r.c->getSurfaceHeightMap();
            CHECK(map.is_valid && map.grid_z.size() == 4);
            if (map.grid_z.size() == 4) {
                std::printf("  %s touch, height map: %.3f %.3f %.3f %.3f\n", touch, map.grid_z[0], map.grid_z[1], map.grid_z[2], map.grid_z[3]);
                for (size_t i = 0; i < 4; ++i) CHECK(std::abs(map.grid_z[i] - (i % 2 ? kSurface - 0.5 : kSurface)) < 0.1);
            }
            CHECK(r.readoutIsTrue());
            CHECK(r.board->dropped_slices == r.board->after_contact || reports == 0);
        }
    }
}

void testProbeWithoutAContact() {
    std::cout << "[Probe] Hole centre, no contact, and a board that stops without a reason\n";
    using rnr::core::Axis;
    // Four walls, with moves back between them. The tip starts 2 mm and -1.5 mm off the centre. With late reports a slice is
    // still sent after some of the contacts: the board ignores it, and the position must be right all the same. 120 ms: the
    // computer stops the program now and then, between reading a report and using it. Such a report is not the present state
    // (before the fix it was taken for it, and the machine position was up to 0.5 mm off from then on)
    for (const int late : {0, 12, 120}) {
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            cfg.probe.tool_diameter_mm = 0.0;
            b.hole = std::array<int32_t, 3>{static_cast<int32_t>(std::lround(-2.0 * cfg.axes[0].steps_per_mm)),
                                            static_cast<int32_t>(std::lround(1.5 * cfg.axes[1].steps_per_mm)),
                                            static_cast<int32_t>(std::lround(10.0 * cfg.axes[0].steps_per_mm))};
        });
        r.board->late_report_every = late > 100 ? 5 : 1;
        r.board->late_report_ms = late;
        r.c->probeHoleCenterXY(24.0);
        CHECK(r.idle());
        std::printf("  hole centre: board X%.3f Y%.3f (hole at X-2 Y1.5), work X%.3f Y%.3f\n", r.at(0), r.at(1), r.t().work_pos_mm[0], r.t().work_pos_mm[1]);
        CHECK(std::abs(r.at(0) + 2.0) < 0.1 && std::abs(r.at(1) - 1.5) < 0.1);
        CHECK(std::abs(r.t().work_pos_mm[0]) < 0.02 && std::abs(r.t().work_pos_mm[1]) < 0.02);
        CHECK(r.readoutIsTrue());
        std::printf("  reports %d ms late: %d slices ignored, %d of them right after a contact, %d cut short\n", late,
                    r.board->dropped_slices.load(), r.board->after_contact.load(), r.board->cut_short.load());
        CHECK((late > 100 || r.board->dropped_slices == r.board->after_contact) && r.board->cut_short == 0);
    }
    {   // Nothing there: the whole way is run, a message, no new zero, and the probe is not left armed
        ProbeRig r;
        r.c->probeAxis(Axis::Z, -4.0, 300.0);
        CHECK(r.idle());
        CHECK(!r.t().last_probe_hit);
        CHECK(r.t().active_fault_message.find("no probe contact") != std::string::npos);
        CHECK(std::abs(r.at(2) + 4.0) < 0.02 && std::abs(r.t().work_offset_mm[2]) < 1e-9);
        CHECK(r.readoutIsTrue());
        r.board->probe_trip_z_steps = r.steps(-4.5, 2); // A later move through this point must not be stopped
        CHECK(r.c->executeMdiCommand("G91 G0 Z-2"));
        CHECK(r.idle());
        CHECK(std::abs(r.at(2) + 6.0) < 0.02);
        CHECK(r.readoutIsTrue());
    }
    {   // A contact at the very end of the search still counts
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) { b.probe_trip_z_steps = zSteps(cfg, -3.95); });
        r.c->probeAxis(Axis::Z, -4.0, 300.0);
        CHECK(r.idle());
        CHECK(r.t().last_probe_hit);
        CHECK(r.readoutIsTrue());
    }
    for (const bool follows : {false, true}) {
        // The board has stopped, nobody knows why: no zero is set, and the readout is the true position
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            b.silent_stop_z = zSteps(cfg, -3.0);
            b.latch_follows = follows;
        });
        const auto t0 = std::chrono::steady_clock::now();
        r.c->probeAxis(Axis::Z, -20.0, 300.0);
        CHECK(r.idle());
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(2500)); // The whole search would be 4 s
        std::cout << "  message: " << r.t().active_fault_message << "\n";
        CHECK(!r.t().last_probe_hit);
        CHECK(r.t().active_fault_message.find("board stopped") != std::string::npos);
        CHECK(std::abs(r.at(2) + 3.0) < 0.3 && std::abs(r.t().work_offset_mm[2]) < 1e-9);
        CHECK(r.readoutIsTrue());
    }
}

// The orange corner dots: touch the X edge, drive around the corner, touch the Y edge
void testOutsideCorners() {
    std::cout << "[Probe] Outside corners: around the corner without touching it\n";
    constexpr double kTip = 2.0, kClear = 5.0;
    struct Corner { const char* file; double dx, dy; };
    std::vector<std::thread> threads; // Four machines at once: each takes some seconds of real motion
    std::mutex out;
    for (const Corner k : {Corner{"outside_corner_top_left", 1, -1}, Corner{"outside_corner_top_right", -1, -1},
                           Corner{"outside_corner_bottom_left", 1, 1}, Corner{"outside_corner_bottom_right", -1, 1}}) {
        for (const double along : {0.5, kClear}) { // Start: how far from the corner along Y
            threads.emplace_back([k, along, &out] {
                // The start is X0 Y0. The corner of the part is 6 mm away in X
                const double cx = k.dx * 6.0, cy = -k.dy * along;
                ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
                    cfg.probe.tool_diameter_mm = 2.0 * kTip;
                    cfg.probe.xy_clearance_mm = kClear;
                    const double xs = cfg.axes[0].steps_per_mm, ys = cfg.axes[1].steps_per_mm;
                    auto range = [](double c, double dir, double per_mm) { // 40 mm of part behind the edge, grown by the tip
                        const double a = c - dir * kTip, z = c + dir * 40.0;
                        return std::pair<int32_t, int32_t>(static_cast<int32_t>(std::lround(std::min(a, z) * per_mm)),
                                                           static_cast<int32_t>(std::lround(std::max(a, z) * per_mm)));
                    };
                    const auto x = range(cx, k.dx, xs), y = range(cy, k.dy, ys);
                    b.part = std::array<int32_t, 4>{x.first, x.second, y.first, y.second};
                });
                r.c->runScriptFile(std::string("scripts/mill/probing/") + k.file + ".lua", true);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                const bool done = r.idle(45000);
                const auto off = r.t().work_offset_mm;
                std::lock_guard<std::mutex> lock(out);
                std::printf("  %s, %.1f mm from it: zero at X%.3f Y%.3f, corner at X%.3f Y%.3f\n", k.file, along, off[0], off[1], cx, cy);
                CHECK(done);
                CHECK(std::abs(off[0] - cx) < 0.08 && std::abs(off[1] - cy) < 0.08);
                CHECK(r.board->crashes == 0);
                CHECK(std::abs(r.at(2)) < 1e-6);
                CHECK(r.readoutIsTrue());
                CHECK(r.text().find("zeroed successfully") != std::string::npos);
                if (r.text().find("zeroed successfully") == std::string::npos) std::cout << r.text();
            });
        }
    }
    for (auto& t : threads) t.join();
    {   // Started too far from the corner: the way in X runs into the part. It stops there, and Y keeps its zero
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            cfg.probe.tool_diameter_mm = 2.0 * kTip;
            cfg.probe.xy_clearance_mm = kClear;
            b.part = std::array<int32_t, 4>{static_cast<int32_t>(std::lround(4.0 * cfg.axes[0].steps_per_mm)),
                                            static_cast<int32_t>(std::lround(60.0 * cfg.axes[0].steps_per_mm)),
                                            static_cast<int32_t>(std::lround(-60.0 * cfg.axes[1].steps_per_mm)),
                                            static_cast<int32_t>(std::lround(30.0 * cfg.axes[1].steps_per_mm))};
        });
        r.c->runScriptFile("scripts/mill/probing/outside_corner_top_left.lua", true);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CHECK(r.idle());
        std::printf("  too far from the corner: stopped %.2f mm after the contact\n", r.at(0) - 4.0);
        CHECK(r.at(0) - 4.0 < 3.0);
        CHECK(std::abs(r.t().work_offset_mm[1]) < 1e-9);
        CHECK(r.text().find("on the way in X") != std::string::npos);
        CHECK(r.readoutIsTrue());
    }
}

// All probing scripts on a virtual workpiece. The zero was off by the way the axis runs on after the contact; in a slot or a
// hole not much wider than the tip the probe went into the other wall at rapid speed; probe_z.lua took every plate for 15 mm
void testProbingScripts() {
    std::cout << "[Probe] All probing scripts: the zero is where the workpiece is, and nothing is hit on the way\n";
    std::mutex print;
    std::vector<std::thread> threads;
    auto with = [&](int routine, bool narrow, uint32_t seed) {
        threads.emplace_back([&print, routine, narrow, seed] {
            rnr::test::ProbingCase pc;
            ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
                rnr::test::makeProbingCase(pc, routine, narrow, seed, cfg);
                const double xs = cfg.axes[0].steps_per_mm, ys = cfg.axes[1].steps_per_mm, zs = cfg.axes[2].steps_per_mm;
                b.solid = [&pc, xs, ys, zs](const std::array<int32_t, 4>& s) { return pc.part.touches(s[0] / xs, s[1] / ys, s[2] / zs); };
            });
            const std::string why = rnr::test::runProbingCase(pc, {*r.c, [&](size_t a) { return r.at(a); },
                                                                   [&] { return r.board->crashes.load(); }, [&](int ms) { return r.idle(ms); }});
            CHECK(why.empty());
            if (why.empty()) return;
            std::lock_guard<std::mutex> lock(print);
            std::cout << why << r.text();
        });
    };
    for (int i = 0; i < rnr::test::kProbingRoutines; ++i) with(i, false, 1);
    for (int i : {16, 20, 21}) for (uint32_t seed : {1u, 2u}) with(i, true, seed);
    threads.emplace_back([&print] { // Height map of an uneven surface, then a program that follows it
        rnr::test::UnevenSurface s;
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            rnr::test::surfaceSettings(cfg);
            const double xs = cfg.axes[0].steps_per_mm, ys = cfg.axes[1].steps_per_mm, zs = cfg.axes[2].steps_per_mm;
            b.solid = [&s, xs, ys, zs](const std::array<int32_t, 4>& p) { return s.touches(p[0] / xs, p[1] / ys, p[2] / zs); };
        });
        const std::string why = rnr::test::runHeightMapCase(s, {*r.c, [&](size_t a) { return r.at(a); },
                                                                [&] { return r.board->crashes.load(); }, [&](int ms) { return r.idle(ms); }});
        CHECK(why.empty());
        std::lock_guard<std::mutex> lock(print);
        std::cout << (why.empty() ? "" : "  height map:\n") << why;
    });
    threads.emplace_back([] { // The part is much wider than the size in the settings: the probe comes down on it
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            cfg.probe.tool_diameter_mm = 4.0;
            cfg.probe.approx_size_x_mm = 20.0;
            cfg.probe.probe_depth_mm = 5.0;
            cfg.probe.fast_feed_mm_min = 300.0;
            const double xs = cfg.axes[0].steps_per_mm, zs = cfg.axes[2].steps_per_mm;
            b.solid = [xs, zs](const std::array<int32_t, 4>& s) { return std::abs(s[0] / xs) < 42.0 && s[2] / zs < -1.0; };
        });
        r.c->runScriptFile("scripts/mill/probing/center_web_x.lua", true);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CHECK(r.idle());
        CHECK(r.board->crashes == 0);
        CHECK(std::abs(r.at(2)) < 0.02 && !r.t().probe_contact_active); // Up again
        CHECK(std::abs(r.t().work_offset_mm[0]) < 1e-9);
        CHECK(r.text().find("wider than") != std::string::npos);
    });
    for (auto& t : threads) t.join();
}

// Bar and round part: out, down, touch, up, over to the other side. The probe starts above the part
void testCentersFromOutside() {
    std::cout << "[Probe] Center of a bar and of a block, from outside\n";
    for (const bool boss : {false, true}) {
        constexpr double kTip = 2.0, kCx = 1.5, kCy = -2.0;
        ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard& b) {
            cfg.probe.tool_diameter_mm = 2.0 * kTip;
            cfg.probe.approx_size_x_mm = cfg.probe.approx_size_y_mm = 20.0;
            cfg.probe.probe_depth_mm = 4.0;
            const double xs = cfg.axes[0].steps_per_mm, ys = cfg.axes[1].steps_per_mm;
            b.part = std::array<int32_t, 4>{static_cast<int32_t>(std::lround((kCx - 10.0 - kTip) * xs)), static_cast<int32_t>(std::lround((kCx + 10.0 + kTip) * xs)),
                                            static_cast<int32_t>(std::lround((kCy - 10.0 - kTip) * ys)), static_cast<int32_t>(std::lround((kCy + 10.0 + kTip) * ys))};
            b.part_top = zSteps(cfg, -1.0);
        });
        CHECK(r.script(boss ? "p.probe_outside_boss_center()" : "p.probe_outside_web_center(\"X\")"));
        const auto t = r.t();
        std::printf("  %s: zero at X%.3f Y%.3f, center at X%.1f Y%.1f\n", boss ? "block" : "bar", t.work_offset_mm[0], t.work_offset_mm[1], kCx, kCy);
        CHECK(std::abs(t.work_offset_mm[0] - kCx) < 0.05);
        CHECK(std::abs(t.work_offset_mm[1] - (boss ? kCy : 0.0)) < 0.05);
        CHECK(std::abs(r.at(2)) < 0.01); // Back at the height it started from
        CHECK(r.board->crashes == 0);
        CHECK(r.readoutIsTrue());
        if (r.text().find("Center zeroed") == std::string::npos) std::cout << r.text();
    }
}

void testRedDotZero() {
    std::cout << "[Laser] Zero Work Coordinates to Red Dot: X0 Y0 is where the dot is\n";
    rnr::core::RnRController c;
    auto cfg = c.getConfig();
    cfg.is_mill = false;
    cfg.operation_mode = rnr::core::OperationMode::Laser;
    cfg.laser.chiller_flow_pin = cfg.laser.door_interlock_pin = cfg.laser.laser_fault_pin = 0;
    cfg.laser.red_dot_offset_x_mm = 12.5;
    cfg.laser.red_dot_offset_y_mm = -3.0;
    c.applyConfig(cfg);
    CHECK(c.resetFromEStop());
    CHECK(c.executeMdiCommand("G0 X40 Y25"));
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 10000));
    for (int i = 0; i < 2; ++i) { // Twice: before the fix every click moved the zero further
        c.zeroWorkAtRedDot();
        const auto t = c.getTelemetry();
        CHECK(std::abs(t.work_pos_mm[0] - 12.5) < 1e-6 && std::abs(t.work_pos_mm[1] + 3.0) < 1e-6);
        CHECK(std::abs(t.work_pos_mm[2]) < 1e-9);
    }
}

// Air Pre-Flow Delay: the air is on for this long before the laser fires, but only when it was off
void testLaserAirPreflow() {
    std::cout << "[Laser] The air is on for the pre-flow time before the beam\n";
    // Two cuts close to each other (the air stays on in between), then one after a way longer than the post-flow time
    const std::string gcode = "G21 G90\nG0 X5\nM3 S1000\nG1 X10 F3000\nM5\nG0 X12\nM3\nG1 X15 F3000\nM5\nG0 X95\nM3\nG1 X98 F3000\nM5\nM30\n";
    auto setup = [&](rnr::core::MachineConfig& cfg, double preflow, bool auto_air) {
        cfg.is_mill = false;
        cfg.operation_mode = rnr::core::OperationMode::Laser;
        cfg.require_homing = false;
        cfg.laser.chiller_flow_pin = cfg.laser.door_interlock_pin = cfg.laser.laser_fault_pin = 0;
        cfg.laser.auto_air_assist = auto_air;
        cfg.laser.air_preflow_s = static_cast<float>(preflow);
        cfg.laser.air_postflow_s = 0.5f;
        cfg.axes[0].max_velocity_mm_s = 60.0;
    };
    struct Run { std::vector<double> lead_ms; double seconds = 0.0; };
    auto simulate = [&](double preflow, bool auto_air) {
        rnr::core::RnRController c;
        auto cfg = c.getConfig();
        setup(cfg, preflow, auto_air);
        c.applyConfig(cfg);
        CHECK(c.resetFromEStop());
        CHECK(c.loadGCodeString(gcode));
        Run run;
        auto air_since = std::chrono::steady_clock::now();
        bool air = false, beam = false;
        c.startJob();
        CHECK(waitUntil([&] {
            const auto t = c.getTelemetry();
            const auto now = std::chrono::steady_clock::now();
            const bool a = (t.outputs_bitmask & 4u) != 0, b = (t.outputs_bitmask & 1u) != 0;
            if (a && !air) air_since = now;
            if (b && !beam) run.lead_ms.push_back(a ? std::chrono::duration<double, std::milli>(now - air_since).count() : -1.0);
            air = a;
            beam = b;
            return t.state == ControllerState::Idle;
        }, 20000));
        run.seconds = c.getTelemetry().job_elapsed_seconds; // Counted in ticks: the same on a slow computer
        CHECK(waitUntil([&] { return !c.getTelemetry().laser_air_assist_active; }, 1000)); // After the post-flow of the last cut
        std::printf("  simulator, pre-flow %.1f s, auto air %d: %.2f s, air before the beam:", preflow, auto_air, run.seconds);
        for (const double ms : run.lead_ms) std::printf(" %.0f ms", ms);
        std::printf("\n");
        return run;
    };
    const Run with = simulate(0.4, true), without = simulate(0.0, true), manual = simulate(0.4, false);
    CHECK(with.lead_ms.size() == 3 && without.lead_ms.size() == 3 && manual.lead_ms.size() == 3);
    if (with.lead_ms.size() == 3) CHECK(with.lead_ms[0] > 370 && with.lead_ms[0] < 600 && with.lead_ms[2] > 370 && with.lead_ms[2] < 600);
    CHECK(with.seconds - without.seconds > 0.6 && with.seconds - without.seconds < 1.1); // Two waits, not three
    CHECK(std::abs(manual.seconds - without.seconds) < 0.3);                             // Without auto air nothing waits

    // The same on a board like the RNR: the output command with the air alone comes first
    ProbeRig r([&](rnr::core::MachineConfig& cfg, RnrLikeBoard&) { setup(cfg, 0.4, true); });
    CHECK(r.c->loadGCodeString(gcode));
    r.c->startJob();
    CHECK(waitUntil([&] { return r.t().state != ControllerState::Idle; }, 2000));
    CHECK(r.idle());
    const auto log = r.board->outputsLog();
    double first = -1.0;
    for (size_t i = 1; i < log.size() && first < 0.0; ++i) {
        if ((log[i].second & 1u) && log[i - 1].second == 4u) first = std::chrono::duration<double, std::milli>(log[i].first - log[i - 1].first).count();
    }
    std::printf("  RNR-like board: air %.0f ms before the beam, %d slices lost\n", first, r.board->dropped_slices.load());
    CHECK(first > 390 && first < 600);
    CHECK(r.board->dropped_slices == 0);
    CHECK(std::abs(r.at(0) - 98.0) < 0.02);
    CHECK(r.readoutIsTrue());
}

// Air Post-Flow Delay on the RNR-like board: the output commands decide, whatever the slices say. Before the fix the air went
// off with the beam at M5 and at the program end, and came on again for good at M0
struct AirRig : ProbeRig {
    AirRig(double preflow, double postflow) : ProbeRig([&](rnr::core::MachineConfig& c, RnrLikeBoard&) {
        c.is_mill = false;
        c.operation_mode = rnr::core::OperationMode::Laser;
        c.laser.chiller_flow_pin = c.laser.door_interlock_pin = c.laser.laser_fault_pin = 0;
        c.laser.auto_air_assist = true;
        c.laser.air_preflow_s = static_cast<float>(preflow);
        c.laser.air_postflow_s = static_cast<float>(postflow);
        c.axes[0].max_velocity_mm_s = 60.0;
    }) {}
    bool start(const std::string& gcode) {
        from = board->outputsLog().size();
        CHECK(c->loadGCodeString(gcode));
        c->startJob();
        return waitUntil([&] { return t().state != ControllerState::Idle; }, 2000);
    }
    bool run(const std::string& gcode) { return start(gcode) && idle(); }
    // What the board was told since start(), as "4 5 4 0" (1 = beam, 4 = air)
    std::string told() const {
        std::string s;
        const auto log = board->outputsLog();
        for (size_t i = from; i < log.size(); ++i) s += (s.empty() ? "" : " ") + std::to_string(log[i].second);
        return s;
    }
    // Seconds from every "beam off" to the air going off, for the times it did
    std::vector<double> tails() const {
        std::vector<double> r;
        const auto log = board->outputsLog();
        std::chrono::steady_clock::time_point off{};
        for (size_t i = std::max<size_t>(from, 1); i < log.size(); ++i) {
            if ((log[i - 1].second & 1u) && !(log[i].second & 1u)) off = log[i].first;
            if ((log[i - 1].second & 4u) && !(log[i].second & 4u)) r.push_back(std::chrono::duration<double>(log[i].first - off).count());
        }
        return r;
    }
    bool air() const { const auto log = board->outputsLog(); return !log.empty() && (log.back().second & 4u); }
    bool shown() const { return (t().outputs_bitmask & 4u) != 0; }
    bool airOff(int ms = 1500) { return waitUntil([&] { return !air() && !shown() && !t().laser_air_assist_active; }, ms); }
    void expect(const char* what, const std::string& want, size_t tail_count, double postflow) {
        const auto s = told();
        const auto ts = tails();
        bool ok = s == want && ts.size() == tail_count;
        for (const double x : ts) ok = ok && x > postflow - 0.03 && x < postflow + 0.2;
        CHECK(ok);
        std::printf("  %s: board told %s; air after the beam:", what, s.c_str());
        for (const double x : ts) std::printf(" %.2f s", x);
        std::printf("%s\n", ok ? "" : ("   WANTED " + want).c_str());
    }
    size_t from = 0;
};

void testLaserAirPostflowRnr() {
    std::cout << "[Laser] RNR-like board: the air stays on for the post-flow time after the beam\n";
    const std::string cuts = "G21 G90\nG0 X5\nM3 S1000\nG1 X10 F3000\nM5\nG0 X12\nM3\nG1 X15 F3000\nM5\nG0 X95\nM3\nG1 X98 F3000\nM5\n";
    keepingUp([&] {
        // A short way: the air stays on. A long one: off on the way, without a stop. At the end: off a little later
        AirRig r(0.0, 0.5);
        CHECK(r.run(cuts + "M30\n"));
        CHECK(r.air() && r.shown()); // The program does not wait for it
        CHECK(r.airOff());
        r.expect("three cuts", "5 4 5 4 0 5 4 0", 2, 0.5);
        CHECK(r.board->hard_stop_steps < 60 && r.board->dropped_slices == 0); // No dead stop when the air goes off on the way
        CHECK(std::abs(r.at(0) - 98.0) < 0.02 && r.readoutIsTrue());
    });
    keepingUp([&] {
        AirRig r(0.0, 0.5);
        // Without M30: off as well. With M8 in the program it stays on, and M30 ends that
        CHECK(r.run("G21 G90\nM3 S1000\nG1 X90 F3000\nM5\n"));
        CHECK(r.airOff());
        r.expect("no M30", "5 4 0", 1, 0.5);
        CHECK(r.run("G21 G90\nM8\nM3 S1000\nG1 X95 F3000\nM5\nG0 X90\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(900));
        CHECK(r.air() && r.shown());
        CHECK(r.run("G21 G90\nM8\nM3 S1000\nG1 X95 F3000\nM5\nM30\n"));
        CHECK(r.airOff());
        CHECK(!r.tails().empty() && r.tails().back() > 0.47 && r.tails().back() < 0.7);
    });
    keepingUp([&] {
        AirRig r(0.0, 0.0); // No post-flow: off with the beam, everywhere
        CHECK(r.run(cuts + "M30\n"));
        CHECK(r.airOff(200));
        r.expect("post-flow 0", "5 0 5 0 5 0", 3, 0.0);
        CHECK(r.start("G21 G90\nM3 S1000\nG1 X90 F3000\nM5\nM0\nM30\n"));
        CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 5000));
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        r.expect("post-flow 0, M0", "5 0", 1, 0.0);
        r.c->stopJob();
    });
    keepingUp([&] {
        auto seconds = [&](double postflow) {
            AirRig r(0.0, postflow);
            CHECK(r.run(cuts + "M30\n"));
            return r.t().job_elapsed_seconds;
        };
        const double with = seconds(0.5), without = seconds(0.0);
        std::printf("  time with post-flow %.2f s, without %.2f s\n", with, without);
        CHECK(std::abs(with - without) < 0.25);
    });
}

void testLaserAirPostflowStops() {
    std::cout << "[Laser] RNR-like board: the air at M0, Stop, hold and by hand\n";
    keepingUp([&] {
        AirRig r(0.2, 0.5);
        for (const bool m5 : {true, false}) {
            CHECK(r.start(std::string("G21 G90\nG0 X0\nM3 S1000\nG1 X10 F3000\n") + (m5 ? "M5\n" : "") + "M0\n" + (m5 ? "G0 X14\nM3\n" : "") + "G1 X20\nM5\nM30\n"));
            CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 5000));
            CHECK(r.airOff());
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            r.expect(m5 ? "M5 M0" : "M0", m5 ? "4 5 4 0" : "4 5 4 0", 1, 0.5);
            r.from = r.board->outputsLog().size();
            r.c->startJob(); // The air was off: pre-flow again
            CHECK(r.idle());
            CHECK(r.airOff());
            r.expect("  and on", "4 5 4 0", 1, 0.5);
            CHECK(std::abs(r.at(0) - 20.0) < 0.02 && r.readoutIsTrue());
        }
    });
    // M0 without M5: spindle, torch and beam stay on until the last move is finished, and go off then
    for (const int mode : {0, 1, 2}) keepingUp([&] {
        ProbeRig r([&](rnr::core::MachineConfig& c, RnrLikeBoard&) {
            c.is_mill = mode == 0;
            c.operation_mode = mode == 2 ? rnr::core::OperationMode::Laser : rnr::core::OperationMode::Plasma;
            c.laser.chiller_flow_pin = c.laser.door_interlock_pin = c.laser.laser_fault_pin = 0;
            c.thc.enabled = false;
            c.probe.probe_pin = 0;
        });
        CHECK(r.c->loadGCodeString("G21 G90\nM3 S1000\nG1 X20 F3000\nM0\nG1 X40\nM5\nM30\n"));
        r.c->startJob();
        CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 5000));
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(!(r.board->outputsLog().back().second & 1u) && !(r.t().outputs_bitmask & 1u));
        CHECK(r.board->stray_torch_slices == 0);
        r.c->startJob();
        CHECK(r.idle());
        CHECK(r.board->stray_torch_slices == 0 && r.board->dropped_slices == 0);
        CHECK(std::abs(r.at(0) - 40.0) < 0.02 && r.readoutIsTrue());
        std::printf("  M0 without M5, %s: %d slices without their output\n", mode == 0 ? "mill" : mode == 1 ? "plasma" : "laser", r.board->stray_torch_slices.load());
    });
    keepingUp([&] {
        // A mill spindle with ramp times: enabled until it has run down, and up to speed before the program goes on
        ProbeRig r([&](rnr::core::MachineConfig& c, RnrLikeBoard&) {
            c.spindle_ramp_up_s = 0.6;
            c.spindle_ramp_down_s = 0.8;
            c.probe.probe_pin = 0;
        });
        using clock = std::chrono::steady_clock;
        const auto seconds = [](clock::duration d) { return std::chrono::duration<double>(d).count(); };
        CHECK(r.c->loadGCodeString("G21 G90\nM3 S1000\nG1 X20 F3000\nM0\nG1 X40\nM5\nM30\n"));
        r.c->startJob();
        CHECK(waitUntil([&] { return r.at(0) > 19.99; }, 5000));
        const auto stopped = clock::now();
        CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 1000));
        CHECK(r.board->torchOn());
        CHECK(waitUntil([&] { return !r.board->torchOn(); }, 3000));
        const double run_down = seconds(clock::now() - stopped);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(!r.board->torchOn() && !(r.t().outputs_bitmask & 1u) && !r.t().spindle_ramping_down);
        r.c->startJob();
        CHECK(waitUntil([&] { return r.board->torchOn(); }, 1000));
        const auto on = clock::now();
        CHECK(waitUntil([&] { return r.at(0) > 20.01; }, 3000));
        const double run_up = seconds(clock::now() - on);
        CHECK(r.idle());
        std::printf("  M0 without M5, mill with ramps: off %.2f s after the last move, turning %.2f s before the next one\n", run_down, run_up);
        CHECK(run_down > 0.75 && run_down < 1.15);
        CHECK(run_up > 0.5 && run_up < 1.0);
        CHECK(r.board->stray_torch_slices == 0 && r.board->dropped_slices == 0);
        CHECK(std::abs(r.at(0) - 40.0) < 0.02 && r.readoutIsTrue());
    });
    keepingUp([&] {
        AirRig r(0.0, 0.5);
        // Stop in a cut
        CHECK(r.start("G21 G90\nM3 S1000\nG1 X60 F1200\nM5\nM30\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        r.c->stopJob();
        CHECK(r.idle());
        CHECK(r.air());
        CHECK(r.airOff());
        r.expect("Stop", "5 4 0", 1, 0.5);
        // Feed hold in a cut: the air stays on until the cut goes on
        CHECK(r.start("G21 G90\nM3 S1000\nG1 X60 F1200\nM5\nM30\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        r.c->pauseJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        CHECK(r.told() == "5 4" && r.shown());
        r.c->startJob();
        CHECK(r.idle());
        CHECK(r.airOff());
        CHECK(std::abs(r.at(0) - 60.0) < 0.02 && r.readoutIsTrue());
        CHECK(r.tails().size() == 1 && r.tails()[0] > 0.47 && r.tails()[0] < 0.7);
        // ...and Stop out of the hold ends it
        CHECK(r.start("G21 G90\nM3 S1000\nG1 X5 F1200\nM5\nM30\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        r.c->pauseJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(900));
        CHECK(r.air());
        r.c->stopJob();
        CHECK(r.airOff());
        // E-stop: off at once
        CHECK(r.start("G21 G90\nM3 S1000\nG1 X60 F1200\nM5\nM30\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
        r.c->triggerEStop();
        CHECK(r.airOff(100));
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        CHECK(!r.air());
    });
    keepingUp([&] {
        // A move right after the program does not keep it on, and switching it on by hand is not undone
        AirRig r(0.0, 0.5);
        CHECK(r.run("G21 G90\nM3 S1000\nG1 X5 F3000\nM5\nM30\n"));
        CHECK(r.c->executeMdiCommand("G1 X60 F2400"));
        CHECK(r.airOff());
        CHECK(r.idle());
        CHECK(!r.air() && !r.shown() && r.board->dropped_slices == 0 && std::abs(r.at(0) - 60.0) < 0.02);
        r.expect("move in the post-flow time", "5 4 0", 1, 0.5);
        CHECK(r.run("G21 G90\nM3 S1000\nG1 X65 F3000\nM5\nM30\n"));
        r.c->setAirAssist(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(900));
        CHECK(r.air() && r.shown() && r.t().laser_air_assist_active);
    });
}

// A laser is no spindle: nothing to spin up. Before the fix, continuing with the beam on and starting at a line held it for
// 0.1 s and more on one spot, at a start even where the head happened to stand
void testLaserStartsWithoutABurn() {
    std::cout << "[Laser] RNR-like board: continuing and starting in the middle do not hold the beam on one spot\n";
    // Line 4 (from 0): the cut to X40. Line 9: a wait with the beam on, at X60
    const std::string prog = "G21 G90\nM3 S1000\nG0 X10\nG1 X20 F3000\nG1 X40\nM5\nG0 X60\nM3\nM8\nG4 P0.2\nG1 X70\nM5\nM30\n";
    for (const bool dynamic : {false, true}) {
        for (const int start : {4, 9}) {
            AirRig r(0.2, 0.0);
            auto cfg = r.c->getConfig();
            cfg.laser.dynamic_power_m4 = dynamic;
            r.c->applyConfig(cfg);
            CHECK(r.c->loadGCodeString(prog));
            r.c->setNextGCodeLine(static_cast<size_t>(start));
            r.c->startJob();
            CHECK(waitUntil([&] { return r.t().state != ControllerState::Idle; }, 2000));
            CHECK(r.idle());
            const auto on = r.board->torchOnAt();
            const double first = on.empty() ? -1.0 : on[0][0] / r.cfg.axes[0].steps_per_mm;
            const int still = r.board->still_torch_slices;
            std::printf("  start at line %d, M%d: beam on at X%.2f, %d ms without motion\n", start + 1, dynamic ? 4 : 3, first, still * 25);
            CHECK(std::abs(first - (start == 4 ? 20.0 : 60.0)) < 0.02);
            CHECK(still >= 8 && still <= 10); // Only the G4 of the program, and the odd slice at rest
            CHECK(std::abs(r.at(0) - 70.0) < 0.02 && r.readoutIsTrue());
        }
        {   // Starting at a rapid goes straight to its end, not first to where the cut before it ended
            AirRig g(0.0, 0.0);
            auto cfg = g.c->getConfig();
            cfg.laser.dynamic_power_m4 = dynamic;
            g.c->applyConfig(cfg);
            CHECK(g.c->loadGCodeString("G21 G90\nM3 S1000\nG1 X80 F6000\nG0 X10\nG1 X20 F3000\nM5\nM30\n"));
            g.c->setNextGCodeLine(3);
            g.c->startJob();
            double farthest = 0.0;
            CHECK(waitUntil([&] {
                farthest = std::max(farthest, g.at(0));
                return g.t().state != ControllerState::Idle;
            }, 2000));
            CHECK(waitUntil([&] {
                farthest = std::max(farthest, g.at(0));
                return g.t().state == ControllerState::Idle;
            }, 10000));
            const auto on = g.board->torchOnAt();
            std::printf("  start at a G0, M%d: farthest X%.2f, beam on at X%.2f\n", dynamic ? 4 : 3, farthest,
                        on.empty() ? -1.0 : on[0][0] / g.cfg.axes[0].steps_per_mm);
            CHECK(farthest < 20.05);
            CHECK(on.size() == 1 && std::abs(on[0][0] / g.cfg.axes[0].steps_per_mm - 10.0) < 0.02);
        }
        AirRig r(0.0, 0.5); // Feed hold in a cut, and M0 without M5
        auto cfg = r.c->getConfig();
        cfg.laser.dynamic_power_m4 = dynamic;
        r.c->applyConfig(cfg);
        CHECK(r.start("G21 G90\nG0 X1\nM3 S1000\nG1 X30 F1800\nM0\nG1 X40\nM5\nM30\n"));
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        r.c->pauseJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        const int after_hold = r.board->still_torch_slices;
        r.c->startJob();
        CHECK(waitUntil([&] { return r.t().state == ControllerState::PausedHold; }, 5000));
        const int after_m0 = r.board->still_torch_slices;
        r.c->startJob();
        CHECK(r.idle());
        std::printf("  M%d, continued after a hold: %d ms without motion, after M0: %d ms\n", dynamic ? 4 : 3,
                    (after_m0 - after_hold) * 25, (r.board->still_torch_slices - after_m0) * 25);
        CHECK(after_m0 - after_hold <= 2 && r.board->still_torch_slices - after_m0 <= 2);
        CHECK(std::abs(r.at(0) - 40.0) < 0.02 && r.readoutIsTrue());
    }
}

void testRnrCountersAreNotMachinePositions() {
    std::cout << "[RNR] A new machine position survives an E-stop although the board's counters keep their own zero\n";
    auto board = std::make_unique<RnrLikeBoard>();
    rnr::core::MachineController c(std::move(board), false);
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.require_homing = false;
    cfg.probe.probe_pin = 0;
    c.applyConfig(cfg);
    CHECK(c.connect());
    CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
    CHECK(c.resetFromEStop());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    c.triggerEStop();                                  // Counters == position here: the feedback counts as proven
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(c.resetFromEStop());
    c.restoreSavedPositions({100.0, 50.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}); // New machine zero (as homing sets)
    c.jogStep(rnr::core::Axis::X, 2.0, 1200.0);
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 5000));
    c.triggerEStop();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const auto t = c.getTelemetry();
    CHECK(std::abs(t.machine_pos_mm[0] - 102.0) < 1e-6); // Before the fix: 2.0 (the board's own count)
    CHECK(std::abs(t.machine_pos_mm[1] - 50.0) < 1e-6);
    // A move right after another one ends only when the board has had the time to run it
    CHECK(c.resetFromEStop());
    CHECK(c.executeMdiCommand("G1 X110 F3000"));
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 5000));
    CHECK(std::chrono::steady_clock::now() - t0 >= std::chrono::milliseconds(150)); // 8 mm at 50 mm/s: ~160 ms + run-out
}


void testKeyboardJog() {
    std::cout << "[Jog keys] Speed with and without Shift, text fields, E-stop, held keys\n";
    using rnr::ui::KeyboardJog;
    // Speed: the setting, or the maximum with Shift
    CHECK(std::abs(rnr::ui::jogSpeedRatio(40.0f, false) - 0.4) < 1e-6);
    CHECK(rnr::ui::jogSpeedRatio(40.0f, true) == 1.0);
    CHECK(rnr::ui::jogSpeedRatio(0.0f, false) == 0.05);
    CHECK(std::abs(rnr::ui::jogStepFeed(50.0f, false) - 1500.0) < 1e-6);
    CHECK(rnr::ui::jogStepFeed(50.0f, true) > 100000.0);

    KeyboardJog kb;
    KeyboardJog::Input in;
    auto x_plus = [&](bool down) { in.pos_down[0] = down; };
    // Held: sent again every frame. Released: this axis stops
    x_plus(true);
    CHECK(kb.update(in).continuous[0] == 1);
    in.neg_down[1] = true;
    auto o = kb.update(in);
    CHECK(o.continuous[0] == 1 && o.continuous[1] == -1 && !o.stop_all);
    x_plus(false);
    o = kb.update(in);
    CHECK(o.stop_axis[0] && o.continuous[0] == 0 && o.continuous[1] == -1);
    in.neg_down[1] = false;
    CHECK(kb.update(in).stop_axis[1] && !kb.active());
    // Both directions at once: no motion
    x_plus(true);
    in.neg_down[0] = true;
    CHECK(kb.update(in).continuous[0] == 0);
    in.neg_down[0] = false;
    CHECK(kb.update(in).continuous[0] == 1);
    // A text field takes the keyboard during a jog: stop, and the key that is still down does nothing afterwards
    in.text_input = true;
    o = kb.update(in);
    CHECK(o.stop_all && o.continuous[0] == 0);
    CHECK(!kb.update(in).stop_all);
    in.text_input = false;
    for (int i = 0; i < 10; ++i) CHECK(kb.update(in).continuous[0] == 0);
    x_plus(false);
    kb.update(in);
    x_plus(true);
    CHECK(kb.update(in).continuous[0] == 1);
    x_plus(false);
    kb.update(in);
    // Up pressed in the MDI field, also in the frames in which the focus comes back after Enter: never a jog
    in.text_input = true;
    in.pos_down[1] = true;
    CHECK(kb.update(in).continuous[1] == 0);
    in.pos_down[1] = false;
    kb.update(in);
    in.text_input = false;
    kb.update(in);              // Field left for a frame
    in.pos_down[1] = true;      // Up pressed exactly now
    CHECK(kb.update(in).continuous[1] == 0);
    in.text_input = true;
    CHECK(kb.update(in).continuous[1] == 0);
    in.text_input = false;
    for (int i = 0; i < 10; ++i) CHECK(kb.update(in).continuous[1] == 0);
    in.pos_down[1] = false;
    kb.update(in);
    // The same in step mode
    in.text_input = true;
    in.step = true;
    in.pos_down[1] = true;
    kb.update(in);
    in.text_input = false;
    for (int i = 0; i < 10; ++i) CHECK(kb.update(in).steps[1] == 0);
    in.pos_down[1] = false;
    kb.update(in);
    // One step per press; a key still down when Ctrl is released does not go on as a continuous jog
    x_plus(true);
    CHECK(kb.update(in).steps[0] == 1);
    CHECK(kb.update(in).steps[0] == 0);
    in.step = false;
    for (int i = 0; i < 3; ++i) CHECK(kb.update(in).continuous[0] == 0);
    x_plus(false);
    kb.update(in);
    // E-stop: stop, and a key held through the reset does not start a jog
    x_plus(true);
    kb.update(in);
    in.estop = true;
    CHECK(kb.update(in).stop_all);
    in.estop = false;
    CHECK(kb.update(in).continuous[0] == 0);
    x_plus(false);
    kb.update(in);
    // A only while it is an axis of its own
    in.pos_down[3] = true;
    CHECK(kb.update(in).continuous[3] == 0);
    in.a_enabled = true;
    CHECK(kb.update(in).continuous[3] == 1);
    in.a_enabled = false;
    CHECK(kb.update(in).stop_axis[3]);
}

void testMdiHistory() {
    std::cout << "[MDI] Up / Down recall the commands\n";
    rnr::ui::MdiHistory h;
    CHECK(!h.previous("") && !h.next());
    h.add("G0 X1");
    h.add("  G0 X2 ");
    h.add("G0 X2");
    h.add("   ");
    CHECK(h.size() == 2);
    // Back to the oldest and forward to what was being typed
    CHECK(h.previous("G1 Y") == "G0 X2");
    CHECK(h.previous("G0 X2") == "G0 X1");
    CHECK(!h.previous("G0 X1"));
    CHECK(h.next() == "G0 X2");
    CHECK(h.next() == "G1 Y");
    CHECK(!h.next());
    // A refused command stays in the field: Up goes to the one before it at once
    CHECK(h.previous("G0 X2") == "G0 X1");
    CHECK(h.next() == "G0 X2");
    CHECK(h.next() == "G0 X2");
    CHECK(!h.next());
    // Sending a recalled command starts again at the newest
    CHECK(h.previous("") == "G0 X2");
    CHECK(h.previous("") == "G0 X1");
    h.add("G0 X1");
    CHECK(h.size() == 3);
    CHECK(h.previous("") == "G0 X1");
    CHECK(h.previous("") == "G0 X2");
    for (int i = 0; i < 300; ++i) h.add("G0 Z" + std::to_string(i));
    CHECK(h.size() == rnr::ui::MdiHistory::kMaxEntries);
    CHECK(h.previous("") == "G0 Z299");
}

void testSettingsSearchMatching() {
    std::cout << "[Settings search] Words, beginnings of words, plurals\n";
    using rnr::ui::matchesSearch;
    using rnr::ui::searchWords;
    CHECK((searchWords("Steps/mm  $110") == std::vector<std::string>{"steps", "mm", "110"}));
    CHECK(searchWords(" - ").empty());
    CHECK(matchesSearch({}, "anything"));
    CHECK(matchesSearch(searchWords("accel"), "Motors max speed Acceleration"));
    CHECK(matchesSearch(searchWords("SPEED mot"), "Motors max speed"));      // Any order, any case
    CHECK(!matchesSearch(searchWords("speed probe"), "Motors max speed"));   // Every word must match
    CHECK(!matchesSearch(searchWords("tion"), "Acceleration"));              // Not in the middle of a word
    CHECK(matchesSearch(searchWords("limits"), "soft limit"));
    CHECK(matchesSearch(searchWords("$110"), "110 X maximum rate"));
}

void testSlavedAxis() {
    std::cout << "[Dual-Motor Gantry] A slaved A motor always has the position and the zero of its master axis\n";
    using rnr::core::Axis;
    using rnr::core::GantrySlave;
    auto board = std::make_unique<RnrLikeBoard>();
    RnrLikeBoard* raw = board.get();
    rnr::core::MachineController c(std::move(board), false);
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.require_homing = false;
    cfg.probe.probe_pin = 0;
    cfg.axes[3].steps_per_mm = 80.0;            // Wrong on purpose: A makes X's steps, so X's scale counts
    cfg.axes[3].soft_limits_enabled = true;     // Its own limits must not stop the gantry
    cfg.axes[3].soft_limit_min_mm = -1.0;
    cfg.axes[3].soft_limit_max_mm = 1.0;
    cfg.gantry_slave = GantrySlave::AFollowsX;
    c.applyConfig(cfg);
    CHECK(c.connect());
    CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
    CHECK(c.resetFromEStop());
    auto same = [&](size_t master) {
        const auto t = c.getTelemetry();
        return std::abs(t.machine_pos_mm[3] - t.machine_pos_mm[master]) < 1e-9 &&
               std::abs(t.work_pos_mm[3] - t.work_pos_mm[master]) < 1e-9 &&
               t.axis_homed[3] == t.axis_homed[master] &&
               std::abs(t.workspace_offsets_mm[t.active_workspace][3] -
                        t.workspace_offsets_mm[t.active_workspace][master]) < 1e-9;
    };
    auto idle = [&] { return waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 5000); };
    auto jogX = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            c.jogStartContinuous(Axis::X, true, 0.5);
            CHECK(same(0));                     // Also while it moves
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        c.jogStopAxis(Axis::X);
        CHECK(idle());
    };
    // Continuous jog: the A position stood still here, although the motor turned
    keepingUp([&] {
        jogX(300);
        CHECK(c.getTelemetry().machine_pos_mm[0] > 1.5);
    });
    CHECK(same(0));
    CHECK(raw->steps()[3] == raw->steps()[0] && raw->steps()[0] != 0); // The motor still copies every step
    // Zero buttons, zero all, set position, work offsets, G10 / G92, workspace change
    c.zeroWorkAxis(Axis::X);
    CHECK(same(0) && std::abs(c.getTelemetry().work_pos_mm[3]) < 1e-9);
    c.jogStep(Axis::X, 3.0, 3000.0);
    CHECK(idle() && same(0) && std::abs(c.getTelemetry().work_pos_mm[3] - 3.0) < 1e-6);
    c.zeroWorkAxis(Axis::A);                    // Not on its own
    CHECK(same(0) && std::abs(c.getTelemetry().work_pos_mm[3] - 3.0) < 1e-6);
    CHECK(c.getTelemetry().active_fault_message.find("A follows X") != std::string::npos);
    c.zeroAllWorkAxes();
    CHECK(same(0) && std::abs(c.getTelemetry().work_pos_mm[3]) < 1e-9);
    c.setWorkPosition(Axis::X, 25.0);
    CHECK(same(0) && std::abs(c.getTelemetry().work_pos_mm[3] - 25.0) < 1e-9);
    c.setWorkspaceOffset(0, {4.0, 5.0, 6.0, 99.0});
    CHECK(same(0) && c.getTelemetry().workspace_offsets_mm[0][3] == 4.0);
    c.setWorkspaceOffsetAxis(1, Axis::X, 7.0);
    CHECK(c.getTelemetry().workspace_offsets_mm[1][3] == 7.0);
    CHECK(c.executeMdiCommand("G10 L20 P1 X10 A50") && same(0));
    CHECK(c.executeMdiCommand("G92 X12") && same(0) && std::abs(c.getTelemetry().work_pos_mm[3] - 12.0) < 1e-9);
    CHECK(c.executeMdiCommand("G55") && same(0));
    CHECK(c.executeMdiCommand("G54") && same(0));
    CHECK(c.getConfig().workspace_offsets_mm == c.getTelemetry().workspace_offsets_mm);
    // MDI: X only, a programmed A target makes no motion of its own and does not slow X down
    const auto before = raw->steps();
    CHECK(c.executeMdiCommand("G0 X14 A500") && idle() && same(0));
    CHECK(raw->steps()[0] - before[0] == static_cast<int32_t>(std::llround(2.0 * cfg.axes[0].steps_per_mm)));
    CHECK(raw->steps()[3] - before[3] == raw->steps()[0] - before[0]);
    // A new machine position (as homing sets it) and the saved position of an older version
    c.restoreSavedPositions({100.0, 50.0, 0.0, 3.0}, {20.0, 0.0, 0.0, -8.0});
    CHECK(same(0) && std::abs(c.getTelemetry().work_pos_mm[3] - 80.0) < 1e-9);
    jogX(100);
    CHECK(same(0));
    CHECK(c.getTelemetry().active_fault_message.find("Position corrected") == std::string::npos);
    // Homing A alone is refused: it would move X's second motor
    c.homeAxis(Axis::A);
    CHECK(c.getTelemetry().state == ControllerState::Idle);
    CHECK(c.getTelemetry().active_fault_message.find("use X instead") != std::string::npos);
    // E-stop during a jog
    c.jogStartContinuous(Axis::X, true, 0.5);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    c.triggerEStop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK(same(0));
    // Independent again: A is an axis of its own, with its own zero
    CHECK(c.resetFromEStop());
    cfg = c.getConfig();
    cfg.gantry_slave = GantrySlave::None;
    cfg.axes[3].soft_limits_enabled = false;
    c.applyConfig(cfg);
    const double x = c.getTelemetry().work_pos_mm[0];
    c.zeroWorkAxis(Axis::A);
    CHECK(std::abs(c.getTelemetry().work_pos_mm[3]) < 1e-9 && c.getTelemetry().work_pos_mm[0] == x);
    c.jogStep(Axis::A, 2.0, 3000.0);
    CHECK(idle() && std::abs(c.getTelemetry().work_pos_mm[3] - 2.0) < 0.02 && c.getTelemetry().work_pos_mm[0] == x);
    // The setting has no meaning on a GRBL-family board: its A is a real axis
    cfg.gantry_slave = GantrySlave::AFollowsX;
    CHECK(cfg.gantryMasterAxis() == 0);
    cfg.board_id = "grblhal";
    CHECK(cfg.gantryMasterAxis() == -1);
}

void testSlavedAxisHoming() {
    std::cout << "[Dual-Motor Gantry] Homing and Z with a tool length keep A on its master (simulator)\n";
    using rnr::core::Axis;
    using rnr::core::GantrySlave;
    rnr::core::RnRController c;
    c.setSimulatorMode(true);
    c.connect();
    CHECK(c.resetFromEStop());
    auto cfg = c.getConfig();
    cfg.gantry_slave = GantrySlave::AFollowsY;
    cfg.workspace_offsets_mm[0] = {1.0, 2.0, 3.0, 40.0};
    c.applyConfig(cfg);
    CHECK(c.getTelemetry().workspace_offsets_mm[0][3] == 2.0);
    c.jogStep(Axis::Y, 5.0, 6000.0);
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 5000));
    c.homeAxis(Axis::Y);
    CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::Idle && t.axis_homed[1]; }, 20000));
    auto t = c.getTelemetry();
    CHECK(t.axis_homed[3]);
    CHECK(std::abs(t.machine_pos_mm[3] - t.machine_pos_mm[1]) < 1e-9);
    CHECK(std::abs(t.machine_pos_mm[1] - cfg.axes[1].home_pulloff_mm) < 0.02);
    CHECK(std::abs(t.work_pos_mm[3] - t.work_pos_mm[1]) < 1e-9);
    // Z master: the active tool length belongs to the Z frame, so A reads like Z with it
    cfg = c.getConfig();
    cfg.gantry_slave = GantrySlave::AFollowsZ;
    cfg.tool_table.mode = rnr::core::ToolLengthMode::ToolTable;
    cfg.tool_table.tools[2].length_mm = 11.0;
    c.applyConfig(cfg);
    CHECK(c.executeMdiCommand("G43 H2"));
    t = c.getTelemetry();
    CHECK(std::abs(t.work_offset_mm[2] - 14.0) < 1e-9);
    CHECK(std::abs(t.work_pos_mm[3] - t.work_pos_mm[2]) < 1e-9);
    c.zeroWorkAxis(Axis::Z);
    t = c.getTelemetry();
    CHECK(std::abs(t.work_pos_mm[2]) < 1e-9 && std::abs(t.work_pos_mm[3]) < 1e-9);
}

void testJogSpeedChange() {
    std::cout << "[Jog] Shift during a jog: up to the axis maximum and back, within the acceleration\n";
    using rnr::core::Axis;
    rnr::core::RnRController c;
    c.setSimulatorMode(true);
    c.connect();
    CHECK(c.resetFromEStop());
    auto cfg = c.getConfig();
    cfg.axes[0].max_velocity_mm_s = 80.0;
    cfg.axes[3].max_velocity_mm_s = 60.0;
    cfg.axes[2].max_velocity_mm_s = 20.0;
    c.applyConfig(cfg);
    double peak_x = 0.0, peak_z = 0.0;
    bool ramps = true; // Every change of the speed is within the acceleration, for the ticks (25 each) between two looks
    auto hold = [&](bool shift, int ms) {
        peak_x = peak_z = 0.0;
        double v = 0.0;
        // In ticks as well: however late they come, the speed has had its time
        const auto before = c.getTelemetry();
        const uint16_t from = before.tick_counter;
        uint16_t last_tick = from;
        double last = before.axis_vel_mm_min[0] / 60.0;
        const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (static_cast<uint16_t>(last_tick - from) < ms && std::chrono::steady_clock::now() < give_up) {
            c.jogStartContinuous(Axis::X, true, rnr::ui::jogSpeedRatio(25.0f, shift));
            c.jogStartContinuous(Axis::Z, false, rnr::ui::jogSpeedRatio(25.0f, shift));
            const auto t = c.getTelemetry();
            CHECK(t.state == ControllerState::Jogging);
            v = t.axis_vel_mm_min[0] / 60.0;
            const double most = std::max(cfg.axes[0].acceleration_mm_s2, cfg.axes[0].deceleration_mm_s2);
            const bool within = std::abs(v - last) <= most * static_cast<uint16_t>(t.tick_counter - last_tick) / 1000.0 + 0.01;
            if (!within) std::printf("  X from %.1f to %.1f mm/s within %d ms\n", last, v, static_cast<uint16_t>(t.tick_counter - last_tick));
            ramps = ramps && within;
            last = v;
            last_tick = t.tick_counter;
            peak_x = std::max(peak_x, v);
            peak_z = std::max(peak_z, t.axis_vel_mm_min[2] / 60.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return v;
    };
    CHECK(std::abs(hold(false, 300) - 20.0) < 0.01);          // 25 % of 80 mm/s
    CHECK(std::abs(hold(true, 500) - 80.0) < 0.01);           // Shift pressed: rapid, no stop in between
    CHECK(peak_x <= 80.01 && peak_z <= 20.01 && peak_z > 19.9); // Every axis at its own maximum
    CHECK(std::abs(hold(false, 500) - 20.0) < 0.01);          // Shift released: back to the setting
    CHECK(ramps);
    c.jogStop();
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 3000));
    // The refresh stops (window frozen, focus lost with the key down): the dead-man stops a rapid jog as well
    hold(true, 200);
    CHECK(waitUntil([&] { return c.getTelemetry().state == ControllerState::Idle; }, 2000));
    // A rapid step is limited to the axis
    c.jogStep(Axis::Z, 5.0, rnr::ui::jogStepFeed(25.0f, true));
    double vz = 0.0;
    CHECK(waitUntil([&] {
        const auto t = c.getTelemetry();
        vz = std::max(vz, t.axis_vel_mm_min[2] / 60.0);
        return t.state == ControllerState::Idle;
    }, 5000));
    CHECK(vz <= 20.2);
    // A gantry must keep within the slower of its two motors
    cfg = c.getConfig();
    cfg.gantry_slave = rnr::core::GantrySlave::AFollowsX;
    c.applyConfig(cfg);
    CHECK(std::abs(hold(true, 400) - 60.0) < 0.01);
    c.jogStop();
}

// An RNR-like board with a skewed gantry: X and A turn motors of their own, each with a home switch (IN1, IN2, active
// at and below the position 0 of that side). Slices take 25 ms each, a cancel drops the ones still queued. Like
// RnrLikeBoard it runs slices only in a run opened by Start Continuous Jog or Start Homing.
class SkewedGantryBoard final : public rnr::board::IBoardDriver {
public:
    double x_mm = 12.0, a_mm = 14.0;     // Distance of each side from its own switch
    bool a_switch_broken = false;
    double max_skew = 0.0;               // Largest difference of the two sides from the start
    int armed_a = 0;

    rnr::board::BoardCapabilities capabilities() const override {
        rnr::board::BoardCapabilities c;
        c.accesses_real_hardware = false;
        c.max_slices_in_flight = 3;
        return c;
    }
    bool open() override { open_ = true; return true; }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    rnr::board::BoardInfo info() const override { return {"Skewed gantry", "TEST"}; }
    bool readStatus(rnr::board::BoardStatus& out, uint32_t timeout_ms) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min<uint32_t>(timeout_ms, 2)));
        std::lock_guard<std::mutex> lock(m_);
        run();
        out = {};
        out.motion_active = true;
        out.ack_seq = seq_;
        out.live_steps = steps_;
        out.latched_steps = steps_;
        if (x_mm <= 0.0) out.inputs_bitmask |= 1u;
        if (a_mm <= 0.0 && !a_switch_broken) out.inputs_bitmask |= 2u;
        return true;
    }
    void configure(const rnr::core::MachineConfig&, bool) override {}
    void emergencyStop() override { cancelMotion(); }
    void clearEmergencyStop() override { std::lock_guard<std::mutex> lock(m_); steps_ = {}; }
    void cancelMotion() override { std::lock_guard<std::mutex> lock(m_); run(); queue_.clear(); run_open_ = false; }
    void setOutputs(uint8_t, bool) override {}
    void setOutputsAfterMotion(uint8_t, bool) override { cancelMotion(); }
    void setSpindlePwm(uint16_t, bool) override {}
    void setAxisPositions(const std::array<int32_t, 4>&) override {}
    void beginJog(rnr::core::Axis, bool) override { std::lock_guard<std::mutex> lock(m_); run_open_ = true; }
    void armHomeSwitchStop(rnr::core::Axis axis) override {
        std::lock_guard<std::mutex> lock(m_);
        run_open_ = true;
        if (axis == rnr::core::Axis::A) ++armed_a;
    }
    void armProbe(rnr::core::Axis) override {}
    bool sendSlice(rnr::board::SliceStream, const rnr::core::StepSlice& slice, bool, uint16_t* out_seq) override {
        std::lock_guard<std::mutex> lock(m_);
        const auto start = queue_.empty() ? std::chrono::steady_clock::now() : queue_.back().first;
        if (run_open_) queue_.push_back({start + std::chrono::milliseconds(25), slice});
        ++seq_;
        if (out_seq) *out_seq = seq_;
        return true;
    }
    std::pair<double, double> sides() { std::lock_guard<std::mutex> lock(m_); run(); return {x_mm, a_mm}; }

private:
    void run() {
        const double start_skew = skew0_ ? *skew0_ : a_mm - x_mm;
        skew0_ = start_skew;
        while (!queue_.empty() && queue_.front().first <= std::chrono::steady_clock::now()) {
            const auto& d = queue_.front().second.delta_steps;
            for (int i = 0; i < 4; ++i) steps_[i] += d[i];
            x_mm += d[0] / 200.0;
            a_mm += d[3] / 200.0;
            max_skew = std::max(max_skew, std::abs((a_mm - x_mm) - start_skew));
            queue_.pop_front();
        }
    }
    std::mutex m_;
    bool open_ = false, run_open_ = false;
    uint16_t seq_ = 0;
    std::array<int32_t, 4> steps_{};
    std::deque<std::pair<std::chrono::steady_clock::time_point, rnr::core::StepSlice>> queue_;
    std::optional<double> skew0_;
};

// The result of an end stop check of every configured switch (testEndStopCheck tests the check itself)
void markSwitchesChecked(rnr::core::MachineConfig& cfg) {
    for (auto& ax : cfg.axes) {
        ax.home_checked = rnr::core::AxisConfig::switchCode(ax.home_pin, ax.home_invert);
        ax.limit_minus_checked = rnr::core::AxisConfig::switchCode(ax.limit_minus_pin, ax.limit_minus_invert);
        ax.limit_plus_checked = rnr::core::AxisConfig::switchCode(ax.limit_plus_pin, ax.limit_plus_invert);
    }
}

struct SquareCase {
    double x, a;                // Distance from the switches at the start (<= 0: on the switch)
    bool   square = true;
    bool   broken = false;      // A's switch never triggers
    uint8_t a_pin = 2;
    bool   limits_shared = false;
};
struct SquareResult {
    bool homed = false;
    std::string message;
    double x = 0.0, a = 0.0, max_skew = 0.0, correction = 0.0, machine_x = 0.0, machine_a = 0.0;
    bool squared = false, estop = false;
    int armed_a = 0;
};

SquareResult homeSkewedGantry(const SquareCase& sc) {
    auto board = std::make_unique<SkewedGantryBoard>();
    auto* raw = board.get();
    raw->x_mm = sc.x;
    raw->a_mm = sc.a;
    raw->a_switch_broken = sc.broken;
    rnr::core::MachineController c(std::move(board), false);
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.probe.probe_pin = 0;
    cfg.gantry_slave = rnr::core::GantrySlave::AFollowsX;
    cfg.gantry_square = sc.square;
    cfg.gantry_square_max_mm = 4.0;
    cfg.axes[0].home_pin = 1;
    cfg.axes[3].home_pin = sc.a_pin;
    cfg.axes[0].homing_max_travel_mm = 40.0;
    if (sc.limits_shared) {
        cfg.axes[0].limit_minus_pin = 1;
        cfg.axes[3].limit_minus_pin = 2;
    }
    markSwitchesChecked(cfg);
    c.applyConfig(cfg);
    CHECK(c.connect());
    CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
    CHECK(c.resetFromEStop());
    c.homeAxis(rnr::core::Axis::X);
    waitUntil([&] { return c.getTelemetry().state != ControllerState::Homing; }, 25000);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const auto t = c.getTelemetry();
    SquareResult r;
    r.homed = t.axis_homed[0];
    r.estop = t.state == ControllerState::EStop;
    r.message = t.active_fault_message;
    std::tie(r.x, r.a) = raw->sides();
    r.max_skew = raw->max_skew;
    r.correction = t.gantry_square_correction_mm;
    r.squared = t.gantry_squared;
    r.machine_x = t.machine_pos_mm[0];
    r.machine_a = t.machine_pos_mm[3];
    r.armed_a = raw->armed_a;
    return r;
}

void testGantrySquaring() {
    std::cout << "[Dual-Motor Gantry] Homing squares the gantry with a home switch for each motor\n";
    // Each case has a machine of its own: they run at the same time
    const std::vector<SquareCase> cases = {
        {6.0, 8.0},                              // 0: X's switch first, A finishes alone
        {8.5, 6.0},                              // 1: A's switch first, X finishes alone
        {6.0, 6.0},                              // 2: already square
        {-0.5, 1.5},                             // 3: starts on X's switch
        {6.0, 8.0, true, true},                  // 4: A's switch is broken
        {6.0, 13.0},                             // 5: more skew than allowed
        {6.0, 8.0, false},                       // 6: squaring off
        {6.0, 8.0, true, false, 0},              // 7: no A switch configured
        {6.0, 8.0, true, false, 1},              // 8: both on one input
        {6.0, 8.0, true, false, 2, true},        // 9: the switches are the limit switches as well
    };
    std::vector<SquareResult> res(cases.size());
    std::vector<std::thread> threads;
    for (size_t i = 0; i < cases.size(); ++i) threads.emplace_back([&, i] { res[i] = homeSkewedGantry(cases[i]); });
    for (auto& t : threads) t.join();
    for (size_t i = 0; i < res.size(); ++i) {
        const auto& r = res[i];
        std::printf("  case %zu: homed %d, sides %.2f / %.2f mm, correction %.2f, most skew %.2f %s\n", i, r.homed, r.x, r.a,
                    r.correction, r.max_skew, r.message.c_str());
    }
    for (size_t i : {size_t{0}, size_t{1}, size_t{2}, size_t{3}, size_t{9}}) {
        const auto& r = res[i];
        CHECK(r.homed && r.squared && !r.estop);
        CHECK(std::abs(r.x - r.a) < 0.15);                       // Square: both sides as far from their switches
        CHECK(std::abs(r.x - 2.5) < 0.3);                        // Pulled off
        CHECK(std::abs(r.correction - (cases[i].a - cases[i].x)) < 0.2);
        CHECK(std::abs(r.machine_x - 2.5) < 0.02 && r.machine_a == r.machine_x);
    }
    CHECK(res[0].armed_a == 1 && res[1].armed_a == 0);
    for (size_t i : {size_t{4}, size_t{5}}) {
        const auto& r = res[i];
        CHECK(!r.homed && !r.squared && !r.estop);
        CHECK(r.message.find("the A home switch did not trigger within 4.0 mm") != std::string::npos);
        CHECK(std::abs((r.a - r.x) - (cases[i].a - cases[i].x)) < 0.011); // As skewed as before, not more
        CHECK(r.max_skew < 4.01);
        CHECK(r.x > 0.5);                                        // Off the switch
    }
    CHECK(res[6].homed && !res[6].squared && res[6].max_skew < 1e-9 && std::abs(res[6].a - res[6].x - 2.0) < 1e-9);
    for (size_t i : {size_t{7}, size_t{8}}) {
        CHECK(!res[i].homed && res[i].x == cases[i].x && res[i].a == cases[i].a); // Refused before anything moves
        CHECK(res[i].message.find("needs a home switch") != std::string::npos);
    }
    // Simulator: the cycle runs through
    rnr::core::RnRController c;
    c.setSimulatorMode(true);
    c.connect();
    CHECK(c.resetFromEStop());
    auto cfg = c.getConfig();
    cfg.gantry_slave = rnr::core::GantrySlave::AFollowsX;
    cfg.gantry_square = true;
    c.applyConfig(cfg);
    c.homeAxis(rnr::core::Axis::X);
    CHECK(waitUntil([&] { const auto t = c.getTelemetry(); return t.state == ControllerState::Idle && t.axis_homed[0]; }, 25000));
    CHECK(c.getTelemetry().gantry_squared && c.getTelemetry().axis_homed[3]);
}

// Board with inputs the test switches; it counts the slices it gets
class InputBoard final : public rnr::board::IBoardDriver {
public:
    std::atomic<uint16_t> inputs{0};
    std::atomic<uint16_t> noise{0};   // Inputs that only the next reading shows
    std::atomic<int> readings{0}, late_ms{0}; // Readings so far, and how late each one comes
    std::atomic<int> slices{0};
    rnr::board::BoardCapabilities capabilities() const override {
        rnr::board::BoardCapabilities c;
        c.accesses_real_hardware = false;
        return c;
    }
    bool open() override { open_ = true; return true; }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    rnr::board::BoardInfo info() const override { return {"Input board", "TEST"}; }
    bool readStatus(rnr::board::BoardStatus& out, uint32_t timeout_ms) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min<uint32_t>(timeout_ms, 2) + static_cast<uint32_t>(late_ms)));
        out = {};
        out.ack_seq = seq_;
        out.inputs_bitmask = static_cast<uint16_t>(inputs | noise.exchange(0));
        ++readings;
        return true;
    }
    void configure(const rnr::core::MachineConfig&, bool) override {}
    void emergencyStop() override {}
    void clearEmergencyStop() override {}
    void cancelMotion() override {}
    void setOutputs(uint8_t, bool) override {}
    void setOutputsAfterMotion(uint8_t, bool) override {}
    void setSpindlePwm(uint16_t, bool) override {}
    void setAxisPositions(const std::array<int32_t, 4>&) override {}
    void beginJog(rnr::core::Axis, bool) override {}
    void armHomeSwitchStop(rnr::core::Axis) override {}
    void armProbe(rnr::core::Axis) override {}
    bool sendSlice(rnr::board::SliceStream, const rnr::core::StepSlice&, bool, uint16_t* out_seq) override {
        ++slices;
        if (out_seq) *out_seq = ++seq_;
        return true;
    }
private:
    std::atomic<bool> open_{false};
    std::atomic<uint16_t> seq_{0};
};

void testEndStopCheck() {
    std::cout << "[Homing] Locked until every end stop was pressed by hand and seen to work\n";
    using rnr::core::Axis;
    using Phase = rnr::core::SwitchCheckPhase;
    auto board = std::make_unique<InputBoard>();
    auto* raw = board.get();
    rnr::core::MachineController c(std::move(board), false);
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    cfg.probe.probe_pin = 0;
    cfg.axes[0].home_pin = 1;
    cfg.axes[0].limit_minus_pin = 1;     // The same switch as X home (homes towards -)
    cfg.axes[0].limit_plus_pin = 2;
    cfg.axes[1].home_pin = 3;
    cfg.axes[1].home_invert = true;      // Normally closed: IN3 is on while the switch is free
    cfg.axes[2].home_pin = 4;
    c.applyConfig(cfg);
    raw->inputs = 1u << 2;
    CHECK(c.connect());
    CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
    CHECK(waitUntil([&] { return c.getTelemetry().homing_locked; }, 1000));
    CHECK(c.resetFromEStop());

    auto refused = [&] {
        c.homeAllAxes();
        c.homeAxis(Axis::X);
        c.homeAllAxesBuiltIn();
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        return c.getTelemetry().state != ControllerState::Homing && raw->slices == 0 &&
               c.getTelemetry().active_fault_message.find("Homing is locked") != std::string::npos;
    };
    CHECK(refused());
    CHECK(c.getTelemetry().active_fault_message.find("X home + limit-, X limit+, Y home, Z home") != std::string::npos);

    auto phase = [&](size_t item, Phase p) {
        return waitUntil([&] { const auto s = c.getSwitchCheck(); return s.active && s.current == item && s.phase == p; }, 2000);
    };
    const uint16_t rest = 1u << 2;
    auto readings = [&](int n) { return waitUntil([&, until = raw->readings + n] { return raw->readings >= until; }, 5000); };
    // Starting puts the machine in E-stop
    CHECK(c.startSwitchCheck(false));
    CHECK(c.getTelemetry().state == ControllerState::EStop);
    CHECK(c.getSwitchCheck().items.size() == 4);
    CHECK(phase(0, Phase::WaitPressed));
    // A short pulse (noise) is not a press, also when the readings come late: before the fix one was enough then
    for (const int late : {0, 80}) {
        raw->late_ms = late;
        CHECK(readings(2));
        raw->noise = 1u;
        CHECK(readings(4));
        CHECK(c.getSwitchCheck().phase == Phase::WaitPressed && raw->noise == 0);
    }
    raw->late_ms = 0;
    // The wrong switch, and two inputs together: not accepted
    raw->inputs = rest | 2u;
    CHECK(waitUntil([&] { return c.getSwitchCheck().notice.find("IN2 reacted, not IN1") != std::string::npos; }, 1000));
    raw->inputs = rest | 3u;
    CHECK(waitUntil([&] { return c.getSwitchCheck().notice.find("IN2 reacted together with IN1") != std::string::npos; }, 1000));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(readings(4));
    CHECK(c.getSwitchCheck().phase == Phase::WaitPressed && !c.getSwitchCheck().items[0].checked);
    raw->inputs = rest;
    CHECK(readings(4));
    // The right one: pressed and released
    raw->inputs = rest | 1u;
    CHECK(phase(0, Phase::WaitFreed));
    CHECK(!c.getSwitchCheck().items[0].checked);
    raw->inputs = rest;
    CHECK(phase(1, Phase::WaitPressed));
    CHECK(c.getSwitchCheck().items[0].checked);
    // Reset of the E-stop ends the check; what was checked stays, homing stays locked
    CHECK(c.resetFromEStop());
    CHECK(waitUntil([&] { return !c.getSwitchCheck().active; }, 1000));
    CHECK(refused());
    // Settings applied from a copy made before the check do not undo it
    auto stale = cfg;
    stale.start_safe_z_mm = 33.0;
    c.applyConfig(stale);
    CHECK(c.getConfig().start_safe_z_mm == 33.0 && c.getSwitchCheck().items[0].checked);
    // Go on with the rest
    CHECK(c.startSwitchCheck(false));
    CHECK(phase(1, Phase::WaitPressed));
    raw->inputs = rest | 2u;
    CHECK(phase(1, Phase::WaitFreed));
    raw->inputs = rest;
    CHECK(phase(2, Phase::WaitPressed));
    // Y is normally closed: a broken wire reads as pressed and never as released
    raw->inputs = 0;
    CHECK(phase(2, Phase::WaitFreed));
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    CHECK(!c.getSwitchCheck().items[2].checked);
    c.homeAxis(Axis::X);                                  // In E-stop and during the check: nothing starts
    CHECK(c.getTelemetry().state == ControllerState::EStop && raw->slices == 0);
    raw->inputs = rest;
    CHECK(phase(3, Phase::WaitPressed));
    raw->inputs = rest | 8u;
    CHECK(phase(3, Phase::WaitFreed));
    raw->inputs = rest;
    CHECK(waitUntil([&] { return !c.getSwitchCheck().active; }, 2000));
    CHECK(c.getSwitchCheck().homing_blocked.empty());
    CHECK(waitUntil([&] { return !c.getTelemetry().homing_locked; }, 1000));

    // Saved and read back with the settings
    const std::string ini = (std::filesystem::temp_directory_path() / "breakout_switch_check_test.ini").string();
    rnr::config::PersistentSettings ps, back;
    ps.machine = c.getConfig();
    CHECK(rnr::config::SettingsManager::saveToFile(ini, ps));
    CHECK(rnr::config::SettingsManager::loadFromFile(ini, back));
    std::error_code ec;
    for (const auto& f : {ini, ini + ".bak"}) std::filesystem::remove(f, ec);
    for (size_t a = 0; a < 4; ++a) CHECK(back.machine.axes[a].home_checked == ps.machine.axes[a].home_checked);
    CHECK(back.machine.axes[1].home_checked == rnr::core::AxisConfig::switchCode(3, true));

    // Another pin or polarity: that switch must be checked again
    cfg = c.getConfig();
    cfg.axes[2].home_pin = 5;
    c.applyConfig(cfg);
    CHECK(c.getSwitchCheck().homing_blocked.find("Open: Z home") != std::string::npos);
    cfg = c.getConfig();
    cfg.axes[2].home_pin = 4;
    c.applyConfig(cfg);
    CHECK(c.getSwitchCheck().homing_blocked.empty());
    cfg = c.getConfig();
    cfg.axes[0].limit_plus_invert = true;
    c.applyConfig(cfg);
    CHECK(c.getSwitchCheck().homing_blocked.find("Open: X limit+") != std::string::npos);
    cfg = c.getConfig();
    cfg.axes[0].limit_plus_invert = false;
    c.applyConfig(cfg);

    // Checked: homing starts. An axis without a switch: HOME ALL is refused before anything moves
    CHECK(c.resetFromEStop());
    raw->slices = 0;
    c.homeAxis(Axis::X);
    CHECK(c.getTelemetry().state == ControllerState::Homing);
    c.triggerEStop();
    CHECK(c.resetFromEStop());
    cfg = c.getConfig();
    cfg.axes[2].home_pin = 0;
    c.applyConfig(cfg);
    raw->slices = 0;
    c.homeAllAxes();
    CHECK(c.getTelemetry().state == ControllerState::Idle && raw->slices == 0);
    CHECK(c.getTelemetry().active_fault_message.find("no home switch input is configured for Z") != std::string::npos);
    // "Check again" locks homing at once
    CHECK(c.startSwitchCheck(true));
    CHECK(!c.getSwitchCheck().items[0].checked);
    c.cancelSwitchCheck();
    CHECK(!c.getSwitchCheck().active && !c.getSwitchCheck().homing_blocked.empty());
}

void testStepsCalibration() {
    std::cout << "[Motors] Steps/mm calibration: test move, measured distance, saved value\n";
    using rnr::core::Axis;
    using Cal = rnr::ui::StepsCalibration;
    using Step = Cal::Step;
    using Move = Cal::Move;
    auto board = std::make_unique<RnrLikeBoard>();
    RnrLikeBoard* raw = board.get();
    rnr::core::MachineController c(std::move(board), false);
    auto cfg = c.getConfig();
    cfg.is_mill = true;
    for (auto& a : cfg.axes) {
        a.steps_per_mm = 200.0;
        a.max_velocity_mm_s = 100.0;
        a.acceleration_mm_s2 = 1000.0;
        a.soft_limits_enabled = false;
    }
    cfg.gantry_slave = rnr::core::GantrySlave::AFollowsY;
    c.applyConfig(cfg);
    CHECK(c.connect());
    CHECK(waitUntil([&] { return c.getTelemetry().usb_connected; }, 2000));
    Cal cal;
    CHECK(!cal.startMove(c, Move::TakeUp));       // Not started, and in E-stop
    cal.begin(c.getTelemetry());
    cal.next();
    CHECK(!cal.startMove(c, Move::TakeUp) && cal.moving() == Move::None);
    CHECK(c.resetFromEStop());
    CHECK(waitUntil([&] { return Cal::canMove(c.getTelemetry()); }, 2000));
    // Runs one of the wizard's moves to its end, as the UI does (update every frame)
    auto run = [&](Move m) {
        if (!cal.startMove(c, m)) return false;
        return waitUntil([&] { cal.update(c.getTelemetry()); return cal.moving() == Move::None; }, 8000);
    };
    auto foreignMove = [&](Axis a, double mm) {
        c.jogStep(a, mm, 6000.0);
        CHECK(waitUntil([&] { cal.update(c.getTelemetry()); return c.getTelemetry().state == ControllerState::Idle; }, 5000));
        cal.update(c.getTelemetry());
    };

    // The machine really needs 160 steps per mm on Y, negative direction
    const double kTrue = 160.0;
    cal.begin(c.getTelemetry());
    CHECK(cal.step() == Step::Setup);
    cal.axis = 1;
    cal.positive = false;
    cal.distance_mm = 40.0;
    cal.feed_mm_min = 6000.0;
    cal.next();
    CHECK(run(Move::TakeUp) && cal.step() == Step::Test);
    CHECK(std::abs(c.getTelemetry().machine_pos_mm[1] + Cal::kTakeUpMm) < 0.01);
    auto before = raw->steps();
    CHECK(run(Move::Test) && cal.step() == Step::Measure);
    CHECK(raw->steps()[1] - before[1] == -8000);
    CHECK(std::abs(cal.travelledMm() + 40.0) < 0.006);
    CHECK(cal.newSteps() == 0.0 && !cal.save(c));  // Nothing entered: nothing can be saved
    cal.measured_mm = std::abs(raw->steps()[1] - before[1]) / kTrue; // 50 mm
    CHECK(std::abs(cal.newSteps() - kTrue) < 0.01);
    CHECK(!cal.movedSinceTest());
    foreignMove(Axis::Z, 1.0);                    // Raising Z does not matter, moving the axis itself does
    CHECK(!cal.movedSinceTest() && std::abs(cal.backMm() - 42.0) < 0.02);
    CHECK(cal.save(c) && cal.step() == Step::Done);
    CHECK(std::abs(c.getConfig().axes[1].steps_per_mm - kTrue) < 0.01);
    CHECK(c.getConfig().axes[3].steps_per_mm == c.getConfig().axes[1].steps_per_mm); // Second motor of the gantry
    CHECK(c.getConfig().axes[0].steps_per_mm == 200.0 && c.getConfig().axes[2].steps_per_mm == 200.0);
    // The way back is the same number of steps, not the same number of (wrong) millimetres
    CHECK(run(Move::Back));
    CHECK(std::abs(raw->steps()[1]) <= 2 && cal.backMm() == 0.0);
    // Test again: now the distance is right
    cal.next();
    CHECK(run(Move::TakeUp));
    before = raw->steps();
    CHECK(run(Move::Test));
    cal.measured_mm = std::abs(raw->steps()[1] - before[1]) / kTrue;
    CHECK(std::abs(cal.measured_mm - 40.0) < 0.01);
    CHECK(Cal::hint(kTrue, cal.newSteps()) == Cal::Hint::Matches);
    // Undo after a wrong entry
    cal.measured_mm = 20.0;
    CHECK(cal.save(c) && c.getConfig().axes[1].steps_per_mm > 300.0);
    CHECK(cal.undo(c) && std::abs(c.getConfig().axes[1].steps_per_mm - kTrue) < 0.01 && !cal.undo(c));

    // The axis is moved between the first and the measured move: start over
    cal.next();
    CHECK(run(Move::TakeUp) && cal.step() == Step::Test);
    foreignMove(Axis::Y, 1.0);
    CHECK(cal.step() == Step::TakeUp && !cal.note().empty() && cal.backMm() == 0.0);
    // ... or after the test: the operator is told, the measurement may still be right
    CHECK(run(Move::TakeUp) && run(Move::Test));
    foreignMove(Axis::Y, 1.0);
    CHECK(cal.step() == Step::Measure && cal.movedSinceTest());
    // STOP during the measured move: the distance is not used
    cal.next();
    CHECK(run(Move::TakeUp));
    cal.feed_mm_min = 600.0;
    CHECK(cal.startMove(c, Move::Test));
    CHECK(!cal.startMove(c, Move::Test));         // Already moving
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    cal.update(c.getTelemetry());
    CHECK(cal.moving() == Move::Test);
    c.jogStop();
    CHECK(waitUntil([&] { cal.update(c.getTelemetry()); return cal.moving() == Move::None; }, 3000));
    CHECK(cal.step() == Step::TakeUp && cal.note().find("stopped") != std::string::npos);
    CHECK(!cal.save(c));
    // E-stop during a move
    CHECK(cal.startMove(c, Move::TakeUp));
    c.triggerEStop();
    CHECK(waitUntil([&] { cal.update(c.getTelemetry()); return cal.moving() == Move::None; }, 2000));
    CHECK(cal.step() == Step::TakeUp && cal.note().find("interrupted") != std::string::npos);

    // Homed axis: a soft limit shortens the move, and new Steps/mm end the homed state of that axis only
    rnr::core::RnRController s;
    s.setSimulatorMode(true);
    s.connect();
    CHECK(s.resetFromEStop());
    cfg = s.getConfig();
    for (int a = 0; a < 2; ++a) {
        cfg.axes[a].home_pin = static_cast<uint8_t>(a + 1);
        cfg.axes[a].homing_feed_mm_min = 6000.0;
        cfg.axes[a].soft_limits_enabled = true;
        cfg.axes[a].soft_limit_min_mm = 0.0;
        cfg.axes[a].soft_limit_max_mm = 30.0;
    }
    s.applyConfig(cfg);
    for (Axis a : {Axis::X, Axis::Y}) {
        s.homeAxis(a);
        CHECK(waitUntil([&] { return s.getTelemetry().state == ControllerState::Idle &&
                                     s.getTelemetry().axis_homed[static_cast<size_t>(a)]; }, 30000));
    }
    Cal lim;
    lim.begin(s.getTelemetry());
    lim.distance_mm = 100.0;
    lim.feed_mm_min = 6000.0;
    lim.next();
    auto runLim = [&](Move m) {
        return lim.startMove(s, m) &&
               waitUntil([&] { lim.update(s.getTelemetry()); return lim.moving() == Move::None; }, 8000);
    };
    CHECK(runLim(Move::TakeUp) && lim.step() == Step::Test);
    CHECK(runLim(Move::Test) && lim.step() == Step::TakeUp && lim.note().find("soft limit") != std::string::npos);
    CHECK(!lim.startMove(s, Move::TakeUp) && !lim.note().empty()); // At the limit: no move at all
    CHECK(rnr::ui::writeStepsPerMm(s, false, 0, s.getConfig().axes[0].steps_per_mm * 1.1));
    CHECK(!s.getTelemetry().axis_homed[0] && s.getTelemetry().axis_homed[1]);
    CHECK(!rnr::ui::writeStepsPerMm(s, false, 0, 0.0) && !rnr::ui::writeStepsPerMm(s, false, 4, 100.0));

    // What the wizard says about the size of the correction
    CHECK(Cal::hint(200.0, 201.0) == Cal::Hint::None);
    CHECK(Cal::hint(200.0, 400.5) == Cal::Hint::Microsteps && Cal::hint(1600.0, 199.0) == Cal::Hint::Microsteps);
    CHECK(Cal::hint(200.0, 200.0 * 25.4) == Cal::Hint::Inches && Cal::hint(200.0, 200.0 / 25.4) == Cal::Hint::Inches);
    CHECK(Cal::hint(200.0, 260.0) == Cal::Hint::Large && Cal::hint(200.0, 0.0) == Cal::Hint::None);
}

// The user manual (F1): every file is readable, every label is on its screenshot, and the search finds the right page
void testUserManual() {
    std::cout << "User manual\n";
    namespace manual = rnr::ui::manual;
    const auto m = manual::Manual::load("resources/manual");
    for (const auto& e : m.errors) std::fprintf(stderr, "  %s\n", e.c_str());
    CHECK(m.errors.empty());
    CHECK(!m.pages.empty());
    for (const auto& p : m.pages) {
        if (p.image.empty()) continue;
        rnr::util::RgbaImage img;
        const bool ok = rnr::util::loadPngFile(m.dir + "/images/" + p.image, img);
        if (!ok) std::fprintf(stderr, "  %s cannot be decoded\n", p.image.c_str());
        CHECK(ok);
        CHECK(img.pixels.size() == static_cast<size_t>(img.width) * static_cast<size_t>(img.height) * 4);
        CHECK(!p.callouts.empty());
        for (const auto& c : p.callouts) {
            const bool inside = c.x >= 0 && c.y >= 0 && c.w > 0 && c.h > 0 && c.x + c.w <= img.width && c.y + c.h <= img.height;
            if (!inside) std::fprintf(stderr, "  %s: label \"%s\" is outside the screenshot\n", p.id.c_str(), c.title.c_str());
            CHECK(inside);
        }
    }

    const auto first = [&](const char* query) {
        const auto hits = manual::search(m, query);
        return hits.empty() ? std::string() : m.pages[static_cast<size_t>(hits.front().page)].id;
    };
    CHECK(first("zero all") == "dro/position");
    CHECK(first("limit override") == "dro/alarm");
    CHECK(first("plate thick") == "dro/probe_z"); // Beginnings of words
    CHECK(first("motors dir invert") == "motors/axis"); // One word is in the group title
    CHECK(first("DUAL-MOTOR GANTRY") == "motors/gantry");
    CHECK(first("wait arc ok") == "cut/thc");
    CHECK(first("dynamic laser power") == "laser/power");
    CHECK(manual::search(m, "").empty());
    CHECK(manual::search(m, "xyzzy").empty());
    CHECK(manual::plainText("**Bold** and `Key`") == "Bold and Key");
    CHECK(manual::plainText("In *Limits & Homing*, 2 * 3 and `a*b*c`") == "In Limits & Homing, 2 * 3 and a*b*c");
    // Every mark is closed: none is left in the text the user reads
    for (const auto& p : m.pages) {
        const auto clean = [&](const std::string& text) {
            const std::string shown = manual::plainText(text);
            const bool ok = shown.find("**") == std::string::npos && std::count(text.begin(), text.end(), '`') % 2 == 0;
            if (!ok) std::fprintf(stderr, "  %s: a mark is not closed: %s\n", p.id.c_str(), text.c_str());
            return ok;
        };
        for (const auto& c : p.callouts) CHECK(clean(c.text));
        for (const auto& b : p.blocks) CHECK(clean(b.title) && clean(b.text));
    }

    // The PNG decoder: an image of 2 x 2 pixels with known colors, then damaged copies of a real file
    const std::vector<uint8_t> tiny = {
        0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A,
        0, 0, 0, 13, 'I', 'H', 'D', 'R', 0, 0, 0, 2, 0, 0, 0, 2, 8, 2, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 25, 'I', 'D', 'A', 'T', 0x78, 0x01, 1, 14, 0, 0xF1, 0xFF,
        0, 10, 20, 30, 40, 50, 60,  // Not filtered
        2, 1, 1, 1, 1, 1, 1,        // Filter "up": one more than the row above
        0, 0, 0, 0, 0, 0, 0, 0,     // Checksums are not looked at
        0, 0, 0, 0, 'I', 'E', 'N', 'D', 0, 0, 0, 0};
    rnr::util::RgbaImage img;
    CHECK(rnr::util::decodePng(tiny.data(), tiny.size(), img));
    CHECK(img.width == 2 && img.height == 2);
    CHECK((img.pixels == std::vector<uint8_t>{10, 20, 30, 255, 40, 50, 60, 255, 11, 21, 31, 255, 41, 51, 61, 255}));

    std::ifstream ifs("resources/manual/images/motors_units.png", std::ios::binary);
    const std::vector<char> raw((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    const std::vector<uint8_t> png(raw.begin(), raw.end());
    CHECK(png.size() > 1000);
    CHECK(!rnr::util::decodePng(png.data(), png.size() / 2, img)); // Cut off
    CHECK(!rnr::util::decodePng(nullptr, 0, img));
    for (size_t i = 0; i < 300 && png.size() > 1000; ++i) { // Damaged anywhere: may fail or give wrong colors, never crash
        auto bad = png;
        bad[8 + (i * 7919) % (bad.size() - 8)] ^= static_cast<uint8_t>(1U << (i % 8));
        rnr::util::RgbaImage out;
        if (rnr::util::decodePng(bad.data(), bad.size(), out)) {
            CHECK(out.pixels.size() == static_cast<size_t>(out.width) * static_cast<size_t>(out.height) * 4);
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    rnr::core::RnRController::setHardwareAccessEnabled(false);
    std::cout << "BreakoutCNC regression tests (code review findings)\n";

    if (argc > 1 && std::string(argv[1]) == "plasma") { // Only these, while working on them
        testFloatingHeadTouchOff();
        testPlasmaRestartFiresAtThePiercePoint();
        testTouchOffBeforeEachPierce();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " plasma checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "probe") { // Only these, while working on them
        const std::string part = argc > 2 ? argv[2] : "";
        if (part.empty() || part == "contact") testReadoutAfterAProbeContact();
        if (part.empty() || part == "miss") testProbeWithoutAContact();
        if (part.empty() || part == "corner") testOutsideCorners();
        if (part.empty() || part == "center") testCentersFromOutside();
        if (part.empty() || part == "scripts") testProbingScripts();
        if (part.empty() || part == "laser") { testRedDotZero(); keepingUp(testLaserAirPreflow); }
        if (part.empty() || part == "air") testLaserAirPostflowRnr();
        if (part.empty() || part == "airstop") testLaserAirPostflowStops();
        if (part.empty() || part == "beam") testLaserStartsWithoutABurn();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " probe and laser checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "script") { // Only these, while working on them
        testScriptsUseOnlyTheApi();
        testA4Axis();
        testScriptArguments();
        testFloatingHeadTouchOff();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " script checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "tool") { // Only these, while working on them
        testTypedToolChange();
        testStopDuringToolChange();
        testToolChangeWaitsForTheBoard();
        testToolChangeModes();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " tool change checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "start") { // Only these, while working on them
        testAxesNotNamed();
        testDrillReturnHeight();
        testProgramsReadTwice();
        testProgramInTheActiveOffset();
        testStartAfterIgnoredToolChange();
        testProgramStopAtTheEnd();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " program start checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "stop") { // Only these, while working on them
        testHoldKeepsToThePlannedSpeed();
        testHoldWhileTheSpindleSpinsUp();
        testHoldNearACorner();
        keepingUp(testStopKeepsThePosition);
        std::cout << (g_checks - g_failures) << " of " << g_checks << " stop checks passed\n";
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "manual") { // Only the user manual, after a change to its files
        testUserManual();
        std::cout << (g_checks - g_failures) << " of " << g_checks << " manual checks passed\n";
        return g_failures ? 1 : 0;
    }

    size_t part = 1, parts = 1; // --part N/M: every M-th test, to run the suite in several processes at once
    if (argc > 2 && std::string(argv[1]) == "--part") {
        if (std::sscanf(argv[2], "%zu/%zu", &part, &parts) != 2 || part < 1 || part > parts) {
            std::cout << "Usage: regression_tests [--part N/M | plasma | probe [contact|miss|corner|center|scripts|laser|air|airstop|beam] | script | tool | start | stop | manual]\n";
            return 2;
        }
    }
    const std::function<void()> tests[] = {
        testA1LaserS0,
        testA3HomeScript,
        testScriptsUseOnlyTheApi,
        testA4Axis,
        testScriptArguments,
        testA12A13Sandbox,
        testA6FeedOverrideSteps,
        testA9RestState,
        testA10MdiRollback,
        testTypedToolChange,
        testToolChangeModes,
        testAxesNotNamed,
        testDrillReturnHeight,
        testProgramsReadTwice,
        testProgramInTheActiveOffset,
        testStartAfterIgnoredToolChange,
        testProgramStopAtTheEnd,
        testHoldKeepsToThePlannedSpeed,
        testHoldWhileTheSpindleSpinsUp,
        testHoldNearACorner,
        [] { keepingUp(testStopKeepsThePosition); },
        testA15AsyncConnect,
        testA17EmptyProgram,
        testA5Utf8Paths,
        testA11ModalArc,
        testP2SharedProgram,
        testP2MachineTargetTable,
        testM5SettingsRoundTrip,
        testRnrCountersAreNotMachinePositions,
        testFloatingHeadTouchOff,
        testPlasmaRestartFiresAtThePiercePoint,
        testTouchOffBeforeEachPierce,
        testReadoutAfterAProbeContact,
        testProbeWithoutAContact,
        testOutsideCorners,
        testCentersFromOutside,
        testProbingScripts,
        testRedDotZero,
        [] { keepingUp(testLaserAirPreflow); },
        testLaserAirPostflowRnr,
        testLaserAirPostflowStops,
        testLaserStartsWithoutABurn,
        testKeyboardJog,
        testMdiHistory,
        testSettingsSearchMatching,
        testSlavedAxis,
        testSlavedAxisHoming,
        testJogSpeedChange,
        testGantrySquaring,
        testEndStopCheck,
        testStepsCalibration,
        testUserManual,
        testStopDuringToolChange,
        testDamagedNumbers,
        testToolChangeWaitsForTheBoard,
    };
    for (size_t i = part - 1; i < std::size(tests); i += parts) tests[i]();

    std::cout << "\n" << (g_checks - g_failures) << " of " << g_checks << " checks passed\n";
    if (g_failures) {
        std::cout << "REGRESSION TESTS FAILED\n";
        return 1;
    }
    std::cout << "ALL REGRESSION TESTS PASSED\n";
    return 0;
}
