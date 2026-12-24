// Board tests: GRBL-family protocol parsing, the G-code emitter, and the machine core driving the FakeGrbl
// emulator through the firmware-planned motion path (GRBL 1.1, grblHAL, FluidNC). No hardware is touched.
#include "core/board/board_registry.h"
#include "core/board/grbl/firmware_profile.h"
#include "core/board/grbl/grbl_codes.h"
#include "core/board/grbl/grbl_messages.h"
#include "core/board/grbl/grbl_settings.h"
#include "core/config/settings_manager.h"
#include "core/controller/machine_controller.h"
#include "core/motion/gcode_emitter.h"
#include "core/transport/byte_stream.h"
#include "core/board/grbl/fake_grbl.h"
#include "ui_common/steps_calibration.h"
#include "host_watch.h"
#include "virtual_workpiece.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <thread>

using namespace rnr;
using test::FakeGrbl;
using test::ProbingCase;
using test::kProbingRoutines;
using test::makeProbingCase;
using test::runProbingCase;

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        ++g_checks;                                                                  \
        if (!(cond)) {                                                               \
            ++g_failures;                                                            \
            std::printf("  FAILED: %s (line %d)\n", #cond, __LINE__);                \
        }                                                                            \
    } while (0)

// For checks that only hold on a computer that keeps up with the emulated board (host_watch.h)
template <typename Body>
void keepingUp(const Body& body) { whileHostKeepsUp(g_checks, g_failures, body); }

bool near(double a, double b, double tol = 0.01) { return std::abs(a - b) <= tol; }

bool waitFor(const std::function<bool()>& pred, int timeout_ms) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < until) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}

// A machine core connected to a FakeGrbl of the given flavour
void ms(int n) { std::this_thread::sleep_for(std::chrono::milliseconds(n)); }
struct Rig {
    std::shared_ptr<FakeGrbl> g;
    std::unique_ptr<core::MachineController> c;

    Rig(FakeGrbl::Flavour f, const std::string& board_id, const std::function<void(FakeGrbl&)>& setup = {}) {
        g = std::make_shared<FakeGrbl>(f);
        if (setup) setup(*g);
        auto fake = g;
        transport::registerStreamFactory("fake", [fake] { return std::make_unique<test::FakeGrblStream>(fake); });
        c = std::make_unique<core::MachineController>(nullptr, false);
        auto cfg = c->getConfig();
        cfg.is_mill = true;
        cfg.require_homing = false;
        cfg.scripting.m6_script_enabled = false;
        cfg.board_id = board_id;
        auto& p = cfg.board_profiles[board_id];
        p.set("transport", "fake");
        p.set("address", "fake0");
        p.setInt("connect_wait_ms", 200);
        // The end stop check was made on this machine (testEndStopCheck tests the check itself)
        p.set("switches_checked", f == FakeGrbl::Flavour::FluidNC ? "XYZA;5:x=gpio.5:low:pu" : "XYZA;5:0");
        c->applyConfig(cfg);
        c->connect();
    }
    ~Rig() {
        c.reset();
        transport::unregisterStreamFactory("fake");
    }
    core::TelemetrySnapshot t() const { return c->getTelemetry(); }
    bool connected(int ms = 5000) {
        return waitFor([&] { return !t().firmware_version.empty(); }, ms);
    }
    bool ready() {
        if (!connected()) return false;
        c->resetFromEStop();
        return waitFor([&] {
            const auto x = t();
            return x.state == core::ControllerState::Idle && !x.board_busy && g->currentState() == "Idle";
        }, 4000);
    }
    bool idle(int ms = 8000) {
        const bool ok = waitFor([&] {
            const auto x = t();
            return x.state == core::ControllerState::Idle && !x.board_busy;
        }, ms);
        if (!ok) describe();
        return ok;
    }
    // Where a machine stands that did not come to rest: the end of the board log says why
    void describe() const {
        const auto x = t();
        std::printf("    state %d, board busy %d, line %zu, message \"%s\", board %s at X%.3f Y%.3f Z%.3f\n", static_cast<int>(x.state),
                    static_cast<int>(x.board_busy), x.active_gcode_line_index, x.active_fault_message.c_str(), g->currentState().c_str(),
                    g->position()[0], g->position()[1], g->position()[2]);
        const auto log = c->getBoardLog(0);
        for (size_t i = log.size() > 25 ? log.size() - 25 : 0; i < log.size(); ++i) {
            std::printf("    %8.3f %d %s\n", log[i].time_s, static_cast<int>(log[i].dir), log[i].text.c_str());
        }
    }
};

void testMessages() {
    std::printf("[Test 1] GRBL message parsing...\n");
    using namespace board::grbl;
    auto m = parseLine("<Run|MPos:1.000,-2.500,3.250|Bf:12,96|FS:800,12000|Ov:110,100,90|A:SF|Pn:XP|Ln:214>");
    CHECK(m.kind == MessageKind::Status);
    CHECK(m.status.state == "Run");
    CHECK(m.status.has_mpos && near(m.status.mpos[1], -2.5));
    CHECK(m.status.has_feed && near(m.status.feed, 800) && near(m.status.spindle, 12000));
    CHECK(m.status.has_ov && m.status.ov_feed == 110 && m.status.ov_spindle == 90);
    CHECK(m.status.pins == "XP" && m.status.accessories == "SF");
    CHECK(m.status.has_line && m.status.line == 214);
    m = parseLine("<Hold:0|WPos:0,0,0|WCO:10,20,30>");
    CHECK(m.status.state == "Hold" && m.status.substate == 0 && m.status.has_wco && near(m.status.wco[2], 30));
    m = parseLine("[PRB:1.000,2.000,-3.500:1]");
    CHECK(m.kind == MessageKind::Probe && m.flag && near(m.position[2], -3.5));
    m = parseLine("$110=3000.000");
    CHECK(m.kind == MessageKind::Setting && m.name == "110" && m.text == "3000.000");
    m = parseLine("error:33");
    CHECK(m.kind == MessageKind::Nack && m.code == 33);
    m = parseLine("ALARM:1");
    CHECK(m.kind == MessageKind::Alarm && m.code == 1);
    m = parseLine("Grbl 1.1h ['$' for help]");
    CHECK(m.kind == MessageKind::Welcome);
    m = parseLine("[G54:5.000,6.000,7.000]");
    CHECK(m.kind == MessageKind::Parameter && m.name == "G54" && near(m.position[1], 6.0));
    m = parseLine("[SETTING:100|10|X-axis travel resolution|step/mm|6|###0.000|||0|0]");
    CHECK(m.kind == MessageKind::Enumeration && m.name == "SETTING");
    EnumeratedSetting es;
    CHECK(parseEnumeratedSetting(m.text, es) && es.id == "100" && es.name == "X-axis travel resolution");

    FirmwareProfile p = defaultProfile(Flavour::Grbl11);
    applyBuildInfo(p, "OPT", "VNMHZ,15,128");
    CHECK(p.reports_line_numbers && p.has_mist && p.home_single_axis && p.origin_at_home && p.rx_buffer_bytes == 128);
    FirmwareProfile h = defaultProfile(Flavour::GenericGrbl);
    applyBuildInfo(h, "OPT", "VNMHSL,35,1024,4,0");
    applyBuildInfo(h, "NEWOPT", "ENUMS,RT+,HOME");
    CHECK(h.flavour == Flavour::GrblHal && h.rx_buffer_bytes == 1024 && h.planner_blocks == 35 && h.axis_count == 4);
    CHECK(h.settings_enumeration && h.top_bit_realtime);
    // grblHAL plasma plugin: the THC status field, the plugin report and the plasma mode setting
    m = parseLine("<Run|MPos:1.000,2.000,-3.000|FS:600,0|THC:118.5,ATER>");
    CHECK(m.kind == MessageKind::Status && m.status.has_thc && near(m.status.thc_voltage, 118.5));
    CHECK(m.status.thc_flags == "ATER");
    m = parseLine("<Idle|MPos:0.000,0.000,0.000|FS:0,0|THC:0.0>");
    CHECK(m.status.has_thc && m.status.thc_flags.empty());
    applyBuildInfo(h, "PLUGIN", "PLASMA (Up/down) v0.27");
    CHECK(h.plasma_plugin && h.board_thc && h.plasma_mode == "Up/down");
    CHECK(firmwareCapabilities(Flavour::GrblHal, &h).board_thc);
    CHECK(!firmwareCapabilities(Flavour::Grbl11, &h).board_thc);
    applyNumberedSetting(h, 350, 0);
    CHECK(!h.board_thc && h.plasma_mode == "Off");
    applyNumberedSetting(h, 350, 1);
    CHECK(h.board_thc && h.plasma_mode == "Voltage");
    // The boards' own alarm / error texts
    int code = 0;
    std::string text;
    CHECK(parseEnumeratedCode("10||EStop asserted. Clear and reset", code, text) && code == 10 &&
          text == "EStop asserted. Clear and reset");
    CHECK(parseEnumeratedCode("14|Spindle|Spindle at speed timeout", code, text) && text == "Spindle at speed timeout");
    CHECK(!parseEnumeratedCode("x||y", code, text));
    CHECK(parseCodeListLine("[MSG:10: Spindle Control]", code, text) && code == 10 && text == "Spindle Control");
    CHECK(parseCodeListLine("[MSG:INFO: 61: SD card failed to open file]", code, text) && code == 61);
    CHECK(parseCodeListLine("1: Hard Limit", code, text) && code == 1 && text == "Hard Limit");
    CHECK(!parseCodeListLine("[MSG:Active alarm: none]", code, text));
    CHECK(detectFromWelcome("Grbl 3.7 [FluidNC v3.7.8 (wifi) '$' for help]") == Flavour::FluidNC);

    auto yaml = parseFluidNcConfig({"name: test", "axes:", "  x:", "    steps_per_mm: 80.000", "    homing:",
                                    "      cycle: 2", "  y:", "    steps_per_mm: 81"});
    CHECK(yaml.size() == 4);
    CHECK(yaml.size() >= 3 && yaml[1].id == "/axes/x/steps_per_mm" && yaml[1].value == "80.000");
    CHECK(yaml.size() >= 3 && yaml[2].id == "/axes/x/homing/cycle");
    // FluidNC 4.1.1, as a real board sends it
    yaml = parseFluidNcConfig({"meta: ", "axes: ", "  shared_stepper_disable_pin: 'gpio.8:low'", "  X: ", "    steps_per_mm: 250.000000",
                               "    motor0: ", "      limit_pos_pin: 'gpio.5:low:pu'", "PWM: ", "  speed_map: 0=0.00% 1000=100.00%"});
    CHECK(yaml.size() == 4 && yaml[1].id == "/axes/x/steps_per_mm" && yaml[2].id == "/axes/x/motor0/limit_pos_pin" &&
          yaml[2].value == "gpio.5:low:pu" && yaml[3].id == "/PWM/speed_map");
    std::printf("  -> done\n");
}

void testEmitter() {
    std::printf("[Test 2] G-code emitter...\n");
    using core::motion::GcodeEmitter;
    CHECK(GcodeEmitter::num(-0.0004, 3) == "0");
    CHECK(GcodeEmitter::num(1.5000, 3) == "1.5");
    CHECK(GcodeEmitter::num(-12.34567, 3) == "-12.346");
    CHECK(GcodeEmitter::num(100.0, 3) == "100");
    GcodeEmitter e;
    std::vector<std::string> out;
    e.rapid({10, 20, 5, 0}, out);
    e.rapid({10, 30, 5, 0}, out);
    e.linear({10, 30, -1, 0}, 200, out);
    e.linear({20, 30, -1, 0}, 200, out);
    CHECK(out.size() == 4);
    CHECK(out.size() == 4 && out[0] == "G0X10Y20Z5");
    CHECK(out.size() == 4 && out[1] == "Y30");
    CHECK(out.size() == 4 && out[2] == "G1Z-1F200");
    CHECK(out.size() == 4 && out[3] == "X20");
    out.clear();
    e.arc(true, 18, {30, 30, -1, 0}, {5, 0, 0}, 300, out);
    CHECK(out.size() == 3 && out[0] == "G18" && out[2] == "G17");
    CHECK(out.size() == 3 && out[1].rfind("G2X30Y30Z-1I5K0F300", 0) == 0);
    out.clear();
    e.outputs(true, false, 12000, false, true, false, out);
    CHECK(out.size() == 3 && out[0] == "M3S12000" && out[1] == "M9" && out[2] == "M8");
    out.clear();
    e.outputs(true, false, 12000, false, true, false, out);
    CHECK(out.empty());
    e.outputs(false, false, -1, false, false, false, out);
    CHECK(out.size() == 2 && out[0] == "M5" && out[1] == "M9");
    CHECK(GcodeEmitter::jogLine({0.5, 0, -0.25, 0}, 600, 3) == "$J=G91G21X0.5Z-0.25F600");
    {
        // M7 / M8 / M9 are one modal group in GRBL: never two on a line
        GcodeEmitter m;
        core::motion::GcodeDialect d;
        d.mist = true;
        m.setDialect(d);
        std::vector<std::string> o;
        m.outputs(false, false, -1, false, true, true, o);
        CHECK(o.size() == 4 && o[0] == "M5" && o[1] == "M9" && o[2] == "M8" && o[3] == "M7");
        o.clear();
        m.outputs(false, false, -1, false, false, true, o);
        CHECK(o.size() == 2 && o[0] == "M9" && o[1] == "M7");
        // A line too long with its line number is sent without it
        GcodeEmitter n;
        core::motion::GcodeDialect dn;
        dn.line_numbers = true;
        dn.max_line_chars = 24;
        n.setDialect(dn);
        o.clear();
        n.linear({1234.567, -1234.567, -12.5, 0}, 1500, o);
        CHECK(o.size() == 1 && o[0].rfind("G1X1234.567", 0) == 0);
        o.clear();
        n.rapid({0, 0, 5, 0}, o);
        CHECK(o.size() == 1 && o[0][0] == 'N');
    }
    std::printf("  -> done\n");
}

void testConnect(FakeGrbl::Flavour f, const char* id, const char* name) {
    std::printf("[Test 3] Connect and identify %s...\n", name);
    Rig r(f, id);
    CHECK(r.connected());
    const auto t = r.t();
    CHECK(t.board_firmware_planned);
    CHECK(t.state == core::ControllerState::EStop);
    const auto caps = r.c->getBoardCapabilities();
    CHECK(caps.family == board::Family::FirmwarePlanned);
    CHECK(caps.homing == board::HomingKind::BoardCycle);
    CHECK(!caps.app_owns_motor_tuning);
    CHECK(caps.feed_override_max_pct == 200.0f);
    CHECK(r.ready());
    if (f == FakeGrbl::Flavour::GrblHal) {
        const auto st = r.c->getFirmwareSettings();
        bool enum_name = false;
        for (const auto& it : st.items) {
            if (it.id == "100" && it.name == "X-axis travel resolution") enum_name = true;
        }
        CHECK(enum_name);
        CHECK(caps.settings_model == board::SettingsModel::Enumerated);
        CHECK(caps.aux_outputs == 4);
    }
    std::printf("  -> %s: %s\n", name, t.firmware_version.c_str());
}

void testManualControl() {
    std::printf("[Test 4] MDI moves, work offsets, step jog, continuous jog...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
    CHECK(r.ready());
    if (!r.c->executeMdiCommand("G0 X10 Y5 Z-1")) {
        ++g_failures;
        std::printf("  MDI rejected: %s | state %d\n", r.t().active_fault_message.c_str(), static_cast<int>(r.t().state));
        for (const auto& e : r.c->getBoardLog(0)) std::printf("    %d %s\n", static_cast<int>(e.dir), e.text.c_str());
    }
    CHECK(r.idle());
    auto p = r.g->position();
    CHECK(near(p[0], 10) && near(p[1], 5) && near(p[2], -1));
    CHECK(near(r.t().machine_pos_mm[0], 10));
    // Work offsets stay in the app: the board gets machine coordinates (G53)
    r.c->setWorkspaceOffset(0, {5.0, 5.0, 0.0, 0.0});
    CHECK(r.c->executeMdiCommand("G0 X0 Y0"));
    CHECK(r.idle());
    p = r.g->position();
    CHECK(near(p[0], 5) && near(p[1], 5));
    CHECK(r.g->sawLineContaining("G53"));
    CHECK(!r.g->sawLineContaining("G10"));
    // A move right after an output command waits for it instead of being refused (m6.lua does exactly this)
    // Coolant by hand (Flood output): one coolant word per line, which the board accepts
    r.c->setAuxOutput(3, true);
    CHECK(waitFor([&] { return r.g->flood; }, 3000));
    r.c->setAuxOutput(3, false);
    CHECK(waitFor([&] { return !r.g->flood; }, 3000));
    CHECK(r.t().active_fault_message.find("rejected") == std::string::npos);
    CHECK(r.idle());
    CHECK(r.c->executeMdiCommand("M8"));
    CHECK(r.c->executeMdiCommand("G0 X6"));
    CHECK(r.idle());
    CHECK(near(r.g->position()[0], 11) && r.g->flood);
    CHECK(r.c->executeMdiCommand("M9"));
    CHECK(r.idle());
    // Step jog
    r.c->jogStep(core::Axis::X, 2.0, 600.0);
    CHECK(r.idle());
    CHECK(near(r.g->position()[0], 13));
    // Continuous jog (dead-man refreshed every 100 ms)
    const double x0 = r.g->position()[0];
    for (int i = 0; i < 6; ++i) {
        r.c->jogStartContinuous(core::Axis::X, true, 0.2);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    r.c->jogStopAxis(core::Axis::X);
    CHECK(r.idle(4000));
    const double x1 = r.g->position()[0];
    CHECK(x1 > x0 + 1.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(near(r.g->position()[0], x1, 0.001)); // Stopped and stays
    CHECK(!r.g->overflowed);
    std::printf("  -> done (jogged %.2f mm)\n", x1 - x0);
}

void testHomingAndProbing() {
    std::printf("[Test 5] Homing, probe hit and miss...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
    CHECK(r.ready());
    CHECK(r.c->executeMdiCommand("G0 X12 Y7 Z-2"));
    CHECK(r.idle());
    r.c->homeAllAxes();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Homing; }, 1000));
    CHECK(r.idle(8000));
    auto t = r.t();
    CHECK(t.axis_homed[0] && t.axis_homed[1] && t.axis_homed[2]);
    CHECK(near(r.g->position()[0], 0) && near(t.machine_pos_mm[0], 0));

    r.g->probe_contact_z = -3.0;
    r.c->probeRaw(core::Axis::Z, -10.0, 300.0);
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Probing; }, 1000));
    CHECK(r.idle());
    t = r.t();
    CHECK(t.last_probe_hit);
    CHECK(near(t.last_probed_work_pos_mm[2], -3.0, 0.02));
    CHECK(r.g->sawLineContaining("G38.3"));

    CHECK(r.c->executeMdiCommand("G0 Z0"));
    CHECK(r.idle());
    // Plasma floating head: the switch trips 2.5 mm after the tip has touched the sheet
    const double work_z0 = r.t().work_offset_mm[2];
    auto cfg = r.c->getConfig();
    cfg.probe.floating_head_travel_mm = 2.5;
    r.c->applyConfig(cfg);
    CHECK(r.idle());
    r.c->probeAxis(core::Axis::Z, -10.0, 300.0);
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Probing; }, 1000));
    CHECK(waitFor([&] { return near(r.t().work_pos_mm[2], 3.8, 0.02); }, 5000));
    CHECK(r.idle());
    CHECK(near(r.g->position()[2], -3.0 + 2.5 + 3.8, 0.02));
    r.c->setWorkPosition(core::Axis::Z, r.t().machine_pos_mm[2] - work_z0);
    CHECK(r.c->executeMdiCommand("G0 Z0"));
    CHECK(r.idle());
    r.g->probe_contact_z = NAN;
    r.c->probeRaw(core::Axis::Z, -2.0, 300.0);
    CHECK(r.idle());
    CHECK(!r.t().last_probe_hit);
    std::printf("  -> done\n");
}

// Homing is locked until the limit switch of every axis was pressed once and seen to work
void testEndStopCheck() {
    std::printf("[Test 5b] End stop check unlocks homing...\n");
    using core::SwitchCheckPhase;
    for (const bool hard_limits : {false, true}) {
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [&](FakeGrbl& g) { g.hard_limits = hard_limits; });
        CHECK(r.ready());
        CHECK(waitFor([&] { return !r.t().homing_locked; }, 3000));
        // Another limit polarity than the one it was checked with: locked
        r.g->setSetting(5, "1");
        r.c->requestFirmwareSettings();
        CHECK(waitFor([&] { return r.t().homing_locked; }, 3000));
        r.g->setSetting(5, "0");
        r.c->requestFirmwareSettings();
        CHECK(waitFor([&] { return !r.t().homing_locked && !r.t().board_busy; }, 3000));

        CHECK(r.c->startSwitchCheck(true));
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 1000));
        CHECK(waitFor([&] { return r.c->getSwitchCheck().phase == SwitchCheckPhase::WaitPressed; }, 3000));
        CHECK(r.c->getSwitchCheck().items.size() == 3);
        CHECK(!r.c->getSwitchCheck().homing_blocked.empty());
        r.g->pressLimits("Y"); // The wrong one
        CHECK(waitFor([&] { return r.c->getSwitchCheck().notice.find("Y input reacted, not X") != std::string::npos; }, 4000));
        r.g->pressLimits("");
        for (size_t i = 0; i < 3; ++i) {
            CHECK(waitFor([&] { const auto s = r.c->getSwitchCheck(); return s.current == i && s.phase == SwitchCheckPhase::WaitPressed; }, 4000));
            r.g->noiseOnLimits(std::string(1, "XYZ"[i])); // In one report only: not a press, although the next one comes 0.1 s later
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            CHECK(r.g->noiseReported() && r.c->getSwitchCheck().phase == SwitchCheckPhase::WaitPressed);
            r.g->pressLimits(std::string(1, "XYZ"[i]));
            CHECK(waitFor([&] { return r.c->getSwitchCheck().phase == SwitchCheckPhase::WaitFreed; }, 4000));
            CHECK(!r.c->getSwitchCheck().items[i].checked);
            r.g->pressLimits("");
            CHECK(waitFor([&] { return r.c->getSwitchCheck().items[i].checked; }, 4000));
        }
        CHECK(waitFor([&] { return !r.t().homing_locked; }, 1000));
        CHECK(!r.c->getSwitchCheck().active && r.c->getSwitchCheck().homing_blocked.empty());
        if (hard_limits) continue;
        r.c->resetFromEStop();
        CHECK(r.idle());
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Homing; }, 1000));
        CHECK(r.idle(8000));
    }
    // Not checked: refused from the button and from the board console, nothing is sent
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
    CHECK(r.ready());
    auto cfg = r.c->getConfig();
    cfg.board_profiles[board::kGrblHalBoardId].set("switches_checked", "XY;5:0"); // Z is missing
    r.c->applyConfig(cfg);
    r.c->homeAllAxes();
    CHECK(r.t().state == core::ControllerState::Idle);
    CHECK(r.t().active_fault_message.find("Homing is locked") != std::string::npos);
    CHECK(r.t().active_fault_message.find("Open: Z") != std::string::npos);
    CHECK(!r.c->sendBoardConsoleLine("$h"));
    CHECK(!r.c->sendBoardConsoleLine(" $HX"));
    CHECK(r.c->sendBoardConsoleLine("$G"));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(!r.g->sawLineContaining("$H"));
    std::printf("  -> done\n");
}

// Hole centre probing (a repositioning move between the probes) and a cancelled surface probe on a firmware board
void testProbingSequences() {
    std::printf("[Test 5b] Hole centre probing and a cancelled surface probe...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) {
        g.probe_hole_x = 40.0;
        g.probe_hole_y = 30.0;
        g.probe_hole_radius = 10.0;
    });
    CHECK(r.ready());
    auto cfg = r.c->getConfig();
    cfg.probe.tool_diameter_mm = 0.0;
    r.c->applyConfig(cfg);
    CHECK(r.c->executeMdiCommand("G0 X42 Y28 Z0"));
    CHECK(r.idle());
    // Walls at X 30.202 / 49.798 from Y28, then Y 20 / 40 from X40: the centre is machine X40 Y30
    r.c->probeHoleCenterXY(24.0);
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Probing; }, 1000));
    CHECK(r.idle(20000));
    auto t = r.t();
    if (!(near(t.machine_pos_mm[0], 40.0, 0.05) && near(t.machine_pos_mm[1], 30.0, 0.05))) {
        std::printf("  hole centre: machine X%.3f Y%.3f, message: %s\n", t.machine_pos_mm[0], t.machine_pos_mm[1],
                    t.active_fault_message.c_str());
        for (const auto& e : r.c->getBoardLog(0)) {
            if (e.text.find("G38") != std::string::npos || e.text.find("G53") != std::string::npos ||
                e.text.find("PRB") != std::string::npos)
                std::printf("    %d %s\n", static_cast<int>(e.dir), e.text.c_str());
        }
    }
    CHECK(near(t.machine_pos_mm[0], 40.0, 0.05) && near(t.machine_pos_mm[1], 30.0, 0.05));
    CHECK(near(t.work_pos_mm[0], 0.0, 0.05) && near(t.work_pos_mm[1], 0.0, 0.05));

    // Surface probing with no surface to find (slow, deep probe move), cancelled while the board probes
    r.g->probe_hole_radius = NAN;
    cfg = r.c->getConfig();
    cfg.probe.fast_feed_mm_min = 20.0;
    cfg.probe.surface_max_depth_below_zero_mm = 200.0;
    r.c->applyConfig(cfg);
    r.c->startSurfaceProbing(-5.0, 5.0, -5.0, 5.0, 2, 2);
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Probing && r.g->currentState() == "Run"; }, 8000));
    r.c->cancelSurfaceProbing();
    CHECK(waitFor([&] { return !r.t().surface_probing_active; }, 8000));
    CHECK(waitFor([&] { return r.g->currentState() == "Idle"; }, 5000)); // Before the fix: kept probing (~30 s)
    const double z_stopped = r.g->position()[2];
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(near(r.g->position()[2], z_stopped));
    CHECK(r.idle(5000));
    std::printf("  -> done\n");
}

// All probing scripts on a virtual workpiece, the same as on the RNR board (regression tests)
void testProbingScripts(FakeGrbl::Flavour flavour, const char* board_id, const char* name) {
    std::printf("[Test 5c] All probing scripts on %s...\n", name);
    for (int i = 0; i < kProbingRoutines + 3; ++i) {
        const bool narrow = i >= kProbingRoutines;
        const int  routine = narrow ? std::array{16, 20, 21}[static_cast<size_t>(i - kProbingRoutines)] : i;
        if (!narrow && i % 3 != static_cast<int>(flavour) % 3) continue; // Every routine on one of the boards
        ProbingCase pc;
        Rig r(flavour, board_id, [&pc, flavour](FakeGrbl& g) {
            g.time_scale = 10.0;
            if (flavour == FakeGrbl::Flavour::GrblHal) g.rx_size = 1024;
            g.solid = [&pc](const std::array<double, 4>& p) { return pc.part.touches(p[0], p[1], p[2]); };
        });
        CHECK(r.ready());
        auto cfg = r.c->getConfig();
        makeProbingCase(pc, routine, narrow, 1 + static_cast<uint32_t>(flavour), cfg);
        r.c->applyConfig(cfg);
        const std::string why = runProbingCase(pc, {*r.c, [&](size_t a) { return r.g->position()[a]; }, [&] { return r.g->crashes.load(); },
                                                    [&](int limit) {
                                                        ms(40);
                                                        return waitFor([&] { return r.t().state == core::ControllerState::Idle && !r.c->isScriptRunning() &&
                                                                                    r.g->currentState() == "Idle"; }, limit);
                                                    }});
        CHECK(why.empty());
        if (!why.empty()) std::printf("%s", why.c_str());
    }
    std::printf("  -> done\n");
}

void testHeightMap(FakeGrbl::Flavour flavour, const char* board_id) {
    std::printf("[Test 5d] Height map of an uneven surface, then a program that follows it...\n");
    test::UnevenSurface s;
    Rig r(flavour, board_id, [&s](FakeGrbl& g) {
        g.time_scale = 5.0;
        g.solid = [&s](const std::array<double, 4>& p) { return s.touches(p[0], p[1], p[2]); };
    });
    CHECK(r.ready());
    auto cfg = r.c->getConfig();
    test::surfaceSettings(cfg);
    r.c->applyConfig(cfg);
    const std::string why = test::runHeightMapCase(s, {*r.c, [&](size_t a) { return r.g->position()[a]; }, [&] { return r.g->crashes.load(); },
                                                       [&](int limit) {
                                                           std::this_thread::sleep_for(std::chrono::milliseconds(40));
                                                           return waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle"; }, limit);
                                                       }});
    CHECK(why.empty());
    std::printf("%s  -> done\n", why.c_str());
}

const char* kJob =
    "G21 G90\n"
    "G0 X0 Y0 Z5\n"
    "M3 S1000\n"
    "M8\n"
    "G1 Z-1 F600\n"
    "G1 X10 F900\n"
    "G2 X20 Y0 I5 J0\n"
    "G1 Y5\n"
    "M6 T2\n"
    "G0 Z5\n"
    "G0 X0 Y0\n"
    "M30\n";

void testJob() {
    std::printf("[Test 6] Job with an arc, spindle, coolant and a tool change...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
    CHECK(r.ready());
    CHECK(r.c->loadGCodeString(kJob));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold; }, 15000));
    CHECK(r.g->sawLineContaining("M3S1000"));
    CHECK(r.g->sawLineContaining("M8"));
    CHECK(r.g->sawLineContaining("G2X20Y0"));
    CHECK(r.g->sawLineContaining("G4P0"));
    CHECK(!r.g->sawLineContaining("M6"));
    CHECK(r.t().pending_tool_number == 2);
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold && !r.t().board_busy; }, 8000));
    CHECK(near(r.g->position()[2], 25.0)); // Retracted to the tool change height
    r.c->startJob(); // Tool installed: continue
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle"; }, 15000));
    auto p = r.g->position();
    CHECK(near(p[0], 0) && near(p[1], 0) && near(p[2], 5));
    CHECK(r.g->sawLineContaining("M5M9"));
    CHECK(r.t().current_tool_number == 2);
    CHECK(!r.g->overflowed);
    CHECK(r.t().active_segment_index == r.c->getProgram()->segments.size());
    std::printf("  -> done (max receive buffer use %zu bytes)\n", r.g->max_rx_used);
}

// T2 M6 typed in the MDI field: the same tool change as in a program (spindle off, retract, wait for the tool), but the
// program neither starts nor moves from its line. Before, the board was sent nothing and nothing was said.
void testTypedToolChange(FakeGrbl::Flavour flavour, const char* board_id, const char* name) {
    std::printf("[Test 6c] Typed tool change on %s...\n", name);
    for (const bool script : {false, true}) {
        Rig r(flavour, board_id);
        CHECK(r.ready());
        auto cfg = r.c->getConfig();
        cfg.scripting.m6_script_enabled = script;
        r.c->applyConfig(cfg);
        CHECK(r.idle());
        CHECK(r.c->loadGCodeString(kJob));
        r.c->setNextGCodeLine(5);
        const auto before = r.t();
        CHECK(before.active_gcode_line_index == 5);
        CHECK(r.c->executeMdiCommand("M3 S1000"));
        CHECK(waitFor([&] { return r.g->sawLineContaining("M3S1000") && !r.t().board_busy; }, 3000));

        CHECK(r.c->executeMdiCommand("T2 M6"));
        const bool waits = waitFor([&] {
            const auto t = r.t();
            return t.state == core::ControllerState::ToolChangeHold && !t.board_busy && near(r.g->position()[2], 25.0) &&
                   (!script || t.has_script_prompt);
        }, 8000);
        CHECK(waits);
        if (!waits) {
            r.describe();
            continue;
        }
        CHECK(r.t().pending_tool_number == 2 && r.t().pending_tool_typed);
        CHECK(!r.t().torch_or_spindle_on);
        CHECK(r.g->sawLineContaining("M5"));
        CHECK(!r.g->sawLineContaining("M6"));
        CHECK(!r.c->executeMdiCommand("T3 M6")); // One is waiting
        CHECK(r.t().pending_tool_number == 2);

        if (script) r.c->submitScriptPromptResponse("T2 already probed");
        else r.c->startJob(); // The button in the bar: the tool is in
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && !r.c->isScriptRunning(); }, 5000));
        CHECK(!waitFor([&] { return r.t().state != core::ControllerState::Idle || r.g->currentState() != "Idle"; }, 400)); // Nothing starts
        const auto after = r.t();
        CHECK(after.current_tool_number == 2 && after.pending_tool_number == 0);
        CHECK(after.active_gcode_line_index == before.active_gcode_line_index);
        CHECK(after.active_segment_index == before.active_segment_index);
        CHECK(near(r.g->position()[0], 0) && near(r.g->position()[1], 0) && near(r.g->position()[2], 25.0));
        if (flavour != FakeGrbl::Flavour::Grbl11) continue;

        // The next Cycle Start is an ordinary one: the program runs from its line, up to its own tool change
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold && (!script || r.t().has_script_prompt); }, 15000));
        CHECK(!r.t().pending_tool_typed);
        CHECK(waitFor([&] { return !r.t().board_busy; }, 5000));
        if (script) r.c->submitScriptPromptResponse("T2 already probed");
        else r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle"; }, 15000));
        CHECK(near(r.g->position()[0], 0) && near(r.g->position()[1], 0) && near(r.g->position()[2], 5));
        CHECK(r.t().active_segment_index == r.c->getProgram()->segments.size());
    }
    if (flavour == FakeGrbl::Flavour::Grbl11) {
        // Stopped while it waits: the old tool stays, and nothing is left waiting
        Rig r(flavour, board_id);
        CHECK(r.ready());
        CHECK(r.c->executeMdiCommand("T2 M6"));
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold && !r.t().board_busy; }, 8000));
        r.c->stopJob();
        CHECK(r.idle());
        CHECK(r.t().current_tool_number != 2 && r.t().pending_tool_number == 0);
        // Ignore M6: nothing happens, as on the RNR board
        auto cfg = r.c->getConfig();
        cfg.tool_change.mode = core::ToolChangeMode::IgnoreM6;
        r.c->applyConfig(cfg);
        CHECK(r.idle());
        CHECK(r.c->executeMdiCommand("T2 M6"));
        CHECK(!waitFor([&] { return r.t().state != core::ControllerState::Idle || r.t().pending_tool_number != 0; }, 300));
    }
    std::printf("  -> done\n");
}

// M6 Mode on a GRBL-family board: "Ignore M6" and "Auto Toolchanger" do not make the program wait for the operator
void testToolChangeModes() {
    std::printf("[Test 6d] Auto toolchanger and ignored M6 in a program...\n");
    const std::string script = (std::filesystem::temp_directory_path() / "breakout_board_test_atc.lua").string();
    { std::ofstream(script) << "cnc.gcode('G90 G1 Z12 F3000')\ncnc.wait_idle()\nreturn true\n"; }
    struct Case { core::ToolChangeMode mode; bool script; };
    for (const Case k : {Case{core::ToolChangeMode::IgnoreM6, true}, Case{core::ToolChangeMode::AutoAtc, false},
                         Case{core::ToolChangeMode::AutoAtc, true}}) {
        for (const bool typed : {false, true}) {
            Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
            CHECK(r.ready());
            auto cfg = r.c->getConfig();
            cfg.tool_change.mode = k.mode;
            cfg.tool_change.atc_dwell_seconds = 0.6;
            cfg.scripting.m6_script_enabled = k.script;
            cfg.scripting.m6_script_path = script;
            r.c->applyConfig(cfg);
            CHECK(r.idle());
            r.c->selectToolInSpindle(7);
            const bool atc = k.mode == core::ToolChangeMode::AutoAtc;
            if (typed) {
                CHECK(r.c->executeMdiCommand("M3 S1000"));
                CHECK(r.idle());
                CHECK(r.c->executeMdiCommand("T2 M6"));
            } else {
                CHECK(r.c->loadGCodeString("G21 G90\nM3 S1000\nG1 X5 F1500\nT2 M6\nM3\nG1 X10\n"));
                r.c->startJob();
            }
            bool held = false;
            const double end_x = typed ? 0.0 : 10.0;
            const bool runs_script = atc && k.script;
            const double end_z = runs_script && typed ? 12.0 : 0.0; // The program goes back to its own height
            double top_z = 0.0;
            const int tool = typed && !atc ? 7 : 2;
            ms(60);
            const bool done = waitFor([&] {
                const auto t = r.t();
                held = held || (t.state == core::ControllerState::ToolChangeHold && !runs_script);
                top_z = std::max(top_z, t.work_pos_mm[2]);
                return t.state == core::ControllerState::Idle && !r.c->isScriptRunning() && r.g->currentState() == "Idle" &&
                       near(r.g->position()[0], end_x) && near(r.g->position()[2], end_z) && t.current_tool_number == tool;
            }, 10000);
            CHECK(done);
            CHECK(!held);
            CHECK((top_z > 11.9) == runs_script);
            CHECK(!r.g->sawLineContaining("M6"));
            if (atc && !k.script) CHECK(r.g->sawLineContaining("G4P0.6"));
            if (!done || held) {
                std::printf("  mode %d, script %d, typed %d, tool %d\n", static_cast<int>(k.mode), k.script, typed, r.t().current_tool_number);
                r.describe();
            }
        }
    }
    {
        // A program without a tool change does not say which tool is in the spindle
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        r.c->selectToolInSpindle(3);
        CHECK(r.c->loadGCodeString("G21 G90\nG1 X5 F1500\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && near(r.g->position()[0], 5.0); }, 8000));
        CHECK(r.t().current_tool_number == 3);
    }
    std::error_code ec;
    std::filesystem::remove(script, ec);
    std::printf("  -> done\n");
}

// G53 in a program: the target comes from the program's machine target table when the job runs, so a work offset
// changed after loading does not move it (firmware path)
void testMachineCoordinateJob() {
    std::printf("[Test 6b] G53 in a job after the work offset changed...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
    CHECK(r.ready());
    r.c->homeAllAxes();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Homing; }, 1000));
    CHECK(r.idle(8000));
    r.c->setWorkspaceOffset(0, {1.0, 2.0, 10.0, 0.0});
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X5 Y5 Z2\nG53 G0 Z-4\nG0 X8\nM30\n"));
    r.c->setWorkspaceOffset(0, {1.0, 2.0, 20.0, 0.0});
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle"; }, 15000));
    const auto p = r.g->position();
    CHECK(near(p[2], -4.0) && near(p[0], 9.0) && near(p[1], 7.0));
    std::printf("  -> done\n");
}

// The same rules as on the RNR board (testAxesNotNamed, testDrillReturnHeight, testProgramInTheActiveOffset in the
// regression tests): a program does not move an axis it has not named, and the readout follows its work offset and tool
void testProgramStart() {
    std::printf("[Test 6e] Axes a program does not name, and the work offset it runs in...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
    CHECK(r.ready());
    double low = 0.0, travel_low = 0.0, travel_high = 0.0; // Z anywhere, and between the holes at X2 and X6
    auto place = [&](double x, double y, double z) {
        CHECK(r.c->executeMdiCommand("G0 X" + std::to_string(x) + " Y" + std::to_string(y) + " Z" + std::to_string(z)));
        CHECK(r.idle());
    };
    auto start = [&] {
        low = travel_low = 1e9;
        travel_high = -1e9;
        r.c->startJob();
        const bool ran = waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000);
        CHECK(ran);
        if (!ran) std::printf("  %s\n", r.t().active_fault_message.c_str());
        CHECK(waitFor([&] {
            const auto p = r.g->position();
            low = std::min(low, p[2]);
            if (p[0] > 2.05 && p[0] < 5.95) { travel_low = std::min(travel_low, p[2]); travel_high = std::max(travel_high, p[2]); }
            return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle";
        }, 15000));
    };
    auto run = [&](const std::string& program) { CHECK(r.c->loadGCodeString(program)); start(); };
    auto at = [&](double x, double y, double z) {
        const auto p = r.g->position();
        const bool ok = near(p[0], x) && near(p[1], y) && near(p[2], z);
        if (!ok) std::printf("  at X%.3f Y%.3f Z%.3f, not X%.3f Y%.3f Z%.3f\n", p[0], p[1], p[2], x, y, z);
        return ok;
    };
    auto cfg = r.c->getConfig();
    cfg.start_lift_to_safe_z = false;
    cfg.tool_change.mode = core::ToolChangeMode::IgnoreM6;
    r.c->applyConfig(cfg);
    CHECK(r.idle());

    place(4, 5, 10);
    run("G21 G90\nG0 X8 Y9\nG1 X9 F1200\nG2 X13 I2\nM30\n");
    CHECK(at(13, 9, 10) && low > 9.99);
    CHECK(r.g->sawLineContaining("G2")); // Still one arc for the board
    run("G21 G90\nG0 X0 Y0\nG1 Z-1 F1200\nM30\n");
    CHECK(at(0, 0, -1));
    place(4, 5, 10);
    CHECK(r.c->loadGCodeString("G21 G91\nG0 X2\nG1 Z-1 F1200\nM30\n"));
    start();
    CHECK(at(6, 5, 9));
    start();
    CHECK(at(8, 5, 8));

    r.c->setWorkspaceOffset(1, {1.0, 1.0, -6.0, 0.0});
    run("G21 G90 G54\nG0 X4 Y6 Z10\nG55\nG0 X8 Y9\nM30\n");
    CHECK(at(9, 10, 10));
    CHECK(r.t().active_workspace == 1); // The readout shows what the program has left active, as with the RNR board
    CHECK(near(r.t().work_pos_mm[0], 8.0) && near(r.t().work_pos_mm[2], 16.0));
    run("G21 G90\nG0 X5 Y5 Z5\nG54 G0 X1\nM30\n"); // Begins in the active one, and so does the next run
    CHECK(at(1, 6, -1));
    CHECK(r.t().active_workspace == 1);
    start();
    CHECK(at(1, 6, -1));
    r.c->selectWorkspace(0);

    r.c->setWorkspaceOffset(0, {0.0, 0.0, 0.0, 0.0});
    place(0, 0, 0);
    CHECK(r.c->loadGCodeString("G21 G90\nG53 G0 Z8\nG0 X2 Y0\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nM30\n"));
    r.c->setWorkspaceOffset(0, {0.0, 0.0, -12.0, 0.0}); // Touched off after loading
    start();
    CHECK(at(6, 0, 8));
    CHECK(r.g->sawLineContaining("Z-13"));
    CHECK(travel_low > 7.99 && travel_high < 8.01);
    r.c->setWorkspaceOffset(0, {0.0, 0.0, 0.0, 0.0});
    place(0, 0, -2);
    run("G21 G90\nG98 G81 X2 Y0 Z-1 R1 F1200\nX6\nG80\nM30\n"); // Below the R plane: not across at that height
    CHECK(at(6, 0, 1));
    CHECK(travel_low > 0.99);

    // M0 as the last thing: Cycle Start ends the program, it does not run it again
    place(0, 0, 0);
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nG1 X3 F1200\nM8\nM0\nM5\nM30\n"));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold && r.g->currentState() == "Idle"; }, 8000));
    r.c->startJob();
    bool moved = false;
    CHECK(!waitFor([&] { moved = moved || !near(r.g->position()[0], 3.0); return moved; }, 700));
    CHECK(r.t().state == core::ControllerState::Idle && r.t().active_segment_index == r.t().total_segments);
    CHECK(r.t().active_fault_message.empty() && (r.t().outputs_bitmask & core::OutputBit::OUT3_FloodCoolant) == 0);
    CHECK(r.idle());
    // The same with a tool change as the last thing
    cfg = r.c->getConfig();
    cfg.tool_change.mode = core::ToolChangeMode::ManualPrompt;
    r.c->applyConfig(cfg);
    CHECK(r.c->loadGCodeString("G21 G90\nG0 X2\nG1 X4 F1200\nT5 M6\nM30\n"));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold && r.g->currentState() == "Idle"; }, 8000));
    r.c->startJob();
    moved = false;
    CHECK(!waitFor([&] { moved = moved || !near(r.g->position()[0], 4.0); return moved; }, 700));
    CHECK(r.t().state == core::ControllerState::Idle && r.t().current_tool_number == 5 && r.t().active_segment_index == r.t().total_segments);
    cfg.tool_change.mode = core::ToolChangeMode::IgnoreM6;
    r.c->applyConfig(cfg);
    CHECK(r.idle());

    // The tool length of the program's G43 is the active one afterwards: touching off with another length went wrong
    cfg = r.c->getConfig();
    cfg.tool_table.mode = core::ToolLengthMode::ToolTable;
    cfg.tool_table.tools[1].length_mm = 5.0;
    cfg.tool_table.tools[2].length_mm = 8.0;
    r.c->applyConfig(cfg);
    CHECK(r.idle());
    run("G21 G90\nG43 H1\nG0 X1 Y1 Z20\nG43 H2\nG0 Z10\nM30\n");
    CHECK(at(1, 1, 18));
    CHECK(r.t().active_tlo_tool == 2 && near(r.t().active_tlo_mm, 8.0) && near(r.t().work_pos_mm[2], 10.0));
    std::printf("  -> done\n");
}

void testLineTracking() {
    std::printf("[Test 6b] Highlighted line follows short moves that status reports never see the end of...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    // Two 0.3 mm moves (30 ms each at 600 mm/min) and a long one: reports come every 100 ms
    CHECK(r.c->loadGCodeString("G1 Z-0.3 F600\nG1 Z-0.6\nG1 X30\n"));
    r.c->startJob();
    CHECK(waitFor([&] { return r.g->position()[0] > 5.0; }, 4000));
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    const auto t = r.t();
    CHECK(t.active_gcode_line_index == 2);
    CHECK(t.segment_progress_0_to_1 > 0.1f && t.segment_progress_0_to_1 < 0.95f);
    CHECK(r.idle(8000));
    std::printf("  -> done (line %zu, progress %.2f while on the long move)\n", t.active_gcode_line_index + 1,
                t.segment_progress_0_to_1);
}

// BreakoutCut plasma with THC on: allowed only when the board runs THC itself (grblHAL plasma plugin)
const char* kPlasmaJob =
    "G0 X5 Y5\n"
    "M3 S1\n"
    "G4 P0.2\n"
    "G1 X45 F600\n"
    "G1 Y15\n"
    "M5\n"
    "G0 X0 Y0\n";

void usePlasmaThc(Rig& r) {
    auto cfg = r.c->getConfig();
    cfg.is_mill = false;
    cfg.operation_mode = core::OperationMode::Plasma;
    cfg.thc.enabled = true;
    cfg.thc.wait_for_arc_ok = true;
    r.c->applyConfig(cfg);
}

// Runs the loaded job to its end, sampling the highlighted segment: it must never go back
bool segmentNeverGoesBack(Rig& r, int ms, size_t* samples_out = nullptr) {
    size_t last = 0, samples = 0;
    bool ok = true, started = false;
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < until) {
        const auto t = r.t();
        const bool running = t.state == core::ControllerState::RunningGCode || t.state == core::ControllerState::DwellPierce;
        if (running) {
            started = true;
            ++samples;
            if (t.active_segment_index < last) {
                std::printf("    segment went back from %zu to %zu (line %zu)\n", last, t.active_segment_index,
                            t.active_gcode_line_index + 1);
                ok = false;
            }
            last = std::max(last, t.active_segment_index);
        } else if (started && t.state == core::ControllerState::Idle && !t.board_busy) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (samples_out) *samples_out = samples;
    return ok && started;
}

void testArcs() {
    std::printf("[Test 6d] Arcs: the board traces G2 / G3, the highlighted segment follows the arc...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    // A full circle of radius 10 around (20, 10), then a quarter arc to (40, 30)
    CHECK(r.c->loadGCodeString("G0 X30 Y10\nG2 X30 Y10 I-10 J0 F1500\nG1 X40\nG3 X50 Y20 I0 J10\nG1 Y30\n"));
    const auto prog = r.c->getProgram();
    CHECK(prog && prog->arcs.size() == 2);
    r.c->startJob();
    // Half way round the circle the tool is on the circle's far side, not on its start point
    CHECK(waitFor([&] { return r.g->position()[0] > 29.9; }, 6000));
    CHECK(waitFor([&] { return r.g->position()[0] < 12.0; }, 6000));
    auto p = r.g->position();
    CHECK(std::abs(std::hypot(p[0] - 20.0, p[1] - 10.0) - 10.0) < 0.05);
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    auto t = r.t();
    CHECK(t.active_gcode_line_index == 1);
    const size_t first = prog->arcs[0].first_segment, count = prog->arcs[0].segment_count;
    CHECK(count > 4);
    CHECK(t.active_segment_index > first + count / 4 && t.active_segment_index < first + count - 1);
    const size_t seg_mid_circle = t.active_segment_index;
    // On the quarter arc
    CHECK(waitFor([&] { const auto q = r.g->position(); return q[0] > 44.0 && q[1] > 11.0; }, 8000));
    p = r.g->position();
    CHECK(std::abs(std::hypot(p[0] - 40.0, p[1] - 20.0) - 10.0) < 0.05);
    // The highlight reaches the quarter arc's line (waited for: a fixed pause let a stalled test see the next line)
    CHECK(waitFor([&] { return r.t().active_gcode_line_index == 3; }, 3000));
    const bool g2_sent = r.g->sawLineContaining("G2") && r.g->sawLineContaining("I-10J0");
    CHECK(g2_sent);
    if (!g2_sent) {
        for (const auto& l : r.g->receivedLines()) std::printf("    sent: %s\n", l.c_str());
    }
    CHECK(r.idle(8000));
    CHECK(r.t().active_segment_index == prog->segments.size());
    // Once more, sampling all the way: the highlighted segment only goes forward
    r.c->stopJob(); // Rewind
    CHECK(r.idle(4000));
    r.c->startJob();
    CHECK(segmentNeverGoesBack(r, 15000));
    std::printf("  -> done (segment %zu of the circle's %zu..%zu half way round)\n", seg_mid_circle, first,
                first + count - 1);
}

// Review finding A1: a programmed S0 in laser mode reaches the board as S0 (beam off), not as the previous power
void testLaserS0() {
    std::printf("[Test 6e] Laser: S0 is sent as S0...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.setSetting(32, "1"); });
    auto cfg = r.c->getConfig();
    cfg.is_mill = false;
    cfg.operation_mode = core::OperationMode::Laser;
    cfg.laser.chiller_flow_pin = cfg.laser.door_interlock_pin = cfg.laser.laser_fault_pin = 0;
    cfg.thc.enabled = false;
    r.c->applyConfig(cfg);
    CHECK(r.ready());
    CHECK(r.c->loadGCodeString("G21 G90\nM4 S500\nG1 X10 F1200\nG1 X20 S0\nG1 X30 S500\nM5\n"));
    r.c->startJob();
    const bool started = waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000);
    CHECK(started);
    if (!started) std::printf("    fault: %s\n", r.t().active_fault_message.c_str());
    CHECK(r.idle(15000));
    const auto lines = r.g->receivedLines();
    int s500_before = -1, s0 = -1, s500_after = -1;
    for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
        const bool has0 = lines[i].find("S0") != std::string::npos && lines[i].find("S0.") == std::string::npos;
        const bool has500 = lines[i].find("S500") != std::string::npos;
        if (has500 && s0 < 0) s500_before = i;
        if (has0 && s500_before >= 0 && s0 < 0) s0 = i;
        if (has500 && s0 >= 0) s500_after = i;
    }
    CHECK(s500_before >= 0 && s0 > s500_before && s500_after > s0);
    if (!(s500_before >= 0 && s0 > s500_before && s500_after > s0)) {
        for (const auto& l : lines) std::printf("    sent: %s\n", l.c_str());
    }
    std::printf("  -> done\n");
}

void testBoardThc() {
    std::printf("[Test 6c] Plasma with torch height control on the board (grblHAL plasma plugin)...\n");
    {
        // Without the plugin a plasma job with THC is refused
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        CHECK(r.ready());
        usePlasmaThc(r);
        CHECK(!r.c->getBoardCapabilities().board_thc);
        CHECK(r.c->loadGCodeString(kPlasmaJob));
        r.c->startJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(r.t().state == core::ControllerState::Idle);
        CHECK(r.t().active_fault_message.find("torch height control") != std::string::npos);
    }
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) {
        g.time_scale = 4.0;
        g.plasma_plugin = true;
        g.thc_z_drift_mm = 0.5; // Height control moves Z during the cut
    });
    CHECK(r.ready());
    usePlasmaThc(r);
    const auto caps = r.c->getBoardCapabilities();
    CHECK(caps.board_thc && caps.board_thc_mode == "Up/down");
    CHECK(r.t().thc_on_board);
    CHECK(r.c->loadGCodeString(kPlasmaJob));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    CHECK(waitFor([&] { return r.g->position()[0] > 20.0; }, 8000));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    auto t = r.t();
    CHECK(t.thc_arc_ok_active && t.thc_torch_on && t.thc_board_active);
    CHECK(near(t.thc_arc_voltage, 118.5, 0.05));
    CHECK(t.active_gcode_line_index == 3); // Followed by XY although Z is off the planned height
    CHECK(r.idle(15000));
    CHECK(!r.t().thc_arc_ok_active && !r.t().thc_torch_on);
    CHECK(r.g->torch_starts == 1);
    CHECK(r.g->sawLineContaining("M3S1000")); // The torch is switched on with the board's full S ($30)
    // A full circle ends where it starts, then the torch retracts straight up: the highlight must not jump back to
    // the start of the circle while XY stays at that point
    CHECK(r.c->loadGCodeString("G0 X30 Y10\nM3 S1\nG2 X30 Y10 I-10 J0 F600\nM5\nG0 Z10\nG0 X0 Y0\n"));
    r.c->startJob();
    size_t samples = 0;
    CHECK(segmentNeverGoesBack(r, 20000, &samples));
    CHECK(samples >= 5); // Watched while the job ran (a busy machine samples less often than every 5 ms)
    CHECK(r.idle(5000));
    CHECK(r.g->torch_starts == 2);
    CHECK(r.c->loadGCodeString(kPlasmaJob));
    // A torch that does not start: the board holds the job, the app says why, Cycle Start retries
    r.g->arc_failures = 1;
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold; }, 6000));
    CHECK(r.t().active_fault_message.find("Arc OK") != std::string::npos);
    CHECK(r.g->position()[0] < 5.01);
    r.c->startJob();
    CHECK(waitFor([&] { return r.g->position()[0] > 10.0; }, 6000));
    CHECK(r.idle(15000));
    CHECK(!r.g->overflowed);
    std::printf("  -> done (arc voltage %.1f V, line %zu during the cut)\n", t.thc_arc_voltage, t.active_gcode_line_index + 1);
}

// "Touch off before each pierce" on a firmware board: the job ends at every torch start, the board probes (G38.3) and
// the job goes on from there with the new work zero
void testTouchOffBeforePierce() {
    std::printf("[Test 6d] Plasma: touch-off before each pierce...\n");
    const char* program = "G21 G90\nG0 Z10\nG0 X5 Y5\nG0 Z4\nM3 S1\nG4 P0.2\nG1 X15 F1200\nM5\nG0 Z10\n"
                       "G0 X45\nG0 Z4\nM3\nG4 P0.2\nG1 X55 F1200\nM5\nG0 Z10\nM30\n";
    constexpr double kTravel = 2.5, kSheet = -12.0;
    auto setup = [&](Rig& r, bool on) {
        auto cfg = r.c->getConfig();
        cfg.is_mill = false;
        cfg.operation_mode = core::OperationMode::Plasma;
        cfg.thc.enabled = false;
        cfg.probe.floating_head_travel_mm = kTravel;
        cfg.probe.touch_off_before_pierce = on;
        cfg.probe.fast_feed_mm_min = 600.0;
        r.c->applyConfig(cfg);
        r.g->probe_contact_z = kSheet - kTravel;
        r.c->setWorkPosition(core::Axis::Z, r.t().machine_pos_mm[2] - (kSheet + 1.5)); // 1.5 mm wrong
        CHECK(r.c->loadGCodeString(program));
    };
    auto told = [](Rig& r, bool ok) { if (!ok) r.describe(); return ok; };
    auto touchingOff = [&](Rig& r) { return told(r, waitFor([&] { return r.t().pierce_touch_off_active; }, 8000)); };
    auto paused = [&](Rig& r) {
        return told(r, waitFor([&] { return r.t().state == core::ControllerState::PausedHold && !r.t().board_busy; }, 8000));
    };
    for (const auto f : {FakeGrbl::Flavour::Grbl11, FakeGrbl::Flavour::GrblHal}) {
        Rig r(f, f == FakeGrbl::Flavour::Grbl11 ? board::kGrblBoardId : board::kGrblHalBoardId);
        CHECK(r.ready());
        setup(r, true);
        r.c->startJob();
        CHECK(touchingOff(r));
        CHECK(r.idle(20000));
        auto at = r.g->spindleOnAt();
        CHECK(at.size() == 2);
        for (size_t i = 0; i < at.size(); ++i) {
            std::printf("  torch on at X%.2f, %.3f mm above the sheet\n", at[i][0], at[i][2] - kSheet);
            CHECK(near(at[i][0], i ? 45.0 : 5.0, 0.02));
            CHECK(near(at[i][2] - kSheet, 4.0, 0.02));
        }
        // No contact at the first hole: no torch, the job waits; then hold and stop while it searches
        r.g->probe_contact_z = NAN;
        r.c->setNextGCodeLine(0);
        r.c->startJob();
        CHECK(paused(r));
        CHECK(r.t().active_fault_message.find("no contact") != std::string::npos);
        CHECK(r.g->spindleOnAt().size() == 2);
        r.c->startJob(); // Tries again
        CHECK(touchingOff(r));
        r.c->pauseJob();
        CHECK(paused(r));
        CHECK(!r.t().pierce_touch_off_active);
        r.g->probe_contact_z = kSheet - kTravel;
        r.c->startJob();
        CHECK(touchingOff(r));
        CHECK(waitFor([&] { return r.g->spindleOnAt().size() == 3; }, 8000));
        at = r.g->spindleOnAt();
        CHECK(near(at[2][0], 5.0, 0.02) && near(at[2][2] - kSheet, 4.0, 0.02));
        CHECK(touchingOff(r)); // Hole 2
        r.c->stopJob();
        CHECK(r.idle());
        CHECK(r.g->spindleOnAt().size() == 3);
        // Run From Line in the middle of hole 2
        r.c->setNextGCodeLine(13);
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->spindleOnAt().size() == 4; }, 10000));
        CHECK(r.idle(10000));
        at = r.g->spindleOnAt();
        CHECK(at.size() == 4);
        CHECK(near(at.back()[0], 45.0, 0.02) && near(at.back()[2] - kSheet, 4.0, 0.02));
        CHECK(!r.g->spindle_on);
        // The torch stands on the sheet when the job goes on, and is up again before the board's next report: the sensor
        // counts as in the report that ends this move. Before the fix it counted as in the one before, "already active"
        r.g->probe_contact_z = NAN;
        r.c->setNextGCodeLine(0);
        r.c->startJob();
        CHECK(paused(r)); // No contact: it stands at the end of the search
        r.g->probe_contact_z = kSheet - kTravel;
        CHECK(waitFor([&] { return r.t().probe_contact_active; }, 3000));
        const double normal_speed = r.g->time_scale;
        r.g->time_scale = 500.0;
        r.c->startJob();
        const bool lit = waitFor([&] { return r.g->spindleOnAt().size() >= 5; }, 5000);
        CHECK(told(r, lit));
        CHECK(r.idle(10000));
        r.g->time_scale = normal_speed;
    }
    {   // The setting off: no probing; a start in the middle still lights the torch only at the pierce point
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        setup(r, false);
        r.c->setNextGCodeLine(13);
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        CHECK(r.idle(10000));
        CHECK(!r.g->sawLineContaining("G38"));
        const auto at = r.g->spindleOnAt();
        CHECK(at.size() == 1);
        CHECK(!at.empty() && near(at[0][0], 45.0, 0.02) && near(at[0][2], kSheet + 1.5 + 4.0, 0.02));
    }
    std::printf("  -> done\n");
}

bool hasIssue(const core::ProgramCheckResult& r, core::ProgramIssueKind kind, const char* text) {
    for (const auto& i : r.issues) {
        if (i.kind == kind && i.text.find(text) != std::string::npos) return true;
    }
    return false;
}
void printIssues(const core::ProgramCheckResult& r) {
    for (const auto& i : r.issues) std::printf("    issue (%d) line %zu: %s\n", static_cast<int>(i.kind), i.line + 1, i.text.c_str());
}

// Keyboard jog with Shift: the speed changes during the jog, up to the board's own maximum rates ($110-$112)
void testJogSpeedChange() {
    std::printf("[Test 4b] Continuous jog: speed raised to the maximum and lowered again...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    CHECK(waitFor([&] { return r.c->getFirmwareSettings().items.size() > 10; }, 3000));
    double max_rate = 0.0;
    for (const auto& it : r.c->getFirmwareSettings().items) if (it.id == "110") max_rate = std::atof(it.value.c_str());
    CHECK(max_rate > 100.0);
    // Speed over the last part of the hold, from the emulator's position (it reports no feed for jogs)
    auto hold = [&](double ratio, int ms) {
        using clock = std::chrono::steady_clock;
        const auto t0 = clock::now();
        const auto t_end = t0 + std::chrono::milliseconds(ms);
        auto t1 = t0;
        double x1 = 0.0;
        while (clock::now() < t_end) {
            r.c->jogStartContinuous(core::Axis::X, true, ratio);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (t1 == t0 && clock::now() > t_end - std::chrono::milliseconds(500)) {
                x1 = r.g->position()[0];
                t1 = clock::now();
            }
        }
        return (r.g->position()[0] - x1) / std::chrono::duration<double>(clock::now() - t1).count() * 60.0;
    };
    double slow = 0.0, rapid = 0.0, slow_again = 0.0;
    keepingUp([&] {
        slow = hold(0.3, 1000);
        rapid = hold(1.0, 1200);
        slow_again = hold(0.3, 1200);
        CHECK(near(slow, max_rate * 0.3, max_rate * 0.08));
        CHECK(near(rapid, max_rate, max_rate * 0.08));
        CHECK(near(slow_again, max_rate * 0.3, max_rate * 0.08));
    });
    hold(1.0, 800);
    const double x_release = r.g->position()[0];
    r.c->jogStopAxis(core::Axis::X); // Released at full speed: stops with the board's deceleration, no overrun
    CHECK(r.idle(4000));
    const double x1 = r.g->position()[0];
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(near(r.g->position()[0], x1, 0.001));
    std::printf("  -> done (max %.0f mm/min: %.0f, %.0f, %.0f, stopped %.2f mm after the release)\n", max_rate, slow, rapid,
                slow_again, x1 - x_release);
}

void testFourthAxis() {
    std::printf("[Test 12] 4th axis (A) on grblHAL and FluidNC, A moves on a 3-axis board...\n");
    {
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.useAxes(4); });
        CHECK(r.ready());
        const auto caps = r.c->getBoardCapabilities();
        CHECK(caps.axis_count == 4 && caps.axis_letters == "XYZA");
        CHECK(r.c->executeMdiCommand("G0 X10 A90"));
        CHECK(r.idle());
        auto p = r.g->position();
        CHECK(near(p[0], 10) && near(p[3], 90));
        CHECK(near(r.t().machine_pos_mm[3], 90));
        // The RNR board's Dual-Motor Gantry setting does not touch the real A axis of this board
        auto cfg = r.c->getConfig();
        cfg.gantry_slave = core::GantrySlave::AFollowsX;
        r.c->applyConfig(cfg);
        r.c->zeroWorkAxis(core::Axis::X);
        CHECK(near(r.t().work_pos_mm[0], 0) && near(r.t().work_pos_mm[3], 90) && near(r.t().machine_pos_mm[3], 90));
        r.c->setWorkspaceOffset(0, {0.0, 0.0, 0.0, 0.0});
        r.c->jogStep(core::Axis::A, -15.0, 600.0);
        CHECK(waitFor([&] { return near(r.g->position()[3], 75.0); }, 4000));
        CHECK(r.idle());
        // A job with A moves: sent and made
        CHECK(r.c->loadGCodeString("G0 X0 A0\nG1 X20 A180 F1200\nG0 A0\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        CHECK(r.idle(12000));
        CHECK(r.g->sawLineContaining("A180"));
        CHECK(near(r.g->position()[3], 0.0));
        // Homing all axes homes A as well
        r.c->homeAllAxes();
        CHECK(waitFor([&] { const auto t = r.t(); return t.axis_homed[0] && t.axis_homed[3]; }, 6000));
        CHECK(r.idle());
        std::this_thread::sleep_for(std::chrono::milliseconds(400)); // Later status reports (H:) keep A homed
        CHECK(r.t().axis_homed[3]);
    }
    {
        // FluidNC does not list its axes in $I: the status report shows four
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, [](FakeGrbl& g) { g.useAxes(4); });
        CHECK(r.ready());
        CHECK(waitFor([&] { return r.c->getBoardCapabilities().axis_count == 4; }, 2000));
    }
    {
        // A 3-axis board: a program that moves A cannot start
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        CHECK(r.ready());
        CHECK(r.c->getBoardCapabilities().axis_count == 3);
        CHECK(r.c->loadGCodeString("G0 X5\nG1 A30 F600\nG1 X10\n"));
        const auto check = r.c->getProgramCheck();
        CHECK(check && hasIssue(*check, core::ProgramIssueKind::StartBlocker, "A axis"));
        r.c->startJob();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(r.t().state == core::ControllerState::Idle);
        CHECK(r.t().active_fault_message.find("A axis") != std::string::npos);
    }
    std::printf("  -> done\n");
}

void testBoardTexts() {
    std::printf("[Test 13] Alarm and error texts from the board (grblHAL $EA / $EE, FluidNC $A / $E)...\n");
    {
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        CHECK(r.ready());
        CHECK(r.g->sawLineContaining("$EA") && r.g->sawLineContaining("$EE"));
        r.g->raiseAlarm(10);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().active_fault_message.find("EStop asserted") != std::string::npos);
        CHECK(r.c->resetFromEStop());
        CHECK(r.idle(3000));
        // Alarms 1-9 keep BreakoutCNC's wording
        r.g->raiseAlarm(1);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().active_fault_message.find("Hard limit triggered") != std::string::npos);
        CHECK(r.c->resetFromEStop());
        CHECK(r.idle(3000));
        // An error beyond GRBL 1.1's codes: the board's text
        r.g->reject_substring = "X77";
        r.g->reject_code = 79;
        r.c->executeMdiCommand("G0 X77");
        CHECK(waitFor([&] { return r.t().active_fault_message.find("Emergency stop active") != std::string::npos; }, 3000));
    }
    {
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        CHECK(r.ready());
        r.g->raiseAlarm(10);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().active_fault_message.find("Spindle Control") != std::string::npos);
    }
    {
        // GRBL 1.1 has no code lists: nothing extra is asked
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        CHECK(!r.g->sawLineContaining("$EA") && !r.g->sawLineContaining("$A"));
    }
    std::printf("  -> done\n");
}

void testEstopWhileConnecting() {
    std::printf("[Test 13b] E-stop while connecting, FluidNC alarm consequences...\n");
    {
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        // The handshake is under way: the app's E-stop still resets the board, which is then identified again
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        r.c->triggerEStop();
        CHECK(waitFor([&] { return r.g->resets >= 1; }, 2000));
        CHECK(r.ready());
        CHECK(r.c->getBoardCapabilities().axis_count == 3);
    }
    {
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        CHECK(r.ready());
        r.c->homeAllAxes();
        CHECK(waitFor([&] { const auto t = r.t(); return t.axis_homed[0] && t.axis_homed[2]; }, 6000));
        CHECK(r.idle());
        r.g->raiseAlarm(10); // FluidNC: spindle control, the position is kept
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().axis_homed[0] && r.t().axis_homed[2]);
    }
    std::printf("  -> done\n");
}

void testBoardChecks() {
    std::printf("[Test 14] Program check with the board's travel, maximum rates and aux outputs...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
    CHECK(r.ready());
    r.c->homeAllAxes();
    CHECK(waitFor([&] { const auto t = r.t(); return t.axis_homed[0] && t.axis_homed[1] && t.axis_homed[2]; }, 6000));
    CHECK(r.idle());
    // Travel $130 = 300 homing to +: X from -300 to 0. G54 at machine 0, so X50 is beyond it.
    CHECK(r.c->loadGCodeString("G0 X-20 Y-20\nG1 X50 F600\nG1 X-310 F9000\nG0 X-20\n"));
    auto check = r.c->getProgramCheck();
    CHECK(check);
    const bool beyond = check && hasIssue(*check, core::ProgramIssueKind::Warning, "beyond the travel -300.0..0.0");
    const bool below = check && hasIssue(*check, core::ProgramIssueKind::Warning, "below the travel -300.0..0.0");
    const bool rates = check && hasIssue(*check, core::ProgramIssueKind::Warning, "board's maximum rates");
    CHECK(beyond);
    CHECK(below);
    CHECK(rates);
    if (check && !(beyond && below && rates)) printIssues(*check);
    // Inside the travel and below the rates: no board warnings
    CHECK(r.c->loadGCodeString("G0 X-20 Y-20\nG1 X-100 F600\n"));
    check = r.c->getProgramCheck();
    CHECK(check && !hasIssue(*check, core::ProgramIssueKind::Warning, "travel") &&
          !hasIssue(*check, core::ProgramIssueKind::Warning, "maximum rates"));
    {
        Rig f(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId); // Its rates are known as well ($110-$112)
        CHECK(f.ready());
        CHECK(f.c->loadGCodeString("G1 X-10 F9000\nG0 X0\n"));
        check = f.c->getProgramCheck();
        CHECK(check && hasIssue(*check, core::ProgramIssueKind::Warning, "board's maximum rates"));
    }
    std::printf("  -> done\n");
}

void testBoardReport() {
    std::printf("[Test 15] Board report...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.useAxes(4); });
    CHECK(r.ready());
    std::this_thread::sleep_for(std::chrono::milliseconds(400)); // A few status reports
    CHECK(r.c->requestBoardReport());
    CHECK(waitFor([&] { const auto x = r.c->getBoardReport(); return !x.running && x.revision > 0; }, 5000));
    const auto rep = r.c->getBoardReport();
    auto has = [&](const char* s) { return rep.text.find(s) != std::string::npos; };
    CHECK(has("> $I\n") && has("[VER:1.1f") && has("> $I+") && has("[DRIVER:emulator]"));
    CHECK(has("> $$") && has("$110=") && has("$133=360.000") && has("> $#") && has("[G54:") && has("> $G"));
    CHECK(has("Axes: 4 (XYZA)") && has("board code texts: 3 alarms, 2 errors"));
    CHECK(has("---- Recent status reports ----") && has("MPos:"));
    CHECK(r.idle());
    // An unsupported command in the report does not stop it
    Rig g11(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
    CHECK(g11.ready());
    CHECK(g11.c->requestBoardReport());
    CHECK(waitFor([&] { const auto x = g11.c->getBoardReport(); return !x.running && x.revision > 0; }, 5000));
    const auto rep11 = g11.c->getBoardReport();
    CHECK(rep11.text.find("> $N") != std::string::npos && rep11.text.find("> $G") != std::string::npos);
    if (rep.text.size() < 200) std::printf("%s\n", rep.text.c_str());
    std::printf("  -> done (%zu characters)\n", rep.text.size());
}

void testHoldStopEstop() {
    std::printf("[Test 7] Feed hold, resume, controlled stop, E-stop...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 4.0; });
    CHECK(r.ready());
    CHECK(r.c->loadGCodeString("G1 X60 F600\nG1 X0\n"));
    r.c->startJob();
    CHECK(waitFor([&] { return r.g->position()[0] > 2.0; }, 4000));
    r.c->pauseJob();
    CHECK(waitFor([&] { return r.g->currentState() == "Hold:0"; }, 2000));
    CHECK(r.t().state == core::ControllerState::PausedHold);
    const double held_x = r.g->position()[0];
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(near(r.g->position()[0], held_x, 0.001));
    r.c->startJob(); // Cycle start = resume
    CHECK(waitFor([&] { return r.g->position()[0] > held_x + 1.0; }, 4000));
    CHECK(r.t().state == core::ControllerState::RunningGCode);
    r.c->stopJob();
    CHECK(r.idle(6000));
    const double stop_x = r.g->position()[0];
    CHECK(r.g->currentState() == "Idle"); // Reset from Hold:0 keeps the position (no alarm)
    CHECK(r.g->resets >= 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(near(r.g->position()[0], stop_x, 0.001));
    CHECK(near(r.t().machine_pos_mm[0], stop_x, 0.01));

    // Stop right after Resume: the last status report is still the one from the hold
    r.c->startJob();
    CHECK(waitFor([&] { return std::abs(r.g->position()[0] - stop_x) > 2.0; }, 5000));
    for (int i = 0; i < 8; ++i) {
        r.c->pauseJob();
        CHECK(waitFor([&] { return r.g->currentState() == "Hold:0"; }, 2000));
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->currentState() == "Run"; }, 2000));
        r.c->stopJob();
        CHECK(r.idle(6000));
        CHECK(r.g->currentState() == "Idle");
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->currentState() == "Run"; }, 5000));
    }
    r.c->stopJob();
    CHECK(r.idle(6000));

    // E-stop while moving: the board resets with ALARM:3, the app goes to E-stop; Reset unlocks
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    // The board must really be moving: a reset at rest gives no ALARM:3 (a fixed wait failed on a busy CI machine)
    const double estop_from_x = r.g->position()[0];
    CHECK(waitFor([&] { return r.g->currentState() == "Run" && std::abs(r.g->position()[0] - estop_from_x) > 0.5; }, 5000));
    r.c->triggerEStop();
    CHECK(waitFor([&] { return r.g->currentState() == "Alarm"; }, 5000));
    CHECK(r.t().state == core::ControllerState::EStop);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(r.c->resetFromEStop());
    CHECK(waitFor([&] { return r.g->currentState() == "Idle"; }, 2000));
    CHECK(r.t().state == core::ControllerState::Idle);
    std::printf("  -> done\n");
}

void testErrorsAndRestart() {
    std::printf("[Test 8] Rejected line, alarm, restart, silent board...\n");
    {
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.reject_substring = "Y7"; });
        CHECK(r.ready());
        CHECK(r.c->loadGCodeString("G1 X2 F600\nG1 Y7\nG1 X0\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().active_fault_message.find("rejected") != std::string::npos; }, 6000));
        CHECK(r.idle(6000));
    }
    {
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        r.g->raiseAlarm(1);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().active_fault_message.find("Hard limit") != std::string::npos);
        CHECK(r.c->resetFromEStop());
        CHECK(r.idle(3000));
        std::this_thread::sleep_for(std::chrono::milliseconds(700)); // The recovery was a reset of our own
        r.g->restart();
        // The fault message is replaced once the board is identified again ("Connected to ..."): a busy machine
        // polls too rarely to see it, so look for the restart in the board log, which keeps it
        const auto restart_logged = [&] {
            for (const auto& e : r.c->getBoardLog(0)) {
                if (e.text.find("The board restarted") != std::string::npos) return true;
            }
            return false;
        };
        CHECK(waitFor(restart_logged, 8000));
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
    }
    {
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        CHECK(r.ready());
        r.g->silent = true;
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Disconnected; }, 6000));
        CHECK(r.t().active_fault_message.find("stopped responding") != std::string::npos);
    }
    std::printf("  -> done\n");
}

void testSettingsAndConsole() {
    std::printf("[Test 9] Firmware settings, console...\n");
    {
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        auto st = r.c->getFirmwareSettings();
        bool has100 = false;
        for (const auto& it : st.items) {
            if (it.id == "100" && it.name == "X steps per mm") has100 = true;
        }
        CHECK(has100);
        CHECK(r.c->writeFirmwareSettings({{"100", "80.000"}}));
        CHECK(waitFor([&] { return r.g->setting(100) == "80.000"; }, 3000));
        CHECK(waitFor([&] {
            for (const auto& it : r.c->getFirmwareSettings().items) {
                if (it.id == "100" && it.value == "80.000") return true;
            }
            return false;
        }, 3000));
        CHECK(waitFor([&] { return !r.t().board_busy; }, 3000));
        CHECK(r.c->writeFirmwareSettings({{"10", "9"}}));
        CHECK(waitFor([&] {
            for (const auto& it : r.c->getFirmwareSettings().items) {
                if (it.id == "10" && !it.error.empty()) return true;
            }
            return false;
        }, 3000));
        // The reason stays when all settings were read again after the write
        ms(500);
        CHECK(waitFor([&] { return !r.t().board_busy && !r.c->getFirmwareSettings().loading; }, 3000));
        CHECK(r.c->getFirmwareSettings().status.find("$10 was not accepted") != std::string::npos);
        bool kept = false;
        for (const auto& it : r.c->getFirmwareSettings().items) kept = kept || (it.id == "10" && !it.error.empty());
        CHECK(kept);
        // GRBL 1.1's parser keeps the old position after new Steps/mm: the next jog must still go as far as it says
        r.c->jogStep(core::Axis::X, 20.0, 3000.0);
        CHECK(waitFor([&] { return near(r.g->position()[0], 20.0); }, 4000) && r.idle(3000));
        CHECK(r.c->sendBoardConsoleLine("$100=100"));
        CHECK(waitFor([&] { return near(r.g->position()[0], 16.0); }, 2000));
        ms(300);
        CHECK(r.idle(3000));
        CHECK(near(r.t().machine_pos_mm[0], 16.0));
        r.c->jogStep(core::Axis::X, 1.0, 600.0);
        CHECK(waitFor([&] { return near(r.g->position()[0], 17.0); }, 3000) && r.idle(3000));
        CHECK(near(r.g->position()[0], 17.0));
        CHECK(r.c->sendBoardConsoleLine("$G"));
        CHECK(waitFor([&] {
            for (const auto& e : r.c->getBoardLog(0)) {
                if (e.text.find("[GC:") != std::string::npos) return true;
            }
            return false;
        }, 3000));
    }
    {
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        CHECK(r.ready());
        auto steps = [&] {
            const auto st = r.c->getFirmwareSettings();
            for (const auto& it : st.items) if (st.yaml && it.id == "/axes/x/steps_per_mm") return it.value;
            return std::string();
        };
        CHECK(!steps().empty()); // Read while connecting: the $ settings of FluidNC cannot be written
        CHECK(r.c->writeFirmwareSettings({{"/axes/x/steps_per_mm", "80.000"}}));
        CHECK(waitFor([&] { return steps() == "80.000" && !r.c->getFirmwareSettings().loading; }, 3000));
        // The End Stop Check belongs to the polarity of the limit pins
        CHECK(r.c->getSwitchCheck().homing_blocked.empty());
        CHECK(r.idle(3000)); // Other steps/mm: the board was reset after the settings had been read
        r.g->limit_pin_x = "'gpio.5:high:pu'";
        r.c->requestFirmwareSettings();
        CHECK(waitFor([&] { return !r.c->getSwitchCheck().homing_blocked.empty(); }, 3000));
    }
    std::printf("  -> done\n");
}

void testStepsCalibration() {
    std::printf("[Test 9b] Steps/mm calibration writes the board's own setting...\n");
    using Cal = ui::StepsCalibration;
    struct Case { FakeGrbl::Flavour f; const char* id; size_t axis; int axes; double old_steps; };
    const Case cases[] = {
        {FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, 1, 3, 250.0},
        {FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, 3, 4, 40.0},
        {FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, 0, 3, 250.0},
    };
    for (const auto& k : cases) {
        Rig r(k.f, k.id, [&](FakeGrbl& g) { if (k.axes == 4) g.useAxes(4); });
        CHECK(r.ready());
        auto steps = [&] { return ui::readStepsPerMm(*r.c, true, k.axis).value; };
        if (!waitFor([&] { return steps() > 0.0; }, 3000)) r.c->requestFirmwareSettings();
        CHECK(waitFor([&] { return near(steps(), k.old_steps) && Cal::canMove(r.t()); }, 3000));
        Cal cal;
        cal.begin(r.t());
        cal.axis = k.axis;
        cal.distance_mm = 50.0;
        cal.feed_mm_min = 3000.0;
        cal.next();
        auto run = [&](Cal::Move m) {
            return cal.startMove(*r.c, m) &&
                   waitFor([&] { cal.update(r.t()); return cal.moving() == Cal::Move::None; }, 8000);
        };
        CHECK(run(Cal::Move::TakeUp) && cal.step() == Cal::Step::Test);
        CHECK(run(Cal::Move::Test) && cal.step() == Cal::Step::Measure);
        CHECK(near(r.g->position()[k.axis], 52.0));
        cal.measured_mm = 49.0;
        CHECK(near(cal.newSteps(), k.old_steps * 50.0 / 49.0, 0.02));
        CHECK(cal.save(*r.c) && cal.step() == Cal::Step::Done);
        CHECK(waitFor([&] { return near(steps(), cal.savedSteps(), 0.0006) && Cal::canMove(r.t()); }, 4000));
        // GRBL 1.1 now reports another position: that is not a move, so the way back is still known
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        cal.update(r.t());
        CHECK(near(cal.backMm(), -52.0 * 49.0 / 50.0, 0.02));
        const double at = r.g->position()[k.axis];
        CHECK(run(Cal::Move::Back) && near(r.g->position()[k.axis], at - 52.0 * 49.0 / 50.0, 0.02));
        CHECK(cal.undo(*r.c));
        CHECK(waitFor([&] { return near(steps(), k.old_steps, 0.0006); }, 4000));
    }
    std::printf("  -> done\n");
}

void testFlowControl() {
    std::printf("[Test 10] Flow control with a long program of short moves...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 60.0; });
    CHECK(r.ready());
    std::string prog = "G1 F3000\n";
    for (int i = 0; i < 300; ++i) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "G1 X%.3f Y%.3f\n", (i % 20) * 0.5, (i / 20) * 0.5);
        prog += buf;
    }
    CHECK(r.c->loadGCodeString(prog));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    CHECK(r.idle(30000));
    CHECK(!r.g->overflowed);
    CHECK(r.g->max_rx_used <= 127);
    std::printf("  -> done (max receive buffer use %zu of 128 bytes)\n", r.g->max_rx_used);
}

void testSettingsFile() {
    std::printf("[Test 11] Board selection and board sections in the settings file...\n");
    config::PersistentSettings s;
    s.machine.board_id = board::kGrblHalBoardId;
    s.machine.board_profiles[board::kGrblHalBoardId].set("address", "COM7");
    s.machine.board_profiles[board::kGrblHalBoardId].setInt("baud", 115200);
    s.machine.board_profiles["future_board"].set("key", "value"); // A board this build does not know
    const std::string file = (std::filesystem::temp_directory_path() / "breakout_board_settings_test.ini").string();
    CHECK(config::SettingsManager::saveToFile(file, s));
    config::PersistentSettings l;
    CHECK(config::SettingsManager::loadFromFile(file, l));
    CHECK(l.machine.board_id == board::kGrblHalBoardId);
    CHECK(l.machine.board_profiles[board::kGrblHalBoardId].get("address") == "COM7");
    CHECK(l.machine.board_profiles["future_board"].get("key") == "value");
    // A file from 0.4 (no board key) selects the RNR board
    config::PersistentSettings old;
    CHECK(old.machine.board_id == board::kRnrBoardId);
    std::error_code ec;
    std::filesystem::remove(file, ec);
    std::filesystem::remove(file + ".bak", ec);
    std::printf("  -> done\n");
}

// ============================================================================
// What real boards do that the first emulator did not (review of 2026-12-21)
// ============================================================================
struct Board { FakeGrbl::Flavour f; const char* id; const char* name; };
const Board kBoards[] = {
    {FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1"},
    {FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL"},
    {FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC"},
};

bool logHas(Rig& r, const char* text) {
    for (const auto& e : r.c->getBoardLog(0)) if (e.text.find(text) != std::string::npos) return true;
    return false;
}
// The machine is enabled and a jog really moves it
bool jogWorks(Rig& r) {
    if (!r.idle(4000)) return false;
    const double x = r.g->position()[0];
    r.c->jogStep(core::Axis::X, -2.0, 1200.0);
    return waitFor([&] { return near(r.g->position()[0], x - 2.0); }, 4000) && r.idle(4000);
}
// Holds the jog key for a time
void holdJog(Rig& r, double ratio, int for_ms) {
    for (int i = 0; i < for_ms / 25; ++i) {
        r.c->jogStartContinuous(core::Axis::X, true, ratio);
        ms(25);
    }
}

void testLimitAlarmRecovery() {
    std::printf("[Test 16] Limit alarms: the board needs a soft reset, RESET E-STOP makes it...\n");
    for (const auto& b : kBoards) {
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.hard_limits = true; g.time_scale = 2.0; });
        CHECK(r.ready());
        r.c->jogStep(core::Axis::X, 100.0, 1200.0);
        CHECK(waitFor([&] { return r.g->position()[0] > 3.0; }, 3000));
        r.g->pressLimits("X");
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        ms(3000); // Longer than the time after which a silent board counts as lost
        CHECK(r.t().usb_connected);
        CHECK(r.t().state == core::ControllerState::EStop);
        CHECK(r.t().active_fault_message.find("Hard limit") != std::string::npos);
        CHECK(r.t().firmware_state == "Alarm");
        // Nothing else is sent to a board that will not answer
        CHECK(!r.c->sendBoardConsoleLine("$I") || b.f == FakeGrbl::Flavour::GrblHal);
        r.g->pressLimits("");
        const int resets = r.g->resets;
        CHECK(r.c->resetFromEStop());
        CHECK(jogWorks(r));
        CHECK(r.g->resets == resets + 1);
        std::printf("  -> %s: recovered\n", b.name);
    }
    for (const auto& b : kBoards) {
        // Still pressed: the board unlocks and moves both ways without another alarm (seen on a real grblHAL board)
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.setSetting(21, "1"); g.time_scale = 2.0; });
        CHECK(r.ready());
        const auto warned = [&] { return r.t().active_fault_message.find("still pressed (X)") != std::string::npos; };
        CHECK(!warned());
        r.g->pressLimits("X");
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        ms(300);
        CHECK(r.c->resetFromEStop());
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && warned(); }, 3000));
        ms(500);
        CHECK(warned());
        r.g->pressLimits("");
        CHECK(waitFor([&] { return !warned(); }, 2000));
        CHECK(jogWorks(r));
    }
    {
        // Unlock clears the board's alarm, but only RESET E-STOP enables the machine; E-stop during the reset wins
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        r.g->raiseAlarm(1);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.c->unlockBoard());
        CHECK(waitFor([&] { return r.g->currentState() == "Idle"; }, 3000));
        ms(300);
        CHECK(r.t().state == core::ControllerState::EStop);
        r.g->raiseAlarm(1);
        ms(200);
        CHECK(r.c->resetFromEStop());
        r.c->triggerEStop();
        ms(1500);
        CHECK(r.t().state == core::ControllerState::EStop);
        CHECK(r.c->resetFromEStop());
        CHECK(jogWorks(r));
    }
    {
        // The board's own soft limits: a jog is refused (error 15), a move raises ALARM:2
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.setSetting(20, "1"); });
        CHECK(r.ready());
        r.c->jogStep(core::Axis::X, 5.0, 1200.0);
        CHECK(waitFor([&] { return r.t().active_fault_message.find("soft limit") != std::string::npos; }, 2000));
        CHECK(r.idle());
        r.c->executeMdiCommand("G0 X-400");
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.t().active_fault_message.find("machine travel") != std::string::npos);
        CHECK(r.c->resetFromEStop());
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

void testEstopInput() {
    std::printf("[Test 16b] grblHAL's E-stop and motor fault inputs, pressed while running and while connecting...\n");
    {
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        CHECK(r.ready());
        r.g->pressEstop(true);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop && r.t().estop_input_active; }, 2000));
        CHECK(!r.c->resetFromEStop()); // Still pressed
        CHECK(r.t().active_fault_message.find("still active") != std::string::npos);
        r.g->pressEstop(false);
        CHECK(waitFor([&] { return !r.t().estop_input_active; }, 2000));
        CHECK(r.c->resetFromEStop());
        CHECK(jogWorks(r));
        r.g->setMotorFault(true);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        ms(400);
        CHECK(!r.c->resetFromEStop());
        CHECK(r.t().active_fault_message.find("motor fault") != std::string::npos);
        r.g->setMotorFault(false);
        ms(400);
        CHECK(r.c->resetFromEStop());
        CHECK(jogWorks(r));
    }
    {
        // Switched on with the E-stop pressed: identified once it is released
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.pressEstop(true); });
        CHECK(waitFor([&] { return r.t().board_status_text.find("E-stop input") != std::string::npos; }, 5000));
        ms(3000);
        CHECK(r.t().board_connecting && r.t().firmware_version.empty());
        r.g->pressEstop(false);
        CHECK(waitFor([&] { return !r.t().firmware_version.empty(); }, 8000));
        CHECK(r.c->getFirmwareSettings().items.size() > 10);
        CHECK(r.ready());
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

void testStopWhileHoming() {
    std::printf("[Test 17] Stop and E-stop while homing...\n");
    for (const auto& b : kBoards) {
        for (const bool estop : {false, true}) {
            Rig r(b.f, b.id, [](FakeGrbl& g) { g.time_scale = 1.0; g.homing_seconds = 30.0; });
            CHECK(r.ready());
            r.c->homeAllAxes();
            CHECK(waitFor([&] { return r.g->currentState() == "Home"; }, 1000));
            ms(3200); // GRBL 1.1 is silent for longer than a lost board may be
            CHECK(r.t().state == core::ControllerState::Homing);
            const int resets = r.g->resets;
            if (estop) r.c->triggerEStop(); else r.c->stopJob();
            CHECK(waitFor([&] { return r.g->resets == resets + 1 && r.g->currentState() == "Alarm"; }, 500));
            CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 1000));
            ms(300);
            const auto t = r.t();
            CHECK(t.usb_connected && !t.axis_homed[0] && !t.axis_homed[2]);
            if (!estop) CHECK(t.active_fault_message.find("Homing was stopped") != std::string::npos);
            CHECK(!logHas(r, "The board restarted"));
            CHECK(r.c->resetFromEStop());
            CHECK(jogWorks(r));
        }
        std::printf("  -> %s: stopped at once\n", b.name);
    }
    {
        // $H typed in the console
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; g.homing_seconds = 30.0; });
        CHECK(r.ready());
        CHECK(r.c->sendBoardConsoleLine("$H"));
        CHECK(waitFor([&] { return r.g->currentState() == "Home"; }, 1000));
        ms(300);
        r.c->stopJob();
        CHECK(waitFor([&] { return r.g->currentState() == "Alarm"; }, 500));
    }
    std::printf("  -> done\n");
}

void testHomingResults() {
    std::printf("[Test 17b] Failed homing keeps its reason, one homed axis on grblHAL...\n");
    for (const auto& b : kBoards) {
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.homing_fail_code = 9; });
        CHECK(r.ready());
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 3000));
        ms(700);
        const auto t = r.t();
        CHECK(t.active_fault_message.find("did not find the switch") != std::string::npos);
        CHECK(!t.axis_homed[0] && !logHas(r, "The board restarted"));
        r.g->homing_fail_code = 0;
        CHECK(r.c->resetFromEStop());
        CHECK(r.idle());
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().axis_homed[0] && r.t().axis_homed[2]; }, 4000));
    }
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
    CHECK(r.ready());
    r.c->homeAxis(core::Axis::X);
    CHECK(waitFor([&] { return r.t().axis_homed[0]; }, 3000));
    CHECK(r.idle());
    ms(500); // Later reports say H:0,1
    CHECK(r.t().axis_homed[0] && !r.t().axis_homed[1] && !r.t().axis_homed[2]);
    std::printf("  -> done\n");
}

// Farthest X and the arc lines sent by a program
struct ArcRun { double max_x = 0.0; int arcs = 0; };
ArcRun runArcs(const char* program) {
    ArcRun a;
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 10.0; });
    CHECK(r.ready());
    CHECK(r.c->loadGCodeString(program));
    r.c->startJob();
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
    CHECK(r.idle(15000));
    a.max_x = r.g->farthestX();
    CHECK(near(r.g->position()[0], 9.0) && !r.t().board_busy);
    for (const auto& l : r.g->receivedLines()) {
        if (l.find("G2X") != std::string::npos || l.find("G3X") != std::string::npos) ++a.arcs;
    }
    return a;
}

void testTinyArcs() {
    std::printf("[Test 18] Arcs whose end rounds to their start...\n");
    // 0.0004 mm long: as G2 X10 Y0 it would be a full circle to X20
    for (const char* arc : {"G2 X10 Y0.0004 I5 J0 F1200", "G3 X10 Y-0.0004 I5 J0 F1200"}) {
        const auto a = runArcs((std::string("G21 G90\nG0 X10 Y0\n") + arc + "\nG1 X9\n").c_str());
        CHECK(a.max_x < 10.01 && a.arcs == 0);
        if (a.max_x >= 10.01) std::printf("    %s: went to X%.2f\n", arc, a.max_x);
    }
    // Real full circles stay full circles, also where rounding moves the end past the start
    CHECK(near(runArcs("G21 G90\nG0 X10 Y0\nG2 X10 Y0 I5 J0 F1200\nG1 X9\n").max_x, 20.0, 0.01));
    CHECK(near(runArcs("G21 G90\nG0 X10 Y0.0004\nG2 X10 Y0.0006 I5 J0 F1200\nG1 X9\n").max_x, 10.0, 0.05) ||
          near(runArcs("G21 G90\nG0 X10 Y0.0004\nG2 X10 Y0.0003 I5 J0 F1200\nG1 X9\n").max_x, 20.0, 0.01));
    const auto half = runArcs("G21 G90\nG0 X10 Y0\nG2 X20 Y0 I5 J0 F1200\nG1 X9\n");
    CHECK(near(half.max_x, 20.0, 0.01) && half.arcs == 1);
    std::printf("  -> done\n");
}

void useLaser(Rig& r) {
    auto cfg = r.c->getConfig();
    cfg.is_mill = false;
    cfg.operation_mode = core::OperationMode::Laser;
    cfg.laser.chiller_flow_pin = cfg.laser.door_interlock_pin = cfg.laser.laser_fault_pin = 0;
    cfg.thc.enabled = false;
    r.c->applyConfig(cfg);
}

void testLaserPowerChanges() {
    std::printf("[Test 19] Laser: power changes do not stop the motion...\n");
    for (const auto& b : kBoards) {
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.setSetting(32, "1"); });
        useLaser(r);
        CHECK(r.ready());
        // Power per move, a change on a rapid (X6), an arc, and the beam switched off and on
        CHECK(r.c->loadGCodeString("G21 G90\nM4 S100\nG1 X2 F3000\nG1 X4 S200\nG0 X6 S300\nG1 X8\nG2 X12 Y0 I2 J0 S400\n"
                                   "G1 X14 S0\nM5\nG0 X20\nM4 S500\nG1 X22\nM5\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        CHECK(r.idle(15000));
        CHECK(r.g->sync_stops == 0);
        std::vector<FakeGrbl::Cut> cuts; // The emulator splits arcs: moves with the same power joined
        for (const auto& c : r.g->finishedCuts()) {
            if (!cuts.empty() && near(cuts.back().s, c.s)) cuts.back() = c; else cuts.push_back(c);
        }
        const double to[] = {2, 4, 8, 12, 14, 22}, power[] = {100, 200, 300, 400, 0, 500};
        CHECK(cuts.size() == 6);
        bool same = cuts.size() == 6;
        for (size_t i = 0; same && i < 6; ++i) same = near(cuts[i].to[0], to[i]) && near(cuts[i].s, power[i]);
        CHECK(same);
        if (!same) {
            for (const auto& c : cuts) std::printf("    cut to X%.2f with S%.0f\n", c.to[0], c.s);
            for (const auto& l : r.g->receivedLines()) std::printf("    sent: %s\n", l.c_str());
        }
    }
    std::printf("  -> done\n");
}

void testLaserAirPreflow() {
    std::printf("[Test 19b] Laser: the air comes on before the beam...\n");
    for (const bool auto_air : {true, false}) {
        for (const auto& b : kBoards) {
            Rig r(b.f, b.id, [](FakeGrbl& g) { g.setSetting(32, "1"); });
            useLaser(r);
            auto cfg = r.c->getConfig();
            cfg.laser.auto_air_assist = auto_air;
            cfg.laser.air_preflow_s = 0.25f;
            cfg.laser.air_postflow_s = 0.0f; // The air goes off with the beam: every cut starts without it
            r.c->applyConfig(cfg);
            CHECK(r.ready());
            CHECK(r.c->loadGCodeString("G21 G90\nM4 S100\nG1 X2 F3000\nG1 X4 S200\nM5\nG0 X20\nM4 S500\nG1 X22\nM5\nM30\n"));
            const size_t from = r.g->receivedLines().size();
            r.c->startJob();
            CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
            CHECK(r.idle(15000));
            CHECK(near(r.g->position()[0], 22.0));
            // Every time the beam goes on: M8, the wait, then M4. Nothing is added without auto air assist
            const auto lines = r.g->receivedLines();
            int beams = 0, waited = 0, dwells = 0;
            for (size_t i = from; i < lines.size(); ++i) {
                if (lines[i].rfind("G4P0.25", 0) == 0) ++dwells;
                if (lines[i].rfind("M4", 0) != 0) continue;
                ++beams;
                if (i >= from + 2 && lines[i - 1].rfind("G4P0.25", 0) == 0 && lines[i - 2] == "M8") ++waited;
            }
            const bool ok = beams == 2 && waited == (auto_air ? 2 : 0) && dwells == waited;
            CHECK(ok);
            if (!ok) for (size_t i = from; i < lines.size(); ++i) std::printf("    sent: %s\n", lines[i].c_str());
        }
    }
    std::printf("  -> done\n");
}

// Starting at a line, and going on after M0 without M5: a laser needs no spin-up, the beam must not stand still for it
void testLaserStartInTheMiddle() {
    std::printf("[Test 19e] Laser: a start in the middle does not hold the beam on one spot...\n");
    for (const bool dynamic : {false, true}) {
        for (const auto& b : kBoards) {
            for (const int start : {4, 9, 0}) {
                Rig r(b.f, b.id, [](FakeGrbl& g) { g.setSetting(32, "1"); });
                useLaser(r);
                auto cfg = r.c->getConfig();
                cfg.laser.dynamic_power_m4 = dynamic;
                cfg.laser.auto_air_assist = false;
                r.c->applyConfig(cfg);
                CHECK(r.ready());
                CHECK(r.c->loadGCodeString(start == 0 ? "G21 G90\nM3 S500\nG1 X20 F3000\nM0\nG1 X70\nM5\nM30\n"
                                                      : "G21 G90\nM3 S500\nG0 X10\nG1 X20 F3000\nG1 X40\nM5\nG0 X60\nM3\nG0 Y0\nG4 P0.2\nG1 X70\nM5\nM30\n"));
                r.c->setNextGCodeLine(static_cast<size_t>(start));
                const size_t from = r.g->receivedLines().size();
                r.c->startJob();
                CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
                if (start == 0) {
                    CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold; }, 5000));
                    r.c->startJob();
                    CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
                }
                CHECK(r.idle(15000));
                CHECK(near(r.g->position()[0], 70.0));
                const double want = start == 0 ? 0.0 : 0.2; // The G4 of the program
                const auto cuts = r.g->finishedCuts();
                const bool power = !cuts.empty() && std::all_of(cuts.begin(), cuts.end(), [](const auto& c) { return near(c.s, 500.0); });
                CHECK(power);
                const bool ok = power && std::abs(r.g->dwell_beam_s - want) < 0.01;
                CHECK(ok);
                if (ok) continue;
                std::printf("  %s, M%d, start at line %d: %.2f s standing with the beam on, wanted %.2f\n", b.name, dynamic ? 4 : 3,
                            start + 1, r.g->dwell_beam_s, want);
                const auto lines = r.g->receivedLines();
                for (size_t i = from; i < lines.size(); ++i) std::printf("    sent: %s\n", lines[i].c_str());
            }
        }
    }
    std::printf("  -> done\n");
}

// Air Post-Flow Delay: after the last cutting move the air stays on at least this long. The head moves on meanwhile, only
// the rest at the end of a program is waited for
void testLaserAirPostflow() {
    std::printf("[Test 19c] Laser: the air stays on after the beam...\n");
    struct Seen { std::vector<std::string> lines; std::vector<double> tails; core::TelemetrySnapshot end; bool flood = false; };
    auto run = [](Rig& r, const char* gcode, double postflow, bool auto_air = true) {
        useLaser(r);
        auto cfg = r.c->getConfig();
        cfg.laser.auto_air_assist = auto_air;
        cfg.laser.air_preflow_s = 0.2f;
        cfg.laser.air_postflow_s = static_cast<float>(postflow);
        r.c->applyConfig(cfg);
        CHECK(r.ready());
        CHECK(r.c->loadGCodeString(gcode));
        const size_t from = r.g->receivedLines().size(), tails = r.g->airTails().size();
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        CHECK(r.idle(20000));
        Seen s;
        s.lines = r.g->receivedLines();
        s.lines.erase(s.lines.begin(), s.lines.begin() + static_cast<std::ptrdiff_t>(from));
        s.tails = r.g->airTails();
        s.tails.erase(s.tails.begin(), s.tails.begin() + static_cast<std::ptrdiff_t>(tails));
        s.end = r.t();
        s.flood = r.g->flood;
        return s;
    };
    auto count = [](const Seen& s, const std::string& line) { return std::count(s.lines.begin(), s.lines.end(), line); };
    auto check = [](const Seen& s, bool ok, const char* what) {
        CHECK(ok);
        if (ok) return;
        std::printf("    %s; air after the beam:", what);
        for (const double t : s.tails) std::printf(" %.2f s", t);
        std::printf("\n");
        for (const auto& l : s.lines) std::printf("    sent: %s\n", l.c_str());
    };
    auto airOn = [](const Seen& s) { return s.flood && (s.end.outputs_bitmask & core::OutputBit::OUT3_FloodCoolant) != 0; };
    auto airOff = [](const Seen& s) { return !s.flood && (s.end.outputs_bitmask & core::OutputBit::OUT3_FloodCoolant) == 0; };
    for (const auto& b : kBoards) {
        auto setup = [](FakeGrbl& g) { g.setSetting(32, "1"); g.time_scale = 5.0; };
        keepingUp([&] {
            // A short way to the second cut: the air stays on, and nothing is waited for. A way of 1 s to the third: off
            // after it, and the pre-flow comes again. The last cut ends the program: the whole time is waited for
            Rig r(b.f, b.id, setup);
            const auto s = run(r, "G21 G90\nM4 S500\nG1 X5 F3000\nM5\nG0 X7\nM4\nG1 X12\nM5\nG0 X62\nG0 X64\nG0 X66\nM4\nG1 X70\nM5\nM30\n", 0.5);
            check(s, s.tails.size() == 2 && s.tails[0] > 0.49 && s.tails[1] > 0.49 && s.tails[1] < 2.0, "three cuts");
            check(s, count(s, "M8") == 2 && count(s, "G4P0.2") == 2 && count(s, "G4P0.5") == 1 && airOff(s), "three cuts");
            CHECK(near(r.g->position()[0], 70.0));
            std::printf("  %s: air after the beam", b.name);
            for (const double t : s.tails) std::printf(" %.2f s", t);
            std::printf("\n");
        });
        keepingUp([&] {
            // The way home takes longer than the post-flow: no wait at the end, also without M30 and with M5 only there
            Rig r(b.f, b.id, setup);
            const auto s = run(r, "G21 G90\nM4 S500\nG1 X60 F3000\nG0 X0\nM5\n", 0.5);
            check(s, s.tails.size() == 1 && s.tails[0] > 0.49 && count(s, "G4P0.5") == 0 && airOff(s), "way home, no M30");
            // The program has the air on itself and does not end with M30: it stays on
            const auto m8 = run(r, "G21 G90\nM8\nM4 S500\nG1 X5 F3000\nM5\nG0 X60\n", 0.5);
            check(m8, m8.tails.empty() && airOn(m8), "M8 in the program");
            // ...and with M30 it goes off
            const auto m30 = run(r, "G21 G90\nM8\nM4 S500\nG1 X5 F3000\nM5\nM30\n", 0.5);
            check(m30, !m30.tails.empty() && m30.tails.back() > 0.49 && airOff(m30), "M8 and M30 in the program");
            // Without auto air assist nothing is added
            const auto manual = run(r, "G21 G90\nM8\nM4 S500\nG1 X9 F3000\nM5\nM9\nG0 X60\nM30\n", 0.5, false);
            check(manual, manual.tails.size() == 1 && manual.tails[0] < 0.4 && count(manual, "G4P0.5") == 0 && airOff(manual), "auto off");
        });
        keepingUp([&] {
            // Twice the feed on a slow move without the beam: still long enough
            Rig r(b.f, b.id, setup);
            CHECK(r.ready());
            r.c->setFeedOverride(200.0f);
            const auto s = run(r, "G21 G90\nM4 S500\nG1 X5 F600\nM5\nG1 X15\nG0 X16\nG0 X60\nG0 X61\nM30\n", 0.8);
            check(s, s.tails.size() == 1 && s.tails[0] > 0.79 && count(s, "G4P0.8") == 0 && airOff(s), "feed override");
        });
        keepingUp([&] {
            // A long wait at the end: the board is silent about it for seconds and the program still ends well. Stop ends it
            Rig r(b.f, b.id, [](FakeGrbl& g) { g.setSetting(32, "1"); g.time_scale = 1.5; });
            const auto s = run(r, "G21 G90\nM4 S500\nG1 X5 F3000\nM5\nM30\n", 4.0);
            check(s, s.tails.size() == 1 && s.tails[0] > 3.99 && s.tails[0] < 5.0 && airOff(s), "long post-flow");
            CHECK(r.t().active_fault_message.empty());
            CHECK(r.c->loadGCodeString("G21 G90\nM4 S500\nG1 X9 F3000\nM5\nM30\n"));
            r.c->startJob();
            CHECK(waitFor([&] { return r.g->flood && near(r.g->position()[0], 9.0) && !r.g->spindle_on; }, 4000));
            r.c->stopJob();
            CHECK(waitFor([&] { return !r.g->flood; }, 1000));
            CHECK(r.idle(3000));
            CHECK((r.t().outputs_bitmask & core::OutputBit::OUT3_FloodCoolant) == 0);
        });
    }
    keepingUp([&] {
        // The axis speeds are not known: the time on the way is not counted, the air stays on until the end
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, [](FakeGrbl& g) { g.reject_substring = "$$"; g.reject_code = 3; g.time_scale = 5.0; });
        const auto s = run(r, "G21 G90\nM4 S500\nG1 X5 F3000\nM5\nG0 X60\nG0 X61\nM30\n", 0.5);
        check(s, s.tails.size() == 1 && s.tails[0] > 1.49 && count(s, "G4P0.5") == 1 && airOff(s), "unknown axis speeds");
    });
    std::printf("  -> done\n");
}

// M0 / M1: spindle, torch and beam are off on the board while the operator is at the machine (before the fix the app showed
// them off and the board kept them on, also with M5 before M0), and come on again only as the program says
void testProgramStopOutputs() {
    std::printf("[Test 19d] Program stop: spindle, torch, beam and air are off...\n");
    enum class Kind { Mill, Plasma, Laser };
    for (const auto kind : {Kind::Mill, Kind::Plasma, Kind::Laser}) {
        const char* name = kind == Kind::Mill ? "mill" : kind == Kind::Plasma ? "plasma" : "laser";
        for (const auto& b : kBoards) {
            Rig r(b.f, b.id, [&](FakeGrbl& g) { g.time_scale = 5.0; if (kind == Kind::Laser) g.setSetting(32, "1"); });
            if (kind == Kind::Laser) useLaser(r);
            auto cfg = r.c->getConfig();
            cfg.is_mill = kind == Kind::Mill;
            if (kind == Kind::Plasma) cfg.operation_mode = core::OperationMode::Plasma;
            cfg.thc.enabled = false;
            cfg.spindle_ramp_up_s = 0.1;
            cfg.laser.dynamic_power_m4 = false; // M3: the beam would burn at full power where the head stands
            cfg.laser.air_postflow_s = 0.5f;
            r.c->applyConfig(cfg);
            CHECK(r.ready());
            for (const bool m5 : {true, false}) {
                const std::string gcode = std::string("G21 G90\nG0 X0\nM3 S500\nG1 X5 F3000\n") + (m5 ? "M5\n" : "") + "M0\n" +
                                          (m5 ? "G0 X9\nM3\n" : "") + "G1 X20 F3000\nM5\nM30\n";
                CHECK(r.c->loadGCodeString(gcode));
                const size_t starts = r.g->spindleOnAt().size(), tails = r.g->airTails().size();
                r.c->startJob();
                CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold; }, 8000));
                const auto t = r.t();
                const bool off = !r.g->spindle_on && !r.g->flood && (t.outputs_bitmask & 0x0F) == 0 && !t.torch_or_spindle_on;
                CHECK(off);
                CHECK(near(r.g->position()[0], 5.0));
                CHECK(t.active_fault_message.find("Program stop") != std::string::npos);
                if (!off) std::printf("    %s %s: board output %d air %d, app shows %u\n", name, b.name, int(r.g->spindle_on), int(r.g->flood), unsigned(t.outputs_bitmask));
                if (kind == Kind::Laser) CHECK(r.g->airTails().size() == tails + 1 && r.g->airTails().back() > 0.49);
                ms(300);
                CHECK(!r.g->spindle_on);
                r.c->startJob();
                CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 3000));
                CHECK(r.idle(8000));
                CHECK(near(r.g->position()[0], 20.0));
                const auto at = r.g->spindleOnAt();
                const bool again = at.size() == starts + 2 && near(at.back()[0], m5 ? 9.0 : 5.0); // On again where it is needed
                CHECK(again);
                if (!again) {
                    std::printf("    %s %s, %s M5: on at", name, b.name, m5 ? "with" : "without");
                    for (size_t i = starts; i < at.size(); ++i) std::printf(" X%.2f", at[i][0]);
                    std::printf("\n");
                    const auto ls = r.g->receivedLines();
                    for (size_t i = ls.size() > 26 ? ls.size() - 26 : 0; i < ls.size(); ++i) std::printf("    sent: %s\n", ls[i].c_str());
                }
                CHECK(!r.g->spindle_on && !r.g->flood);
            }
        }
    }
    {
        // Flood that the program switched on stays on at the stop
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 5.0; });
        CHECK(r.ready());
        CHECK(r.c->loadGCodeString("G21 G90\nM8\nM3 S500\nG1 X5 F3000\nM0\nG1 X9\nM30\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold; }, 8000));
        CHECK(!r.g->spindle_on && r.g->flood);
        r.c->stopJob();
        CHECK(r.idle(4000));
    }
    std::printf("  -> done\n");
}

void testJogCancel() {
    std::printf("[Test 20] Jog cancel with lines the board has not read yet...\n");
    for (const auto& b : kBoards) {
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.time_scale = 1.0; });
        CHECK(r.ready());
        for (int unread_ms : {50, 75, 100}) { // The cancel must come before the buffered motion ends
            holdJog(r, 0.5, 300);
            r.g->freeze_lines = true; // Lines arrive, the board is too busy to read them
            holdJog(r, 0.5, unread_ms);
            r.c->jogStopAxis(core::Axis::X);
            ms(150);
            r.g->freeze_lines = false;
            CHECK(r.idle(3000));
            // The next command must get through: a new jog
            const double from = r.g->position()[0];
            r.c->jogStep(core::Axis::X, -1.0, 1500.0);
            CHECK(waitFor([&] { return r.g->position()[0] < from - 0.9; }, 2000));
            CHECK(r.idle(3000));
        }
        const double x = r.g->position()[0];
        ms(300);
        CHECK(near(r.g->position()[0], x, 0.001));
        CHECK(r.c->executeMdiCommand("G0 X5"));
        CHECK(waitFor([&] { return near(r.g->position()[0], 5.0); }, 4000));
        CHECK(r.idle(3000));
        // A step jog, stopped before the board has read it
        r.g->freeze_lines = true;
        r.c->jogStep(core::Axis::X, 50.0, 1200.0);
        ms(60);
        r.c->stopJob();
        ms(100);
        r.g->freeze_lines = false;
        CHECK(r.idle(4000));
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

void testSlowJog() {
    std::printf("[Test 20b] A slow jog keeps its speed...\n");
    // 535 mm/min at 5 %: 0.446 mm/s, chunks of 0.0223 mm that are sent as 0.022
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; g.setSetting(110, "535.000"); });
    CHECK(r.ready());
    holdJog(r, 0.05, 1000);
    double x = r.g->position()[0], slowest = 1e9, fastest = 0.0, least_refill = 1e9;
    int kept_up = 0;
    HostWatch host;
    for (int i = 0; i < 6; ++i) {
        host.restart();
        r.g->jog_refill_s = 0.0;
        const auto t0 = std::chrono::steady_clock::now();
        holdJog(r, 0.05, 4000);
        const double now_x = r.g->position()[0];
        const double v = (now_x - x) / std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        least_refill = std::min(least_refill, r.g->jog_refill_s);
        fastest = std::max(fastest, v);
        x = now_x;
        if (host.heldUp()) continue; // Next line too late: the axis had to stop
        ++kept_up;
        slowest = std::min(slowest, v);
    }
    // The jog ran dry because less and less was queued: this shows on a slow computer too
    CHECK(least_refill > 0.15);
    CHECK(fastest < 0.48);
    CHECK(slowest > 0.41);
    std::printf("  -> done (%.3f to %.3f mm/s over 24 s, filled up to %.3f s at least, the computer kept up in %d of 6 parts)\n",
                kept_up ? slowest : 0.0, fastest, least_refill, kept_up);
}

// grblHAL takes about 0.1 s of motion out of its planner in advance: with less than that queued it slows down between
// the jog lines, although the emulator with its even speed shows nothing
void testJogLead() {
    std::printf("[Test 20d] Continuous jogs keep enough motion queued...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    HostWatch host;
    for (const double ratio : {0.05, 0.3, 1.0}) {
        holdJog(r, ratio, 700);
        // The least and the most in every 0.2 s. The least only while the computer keeps up: one that stops the program for
        // 0.1 s uses the reserve up, which is what it is for. The most is what the jog is filled up to at any time
        std::vector<double> least, most;
        for (int i = 0; i < 9 || (least.size() < 5 && i < 40); ++i) {
            host.restart();
            r.g->jog_queue_s = 1e9;
            r.g->jog_refill_s = 0.0;
            holdJog(r, ratio, 200);
            if (!host.heldUp()) least.push_back(r.g->jog_queue_s);
            most.push_back(r.g->jog_refill_s);
        }
        r.c->jogStopAxis(core::Axis::X);
        CHECK(r.idle(3000));
        std::sort(least.begin(), least.end());
        std::sort(most.begin(), most.end());
        const double filled = most[most.size() / 2];
        CHECK(filled > 0.17 && most.back() < 0.4);
        if (least.size() >= 5) CHECK(least[least.size() / 2] > 0.1);
        std::printf("  -> %.0f %%: filled up to %.3f s (%.3f to %.3f)", ratio * 100, filled, most.front(), most.back());
        if (least.empty()) std::printf(", the computer never kept up\n");
        else std::printf(", not below %.3f s (%zu of %zu parts)\n", least[least.size() / 2], least.size(), most.size());
    }
}

// The same hang in a feed hold: Stop frees the board and keeps the position, a pause says what to do
void testHoldHang() {
    std::printf("[Test 20e] A board that hangs in a feed hold...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    for (const bool pause : {false, true}) {
        CHECK(r.c->loadGCodeString("G21 G90\nM3 S500\nG1 X100 F600\n"));
        r.g->hold_hangs = 1;
        const int resets = r.g->resets;
        const double from = r.g->position()[0];
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->position()[0] > from + 2.0; }, 4000));
        if (pause) {
            r.c->pauseJob();
            CHECK(waitFor([&] { return r.t().active_fault_message.find("press Stop") != std::string::npos; }, 3000));
            CHECK(r.t().state == core::ControllerState::PausedHold && r.g->resets == resets);
        }
        r.c->stopJob();
        CHECK(r.idle(3000)); // Before: 10 s, then an alarm
        CHECK(r.g->resets == resets + 1 && !r.g->spindle_on && !r.t().torch_or_spindle_on);
        CHECK(near(r.t().machine_pos_mm[0], r.g->position()[0], 0.01));
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

// Without homing the position of the last exit is kept: the board's own count must not show up first
void testPositionAfterConnect() {
    std::printf("[Test 20f] The saved position right after connecting...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.pos = {50.0, 0.0, 0.0, 0.0}; });
    double wrong = 0.0;
    CHECK(waitFor([&] {
        const auto t = r.t();
        wrong = std::max(wrong, std::abs(t.machine_pos_mm[0]));
        return !t.firmware_version.empty();
    }, 5000));
    for (int i = 0; i < 300; ++i) { wrong = std::max(wrong, std::abs(r.t().machine_pos_mm[0])); ms(1); }
    CHECK(wrong < 0.001);
    std::printf("  -> done\n");
}

// As a real grblHAL board does it: every reset forgets which axes are homed, and only a complete report tells
void testHomingAfterReset() {
    std::printf("[Test 20g] grblHAL forgets its homing at a reset, and may ask for homing first...\n");
    {
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId);
        CHECK(r.ready());
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().axis_homed[0] && r.t().axis_homed[2]; }, 4000));
        CHECK(r.idle(3000));
        // Connecting again without a reset: still homed
        r.c->disconnect();
        CHECK(r.c->connect());
        CHECK(waitFor([&] { return !r.t().firmware_version.empty() && !r.t().board_connecting; }, 5000));
        CHECK(waitFor([&] { return r.t().axis_homed[0]; }, 1000));
        CHECK(r.ready());
        CHECK(r.c->executeMdiCommand("G1 X200 F600"));
        CHECK(waitFor([&] { return r.g->currentState() == "Run"; }, 2000));
        r.c->stopJob(); // Ends with a reset
        CHECK(r.idle(4000));
        CHECK(waitFor([&] { return !r.t().axis_homed[0] && !r.t().axis_homed[2]; }, 1000));
        CHECK(r.t().active_fault_message != "Stopping...");
    }
    {
        // $22 = 5, "Homing on startup required": $X is refused, homing must still be possible
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.setSetting(22, "5"); g.state = "Alarm"; });
        CHECK(r.connected());
        CHECK(r.c->resetFromEStop());
        CHECK(waitFor([&] { return r.t().active_fault_message.find("HOME ALL") != std::string::npos; }, 2000));
        CHECK(r.t().state == core::ControllerState::Idle);
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().axis_homed[0] && r.t().axis_homed[2]; }, 4000));
        CHECK(jogWorks(r));
        // The same after an alarm that needs a reset
        r.g->raiseAlarm(2);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::EStop; }, 2000));
        CHECK(r.c->resetFromEStop());
        CHECK(waitFor([&] { return r.t().active_fault_message.find("HOME ALL") != std::string::npos; }, 3000));
        CHECK(r.t().state == core::ControllerState::Idle && !r.t().axis_homed[0]);
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().axis_homed[0]; }, 4000));
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

// The byte that asks grblHAL for a full report (0x87) starts a macro on FluidNC
void testNoMacroByMistake() {
    std::printf("[Test 20i] FluidNC on a board profile set to grblHAL: no macro is started...\n");
    Rig r(FakeGrbl::Flavour::FluidNC, board::kGrblHalBoardId, [](FakeGrbl& g) { g.quiet_open = true; });
    CHECK(r.ready());
    r.c->triggerEStop();
    ms(500);
    CHECK(r.c->resetFromEStop());
    CHECK(jogWorks(r));
    CHECK(r.g->macros_run == 0);
    std::printf("  -> done\n");
}

// A FluidNC board that was already locked by a limit switch when the app connected: it answers $X with ok and stays locked
void testConnectInCriticalAlarm() {
    std::printf("[Test 20j] FluidNC locked before the app connected: RESET E-STOP resets it...\n");
    Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, [](FakeGrbl& g) { g.quiet_open = true; g.raiseAlarm(1); });
    CHECK(r.connected());
    CHECK(r.t().firmware_version == "FluidNC v4.1.1 (fake)");
    CHECK(r.t().firmware_state == "Alarm");
    const int resets = r.g->resets;
    CHECK(r.c->resetFromEStop());
    CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.t().firmware_state == "Idle"; }, 3000));
    CHECK(r.g->resets == resets + 1);
    CHECK(jogWorks(r));
    // Its E-stop input is known and shown
    r.g->pressEstop(true);
    CHECK(waitFor([&] { return r.t().estop_input_active; }, 2000));
    CHECK(!r.c->resetFromEStop());
    r.g->pressEstop(false);
    CHECK(waitFor([&] { return !r.t().estop_input_active; }, 2000));
    CHECK(r.c->resetFromEStop());
    CHECK(jogWorks(r));
    std::printf("  -> done\n");
}

// An Arduino that is still starting when the app asks its first questions, with another board selected
void testLateStart() {
    std::printf("[Test 20m] A board that starts later than expected...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblHalBoardId, [](FakeGrbl& g) { g.start_ms = 900; });
    CHECK(r.connected());
    ms(300);
    CHECK(r.t().firmware_version.find("1.1h") != std::string::npos);
    CHECK(r.t().active_fault_message.find("grblHAL is selected") != std::string::npos);
    CHECK(r.t().board_status_text.find("restarted") == std::string::npos);
    CHECK(r.ready());
    CHECK(r.t().active_fault_message.empty());
    CHECK(jogWorks(r));
    std::printf("  -> done\n");
}

// Seen on an Arduino Nano: now and then an "ok" gets lost on the way. The line was carried out, and the app goes on
void testLostAnswers() {
    std::printf("[Test 20l] Answers that get lost on the connection...\n");
    for (const auto& k : {std::pair<FakeGrbl::Flavour, const char*>{FakeGrbl::Flavour::Grbl11, board::kGrblBoardId},
                          {FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId}}) {
        Rig r(k.first, k.second, [](FakeGrbl& g) { g.time_scale = 20.0; });
        CHECK(r.ready());
        r.g->lose_ok_every = 1; // The only answer of a jog and of an MDI line
        r.c->jogStep(core::Axis::X, 2.0, 3000.0);
        ms(400);
        r.g->lose_ok_every = 0;
        CHECK(near(r.g->position()[0], 2.0));
        CHECK(r.idle(4000));
        r.g->lose_ok_every = 1;
        CHECK(r.c->executeMdiCommand("G0 X0"));
        ms(400);
        r.g->lose_ok_every = 0;
        CHECK(r.idle(4000));
        CHECK(near(r.g->position()[0], 0.0));
        std::string prog = "G1 F3000\n";
        for (int i = 1; i <= 700; ++i) prog += "G1 X" + std::to_string(i * 0.1) + " Y" + std::to_string(i % 2) + "\n";
        CHECK(r.c->loadGCodeString(prog));
        r.g->oks_lost = 0;
        r.g->lose_ok_every = 47;
        r.c->startJob();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle; }, 30000));
        r.g->lose_ok_every = 0;
        CHECK(r.idle(5000));
        CHECK(r.g->oks_lost >= 14);
        CHECK(near(r.g->position()[0], 70.0));
        if (k.first == FakeGrbl::Flavour::Grbl11) CHECK(!r.g->overflowed); // grblHAL reports a larger buffer
        CHECK(jogWorks(r));
    }
    std::printf("  -> done\n");
}

// Seen on a real FluidNC 4.1.1 board: $110 and the like can only be read, and a jog is shortened at the end of the travel
void testFluidNcRules() {
    std::printf("[Test 20k] FluidNC: read-only $ settings, jogs shortened to the travel...\n");
    Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, [](FakeGrbl& g) { g.setSetting(20, "1"); g.pos = {-6.0, -5.0, -5.0, 0.0}; });
    CHECK(r.ready());
    CHECK(r.c->sendBoardConsoleLine("$110=600"));
    CHECK(waitFor([&] { for (const auto& e : r.c->getBoardLog(0)) if (e.text == "error:162") return true; return false; }, 2000));
    CHECK(r.idle(2000));
    r.c->jogStep(core::Axis::X, 500.0, 3000.0);
    CHECK(waitFor([&] { return near(r.g->position()[0], 0.0); }, 5000));
    CHECK(r.idle(3000));
    CHECK(r.t().state == core::ControllerState::Idle);
    holdJog(r, 1.0, 600); // Held against the end: nothing moves, nothing is refused, and the way back works
    r.c->jogStopAxis(core::Axis::X);
    CHECK(r.idle(3000));
    CHECK(jogWorks(r));
    std::printf("  -> done\n");
}

// A jog key held at the end of the travel: the board refuses lines (error 15), the app must not repeat them
void testJogTravelEnd() {
    std::printf("[Test 20h] A jog held at the end of the travel...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) {
        g.time_scale = 1.0; g.setSetting(20, "1"); g.setSetting(110, "1200.000"); g.pos = {-6.0, -5.0, -5.0, 0.0};
    });
    CHECK(r.ready());
    holdJog(r, 1.0, 2500);
    CHECK(r.t().active_fault_message.find("soft limit") != std::string::npos);
    const double x = r.g->position()[0];
    CHECK(x <= 0.001 && x > -1.5); // Up to the limit, less than one more jog line (20 mm/s x 0.05 s) away
    size_t errors = 0;
    for (const auto& e : r.c->getBoardLog(0)) if (e.text == "error:15") ++errors;
    CHECK(errors >= 1 && errors <= 8);
    // The other direction works at once, and the first one after the key was released
    for (int i = 0; i < 40; ++i) { r.c->jogStartContinuous(core::Axis::X, false, 1.0); ms(25); }
    r.c->jogStopAxis(core::Axis::X);
    CHECK(r.idle(3000));
    CHECK(r.g->position()[0] < x - 5.0);
    keepingUp([&] {
        const double back = r.g->position()[0];
        holdJog(r, 1.0, 200);
        r.c->jogStopAxis(core::Axis::X);
        CHECK(r.idle(3000));
        CHECK(r.g->position()[0] > back + 1.0);
    });
    std::printf("  -> stopped at X%.3f, %zu refused lines\n", x, errors);
}

// Seen on a real grblHAL board with $120 = 10: a cancelled jog can stay in state "Jog" at rest until a reset
void testJogHang() {
    std::printf("[Test 20c] A board that hangs while stopping a jog...\n");
    Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.time_scale = 1.0; });
    CHECK(r.ready());
    for (const bool step : {false, true}) {
        CHECK(r.c->executeMdiCommand("M3 S500"));
        CHECK(waitFor([&] { return r.g->spindle_on && r.t().torch_or_spindle_on; }, 2000));
        CHECK(r.idle(3000));
        r.g->jog_hangs = 1;
        const int resets = r.g->resets;
        if (step) {
            r.c->jogStep(core::Axis::X, 20.0, 600.0);
            ms(300);
            r.c->stopJob();
        } else {
            holdJog(r, 0.5, 200);
            r.c->jogStopAxis(core::Axis::X);
        }
        CHECK(waitFor([&] { return r.g->resets == resets + 1; }, 3000));
        const double x = r.g->position()[0];
        CHECK(r.idle(3000)); // Not in E-stop: the axes stood still
        CHECK(near(r.g->position()[0], x, 0.001) && near(r.t().machine_pos_mm[0], x, 0.01));
        CHECK(!r.g->spindle_on && !r.t().torch_or_spindle_on); // Off, and it stays off
        CHECK(r.t().active_fault_message.find("hung") != std::string::npos);
        CHECK(!logHas(r, "The board restarted"));
        CHECK(jogWorks(r));
        CHECK(r.g->resets == resets + 1 && !r.g->spindle_on);
    }
    // Connecting to a board that already hangs
    r.g->jog_hangs = 1;
    for (const char* text : {"$J=G91G21X20F600\n", "\x85"}) {
        r.g->write(reinterpret_cast<const uint8_t*>(text), std::strlen(text));
        ms(200);
    }
    r.c->disconnect();
    ms(300);
    CHECK(r.g->currentState() == "Jog");
    CHECK(r.c->connect());
    CHECK(waitFor([&] { return !r.t().firmware_version.empty() && !r.t().board_connecting; }, 9000));
    CHECK(r.ready());
    CHECK(jogWorks(r));
    std::printf("  -> done\n");
}
void testRapidOverride() {
    std::printf("[Test 21] Rapid override after Stop, and changed on the board...\n");
    Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [](FakeGrbl& g) { g.time_scale = 4.0; });
    CHECK(r.ready());
    r.c->setRapidOverride(25.0f);
    CHECK(waitFor([&] { return r.g->rapid_ov == 25; }, 2000));
    ms(1300);
    CHECK(r.c->executeMdiCommand("G1 X200 F600"));
    CHECK(waitFor([&] { return r.g->position()[0] > 1.0; }, 3000));
    const int resets = r.g->resets;
    r.c->stopJob(); // The reset puts the board back to 100 %
    CHECK(r.idle());
    CHECK(r.g->resets == resets + 1);
    CHECK(waitFor([&] { return r.g->rapid_ov == 25 && near(r.t().rapid_override_pct, 25.0); }, 2000));
    // The board's own buttons win, and the app can go back to the earlier value
    ms(1300);
    { const uint8_t c = 0x95; r.g->write(&c, 1); }
    ms(1500);
    CHECK(r.g->rapid_ov == 100 && near(r.t().rapid_override_pct, 100.0));
    r.c->setRapidOverride(25.0f);
    CHECK(waitFor([&] { return r.g->rapid_ov == 25; }, 2000));
    std::printf("  -> done\n");
}

void testFirmwareDetails() {
    std::printf("[Test 22] $S on FluidNC, line length, grblHAL without legacy commands, laser mode on a mill...\n");
    {
        Rig r(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        CHECK(r.ready());
        r.c->requestFirmwareSettings();
        CHECK(waitFor([&] { return r.c->getFirmwareSettings().yaml && !r.t().board_busy; }, 3000));
        const size_t n = r.c->getFirmwareSettings().items.size();
        CHECK(n > 0);
        CHECK(r.c->sendBoardConsoleLine("$S"));
        CHECK(waitFor([&] { return logHas(r, "$Config/Filename"); }, 2000));
        ms(300);
        CHECK(r.c->getFirmwareSettings().items.size() == n);
    }
    {
        // The longest line GRBL 1.1 takes has 79 characters
        CHECK(board::grbl::defaultProfile(board::grbl::Flavour::Grbl11).max_line_chars == 79);
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        CHECK(r.c->sendBoardConsoleLine("G4P0" + std::string(75, '0')));
        ms(300);
        CHECK(!logHas(r, "error:11"));
        CHECK(r.c->sendBoardConsoleLine("G4P0" + std::string(76, '0')));
        CHECK(waitFor([&] { return logHas(r, "error:11"); }, 2000));
    }
    {
        // RT-: ? ! ~ after a $ command are text. Homing polls the status for a second, the next command must be intact
        Rig r(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, [](FakeGrbl& g) { g.legacy_rt = false; g.time_scale = 1.0; });
        CHECK(r.ready());
        CHECK(r.c->getFirmwareSettings().items.size() > 10);
        r.c->homeAllAxes();
        CHECK(waitFor([&] { return r.t().axis_homed[0]; }, 4000));
        CHECK(r.idle());
        CHECK(r.c->executeMdiCommand("G0 X-3"));
        CHECK(waitFor([&] { return near(r.g->position()[0], -3.0); }, 3000));
        CHECK(!logHas(r, "error:"));
        CHECK(!r.g->sawLineContaining("?"));
        const auto caps = r.c->getBoardCapabilities();
        std::string t_label;
        for (const auto& p : caps.io) if (p.status_letter == 'T') t_label = p.label;
        CHECK(t_label == "Optional stop");
    }
    for (const bool laser_mode : {true, false}) {
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, [&](FakeGrbl& g) { g.setSetting(32, laser_mode ? "1" : "0"); });
        CHECK(r.ready());
        CHECK(r.c->loadGCodeString("G0 X5\nM3 S1000\nG1 X10 F600\nM5\n"));
        const auto check = r.c->getProgramCheck();
        CHECK(check && hasIssue(*check, core::ProgramIssueKind::Warning, "laser mode ($32 = 1)") == laser_mode);
    }
    std::printf("  -> done\n");
}

void testBoardButtons() {
    std::printf("[Test 23] Door, feed hold and cycle start buttons on the board during a job...\n");
    for (const auto& b : kBoards) {
        Rig r(b.f, b.id, [](FakeGrbl& g) { g.time_scale = 4.0; });
        CHECK(r.ready());
        CHECK(r.c->loadGCodeString("G1 X60 F600\nG1 X0\n"));
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->position()[0] > 2.0; }, 4000));
        r.g->pressFeedHold();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold && r.g->currentState() == "Hold:0"; }, 2000));
        ms(300);
        r.g->pressCycleStart();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::RunningGCode; }, 2000));
        ms(300);
        r.g->openDoor(true);
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::PausedHold; }, 2000));
        CHECK(r.t().active_fault_message.find("Door") != std::string::npos);
        const double x = r.g->position()[0];
        ms(300);
        CHECK(near(r.g->position()[0], x, 0.001));
        r.g->openDoor(false);
        ms(300);
        r.c->startJob();
        CHECK(waitFor([&] { return std::abs(r.g->position()[0] - x) > 1.0; }, 3000));
        CHECK(r.idle(15000));
        CHECK(near(r.g->position()[0], 0.0));

        // Feed Hold in the program, the button on the machine to go on: the rest of the program was never sent
        std::string text;
        for (int i = 1; i <= 80; ++i) text += "G1 X" + std::to_string(i % 2 ? 6 : 0) + " F3000\n";
        CHECK(r.c->loadGCodeString(text));
        r.g->time_scale = 20.0;
        r.c->startJob();
        CHECK(waitFor([&] { return r.g->position()[0] > 2.0; }, 4000));
        r.c->pauseJob();
        CHECK(waitFor([&] { return r.g->currentState() == "Hold:0"; }, 2000));
        ms(250);
        CHECK(r.t().state == core::ControllerState::PausedHold);
        r.g->pressCycleStart();
        CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->finishedCuts().size() >= 82; }, 15000));
        CHECK(r.t().active_segment_index == r.t().total_segments);
    }
    {
        // Feed Hold in the moment a program ends or comes to a tool change: the board was left in Hold, the retract waited for
        // ever and the next Cycle Start was refused
        Rig r(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        CHECK(r.ready());
        auto cfg = r.c->getConfig();
        cfg.tool_change.mode = core::ToolChangeMode::ManualPrompt;
        r.c->applyConfig(cfg);
        int held = 0;
        for (int i = 0; i < 24; ++i) {
            const bool change = i % 2 != 0;
            CHECK(r.idle());
            CHECK(r.c->loadGCodeString(std::string("G21 G90\nG0 X0\nG1 X4 F3000\n") + (change ? "T3 M6\nG1 X6\nM30\n" : "M30\n")));
            r.c->startJob();
            CHECK(waitFor([&] { return near(r.g->position()[0], 4.0); }, 4000));
            ms(i * 5);
            const auto before = r.t().state;
            r.c->pauseJob();
            if (before == core::ControllerState::RunningGCode && r.t().state == core::ControllerState::PausedHold) {
                ++held;
                ms(150);
                CHECK(r.t().state == core::ControllerState::PausedHold && r.g->currentState() == "Hold:0");
                r.c->startJob();
            }
            if (change) {
                CHECK(waitFor([&] { return r.t().state == core::ControllerState::ToolChangeHold && r.g->currentState() == "Idle"; }, 5000));
                r.c->startJob();
            }
            CHECK(waitFor([&] { return r.t().state == core::ControllerState::Idle && r.g->currentState() == "Idle"; }, 5000));
            CHECK(near(r.g->position()[0], change ? 6.0 : 4.0));
        }
        CHECK(held > 3);
    }
    std::printf("  -> done\n");
}

} // namespace

// board_tests                all tests
// board_tests --part 2/4     every 4th test, starting with the 2nd: the parts can run at the same time
int main(int argc, char** argv) {
    core::MachineController::setHardwareAccessEnabled(false);
    size_t part = 1, parts = 1;
    if (argc > 1 && std::string(argv[1]) == "plasma") {
        testBoardThc();
        testTouchOffBeforePierce();
        std::printf("%d of %d plasma checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "stop") {
        testProgramStopOutputs();
        std::printf("%d of %d program stop checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "tool") {
        testTypedToolChange(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1");
        testTypedToolChange(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL");
        testTypedToolChange(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC");
        testToolChangeModes();
        std::printf("%d of %d tool change checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "surface") {
        testHeightMap(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId);
        testHeightMap(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId);
        std::printf("%d of %d height map checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "probing") {
        testProbingScripts(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1");
        testProbingScripts(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL");
        testProbingScripts(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC");
        std::printf("%d of %d probing checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "buttons") {
        testBoardButtons();
        std::printf("%d of %d button checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "start") {
        testProgramStart();
        std::printf("%d of %d program start checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "laser") {
        testLaserPowerChanges();
        testLaserAirPreflow();
        testLaserAirPostflow();
        testLaserStartInTheMiddle();
        std::printf("%d of %d laser checks failed\n", g_failures, g_checks);
        return g_failures ? 1 : 0;
    }
    if (argc > 2 && std::string(argv[1]) == "--part") {
        if (std::sscanf(argv[2], "%zu/%zu", &part, &parts) != 2 || part < 1 || part > parts) {
            std::printf("Usage: board_tests [--part N/M | plasma | laser | stop | tool | start]\n");
            return 2;
        }
    }
    std::printf("====================================================\n");
    std::printf("BOARD TESTS (GRBL 1.1, grblHAL, FluidNC on FakeGrbl)\n");
    std::printf("====================================================\n");
    const std::function<void()> tests[] = {
        testMessages,
        testEmitter,
        [] { testConnect(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1"); },
        [] { testConnect(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL"); },
        [] { testConnect(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC"); },
        testManualControl,
        testJogSpeedChange,
        testHomingAndProbing,
        testEndStopCheck,
        testProbingSequences,
        [] { testProbingScripts(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1"); },
        [] { testProbingScripts(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL"); },
        [] { testProbingScripts(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC"); },
        [] { testHeightMap(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId); },
        testJob,
        [] { testTypedToolChange(FakeGrbl::Flavour::Grbl11, board::kGrblBoardId, "GRBL 1.1"); },
        [] { testTypedToolChange(FakeGrbl::Flavour::GrblHal, board::kGrblHalBoardId, "grblHAL"); },
        [] { testTypedToolChange(FakeGrbl::Flavour::FluidNC, board::kFluidNcBoardId, "FluidNC"); },
        testToolChangeModes,
        testProgramStart,
        testMachineCoordinateJob,
        testLineTracking,
        testArcs,
        testLaserS0,
        testBoardThc,
        testTouchOffBeforePierce,
        testHoldStopEstop,
        testErrorsAndRestart,
        testSettingsAndConsole,
        testStepsCalibration,
        testFlowControl,
        testSettingsFile,
        testFourthAxis,
        testBoardTexts,
        testEstopWhileConnecting,
        testBoardChecks,
        testBoardReport,
        testLimitAlarmRecovery,
        testEstopInput,
        testStopWhileHoming,
        testHomingResults,
        testTinyArcs,
        testLaserPowerChanges,
        testLaserAirPreflow,
        testLaserAirPostflow,
        testLaserStartInTheMiddle,
        testProgramStopOutputs,
        testJogCancel,
        testSlowJog,
        testJogHang,
        testJogLead,
        testHoldHang,
        testPositionAfterConnect,
        testHomingAfterReset,
        testNoMacroByMistake,
        testConnectInCriticalAlarm,
        testFluidNcRules,
        testLostAnswers,
        testLateStart,
        testJogTravelEnd,
        testRapidOverride,
        testFirmwareDetails,
        testBoardButtons,
    };
    for (size_t i = part - 1; i < std::size(tests); i += parts) tests[i]();
    std::printf("====================================================\n");
    if (g_failures == 0) {
        std::printf("ALL BOARD TESTS PASSED (%d checks)\n", g_checks);
        return 0;
    }
    std::printf("%d OF %d CHECKS FAILED\n", g_failures, g_checks);
    return 1;
}
