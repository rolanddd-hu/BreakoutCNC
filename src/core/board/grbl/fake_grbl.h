#pragma once
// FakeGrbl: an in-process GRBL-family board behind transport::IByteStream, for unit tests and the apps' --fake-board mode
// (GRBL_FAMILY_PLAN.md section 16). It simulates the receive buffer (character counting is checked), a planner
// queue, motion at constant speed on a sped-up clock (feed holds and jog cancels decelerate), status reports, real-time
// commands, homing, probing, jogging, alarms, settings and the three flavours' identification. Not a complete GRBL.
//
// Behaviour that decides whether the app works on a real board, as in the firmware sources (gnea/grbl, grblHAL/core,
// bdring/FluidNC):
// - Critical alarms (hard / soft limit; grblHAL also E-stop input and motor fault) end only with a soft reset. GRBL 1.1
//   is silent until then, grblHAL answers status requests only, FluidNC accepts $X without effect.
// - While homing a feed hold is ignored, and GRBL 1.1 does not answer at all. A soft reset gives ALARM:6. A failed
//   homing cycle gives ALARM:8 / 9 and resets the board.
// - A soft reset sets the overrides back to 100 %.
// - A jog cancel drops lines not read yet: grblHAL without an ok, FluidNC with one, GRBL 1.1 runs them.
// - A new spindle speed stops the motion first, except on a feed move in laser mode ($32 = 1).
// - A held board reads no lines. GRBL 1.1 refuses lines of more than 79 characters.
#include "core/transport/byte_stream.h"
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <array>
#include <cctype>
#include <thread>

namespace rnr::test {

class FakeGrbl {
public:
    enum class Flavour { Grbl11, GrblHal, FluidNC };
    using Clock = std::chrono::steady_clock;

    explicit FakeGrbl(Flavour f = Flavour::Grbl11) : flavour_(f) {
        settings_ = {{0, "10"}, {1, "25"}, {2, "0"}, {3, "0"}, {4, "0"}, {5, "0"}, {6, "0"}, {10, "1"}, {11, "0.010"},
                     {12, "0.002"}, {13, "0"}, {20, "0"}, {21, "0"}, {22, "1"}, {23, "0"}, {24, "25.000"},
                     {25, "500.000"}, {26, "250"}, {27, "1.000"}, {30, "1000"}, {31, "0"}, {32, "0"},
                     {100, "250.000"}, {101, "250.000"}, {102, "250.000"}, {110, "3000.000"}, {111, "3000.000"},
                     {112, "1500.000"}, {120, "500.000"}, {121, "500.000"}, {122, "300.000"}, {130, "300.000"},
                     {131, "300.000"}, {132, "100.000"}};
        if (f == Flavour::GrblHal) {
            settings_.insert({{17, "0"}, {18, "0"}, {19, "0"}, {341, "0"}, {342, "30.0"}, {343, "25.0"},
                              {344, "200.0"}, {345, "200.0"}});
        }
    }
    // Call before connecting: adds the A axis settings when axes == 4
    void useAxes(int n) {
        std::lock_guard<std::mutex> l(m_);
        axes = n;
        if (n >= 4) {
            settings_[103] = "40.000";
            settings_[113] = "7200.000";
            settings_[123] = "300.000";
            settings_[133] = "360.000";
        }
    }

    // ---- Test controls ----
    double time_scale = 20.0;          // Simulated seconds per real second
    size_t rx_size = 128;              // Receive buffer (bytes)
    size_t planner_blocks = 15;
    double probe_contact_z = NAN;      // Machine Z where a downward probe touches (NaN = never)
    // A round hole in machine X / Y: the probe touches its wall at this radius from the centre (NaN = no hole)
    double probe_hole_x = NAN, probe_hole_y = NAN, probe_hole_radius = NAN;
    std::function<bool(const std::array<double, 4>&)> solid; // Set before connecting: any other shape, the tip touches it here
    std::atomic<int> crashes{0};       // Drove into it in a move that is not a probe move
    std::string reject_substring;      // A line containing this is answered with reject_code
    int    reject_code = 20;
    bool   silent = false;             // Stop answering entirely
    int    lose_ok_every = 0;          // Every so many "ok" answers get lost on the way (0: none)
    int    oks_lost = 0;
    bool   freeze_lines = false;       // Lines stay unread in the receive buffer (a slow network, a busy board)
    int    jog_hangs = 0;              // The next N cancelled jogs end at rest but stay in state Jog until a reset
    int    hold_hangs = 0;             // The next N feed holds end at rest but stay in Hold:1 until a reset
    double jog_queue_s = 1e9;          // Smallest time of motion that was queued while jogging (settable)
    double jog_refill_s = 0.0;         // Largest one: what the application fills it up to (settable)
    double homing_seconds = 1.0;       // Simulated duration of a homing cycle
    int    homing_fail_code = 0;       // Homing ends with this alarm (8: switch does not release, 9: not found)
    bool   legacy_rt = true;           // grblHAL "RT+". false ("RT-"): ? ! ~ after an unread $ line are plain text
    // grblHAL plasma plugin (GrblHal flavour only): Arc OK after M3, |THC: in the status, $350-$369
    bool   plasma_plugin = false;
    int    plasma_mode = 2;            // $350: 0 off, 1 voltage, 2 up/down, 3 arc ok
    int    arc_failures = 0;           // The next N torch starts fail ([MSG:arc failed] and a feed hold)
    double arc_voltage = 118.5;
    double thc_z_drift_mm = 0.0;       // How far height control moves Z during a cut (reported MPos only)
    std::array<double, 4> g54{0.0, 0.0, 0.0, 0.0};
    int    start_ms = 0;               // Time from opening the port to the welcome line (an Arduino's boot loader: 1500)
    bool   quiet_open = false;         // Opening the port does not restart the board: no welcome line (ESP32 boards)
    std::string limit_pin_x = "'gpio.5:low:pu'"; // FluidNC: in its configuration ($CD)
    int    macros_run = 0;             // FluidNC: macros started with a real-time byte
    std::string limit_pins;            // Pressed limit switches (Pn: letters). Set it with pressLimits()
    std::string limit_noise;           // Letters that only the next status report shows. Set it with noiseOnLimits()
    bool   hard_limits = false;        // A press outside an alarm and homing: ALARM:1 (also switched on by $21)
    int    axes = 3;                   // 4: an A axis (grblHAL and FluidNC; GRBL 1.1 stays at 3)

    // ---- Observations ----
    bool   overflowed = false;         // The sender put more than rx_size bytes in the receive buffer
    size_t max_rx_used = 0;
    std::vector<std::string> received; // Every complete line received
    std::array<double, 4> pos{0.0, 0.0, 0.0, 0.0};
    double max_x = 0.0;                // Farthest X of all moves
    std::string state = "Idle";
    bool   spindle_on = false, spindle_ccw = false, flood = false, mist = false;
    bool   arc_ok = false;
    int    torch_starts = 0;
    std::vector<std::array<double, 4>> spindle_on_at; // Machine position at every M3 / M4 that switched it on
    double spindle_s = 0.0;
    int    feed_ov = 100, rapid_ov = 100, spindle_ov = 100;
    int    resets = 0;
    int    sync_stops = 0;             // Spindle speed changes that made the motion stop first
    struct Cut { std::array<double, 4> to; double s; };
    std::vector<Cut> cuts;             // Finished feed moves (the first 10000) and the S they ran with
    std::vector<double> air_tails;     // Every M9 that ended the flood: simulated seconds since the last cutting move

    double farthestX() {
        std::lock_guard<std::mutex> l(m_);
        return max_x;
    }
    std::array<double, 4> position() {
        std::lock_guard<std::mutex> l(m_);
        advance(); // Where it is now, not where it was when the application last read from it
        return pos;
    }
    std::string currentState() {
        std::lock_guard<std::mutex> l(m_);
        return state;
    }
    std::vector<std::array<double, 4>> spindleOnAt() {
        std::lock_guard<std::mutex> l(m_);
        return spindle_on_at;
    }
    std::vector<std::string> receivedLines() {
        std::lock_guard<std::mutex> l(m_);
        return received;
    }
    bool sawLineContaining(const std::string& s) {
        std::lock_guard<std::mutex> l(m_);
        for (const auto& r : received) {
            if (r.find(s) != std::string::npos) return true;
        }
        return false;
    }
    double dwell_beam_s = 0.0; // Seconds of G4 with spindle, torch or beam on
    std::vector<double> airTails() {
        std::lock_guard<std::mutex> l(m_);
        return air_tails;
    }
    std::vector<Cut> finishedCuts() {
        std::lock_guard<std::mutex> l(m_);
        return cuts;
    }
    // What the switches and buttons on the machine do now
    struct Inputs { std::string limits; bool estop, motor_fault, door, probe; };
    Inputs inputs() {
        std::lock_guard<std::mutex> l(m_);
        return {limit_pins, estop_, motor_fault_, door_, probe_touch_};
    }
    Flavour flavour() const { return flavour_; }
    size_t axisCount() const { return (flavour_ != Flavour::Grbl11 && axes >= 4) ? 4 : 3; }
    // Lines containing this text are answered with reject_code ("" = none)
    void rejectLines(const std::string& text) {
        std::lock_guard<std::mutex> l(m_);
        reject_substring = text;
    }
    // Presses the limit switches of these axes ("X", "XZ", "" = all released)
    void pressLimits(const std::string& letters) {
        std::lock_guard<std::mutex> l(m_);
        limit_pins = letters;
        if ((hard_limits || number(21) != 0) && !letters.empty() && state != "Alarm" && state != "Home") alarm(1);
    }
    // A disturbance on the wires of these switches, over before the report after the next
    void noiseOnLimits(const std::string& letters) {
        std::lock_guard<std::mutex> l(m_);
        limit_noise = letters;
    }
    bool noiseReported() {
        std::lock_guard<std::mutex> l(m_);
        return limit_noise.empty();
    }
    // grblHAL's E-stop and motor fault inputs: nothing works until they are released and the board was reset
    void pressEstop(bool on) {
        std::lock_guard<std::mutex> l(m_);
        estop_ = on;
        if (on && flavour_ == Flavour::GrblHal) alarm(10);
    }
    void setMotorFault(bool on) {
        std::lock_guard<std::mutex> l(m_);
        motor_fault_ = on;
        if (on && flavour_ == Flavour::GrblHal) alarm(17);
    }
    // Opening stops the motion (Door:1); after closing (Door:0) Cycle Start continues it
    void openDoor(bool open) {
        std::lock_guard<std::mutex> l(m_);
        door_ = open;
        if (state == "Alarm") return;
        if (!open) {
            if (state == "Door:1") state = "Door:0";
        } else if (state == "Home") {
            endHoming(7);
        } else {
            cancelJogNow();
            state = "Door:1";
        }
    }
    void touchProbe(bool on) {
        std::lock_guard<std::mutex> l(m_);
        probe_touch_ = on;
    }
    // The feed hold and cycle start buttons wired to the board
    void pressFeedHold() {
        std::lock_guard<std::mutex> l(m_);
        if (!locked_) feedHold();
    }
    void pressCycleStart() {
        std::lock_guard<std::mutex> l(m_);
        if (!locked_) cycleStart();
    }
    void raiseAlarm(int code) {
        std::lock_guard<std::mutex> l(m_);
        alarm(code);
    }
    // Power off and on, or the reset button on the board
    void restart() {
        std::lock_guard<std::mutex> l(m_);
        doReset(false);
        pos = {0.0, 0.0, 0.0};
    }
    void setSetting(int n, const std::string& v) {
        std::lock_guard<std::mutex> l(m_);
        settings_[n] = v;
    }
    std::string setting(int n) {
        std::lock_guard<std::mutex> l(m_);
        return settings_[n];
    }

    // ---- Stream side ----
    void onOpen() {
        std::lock_guard<std::mutex> l(m_);
        last_ = Clock::now();
        starting_until_ = last_ + std::chrono::milliseconds(start_ms);
        started_ = start_ms <= 0;
        if (started_) start();
    }
private:
    void start() {
        started_ = true;
        if (flavour_ == Flavour::Grbl11) locked_ = false; // Opening the port resets an Arduino
        if (locked_) return; // Still waiting for a reset: no welcome line
        if (quiet_open && flavour_ != Flavour::Grbl11) return;
        out(welcome());
        if (flavour_ == Flavour::Grbl11 && settings_[22] == "1") {
            state = "Alarm";
            out("[MSG:'$H'|'$X' to unlock]");
        }
        if (inputAlarm() != 0) alarm(inputAlarm()); // Switched on with the E-stop pressed
    }
public:

    void write(const uint8_t* d, size_t n) {
        std::lock_guard<std::mutex> l(m_);
        if (!started_) return; // The boot loader takes no G-code
        advance();
        for (size_t i = 0; i < n; ++i) {
            const uint8_t c = d[i];
            if (handleRealtime(c)) continue;
            if (c == '\n') {
                if (!partial_.empty() && partial_.back() == '\r') partial_.pop_back();
                received.push_back(partial_);
                input_.push_back(partial_);
                partial_.clear();
                continue;
            }
            partial_.push_back(static_cast<char>(c));
        }
        recountRx();
        process();
    }

    long read(uint8_t* buf, size_t max, uint32_t timeout_ms) {
        const auto until = Clock::now() + std::chrono::milliseconds(timeout_ms);
        while (true) {
            {
                std::lock_guard<std::mutex> l(m_);
                if (!started_ && Clock::now() >= starting_until_) start();
                advance();
                process();
                if (!outbuf_.empty() && !silent) {
                    const size_t n = std::min(max, outbuf_.size());
                    std::memcpy(buf, outbuf_.data(), n);
                    outbuf_.erase(0, n);
                    return static_cast<long>(n);
                }
                if (silent) outbuf_.clear();
            }
            if (Clock::now() >= until) return 0;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

private:
    static constexpr const char* kHalGroups[] = {
        "[SETTINGGROUP:0|0|Root]",
        "[SETTINGGROUP:1|0|General]",
        "[SETTINGGROUP:2|0|Control signals]",
        "[SETTINGGROUP:3|0|Limits]",
        "[SETTINGGROUP:5|0|Coolant]",
        "[SETTINGGROUP:6|0|Spindle]",
        "[SETTINGGROUP:9|0|Tool change]",
        "[SETTINGGROUP:11|0|Homing]",
        "[SETTINGGROUP:12|0|Probing]",
        "[SETTINGGROUP:13|0|Parking/Safety door]",
        "[SETTINGGROUP:14|0|Jogging]",
        "[SETTINGGROUP:18|0|Aux ports]",
        "[SETTINGGROUP:35|0|Stepper]",
        "[SETTINGGROUP:42|0|MPG/Pendant]",
        "[SETTINGGROUP:43|0|Axis]",
        "[SETTINGGROUP:44|43|X-axis]",
        "[SETTINGGROUP:45|43|Y-axis]",
        "[SETTINGGROUP:46|43|Z-axis]",
        "[SETTINGGROUP:47|43|A-axis]",
    };
    static constexpr const char* kHalSettings[] = {
        "[SETTING:0|35|Step pulse time|microseconds|6|#0.0|2.0||0|0]",
        "[SETTING:1|35|Step idle delay|milliseconds|5|####0||65535|0|0]",
        "[SETTING:2|35|Step pulse invert||4||||0|0]",
        "[SETTING:3|35|Step direction invert||4||||0|0]",
        "[SETTING:4|35|Invert stepper enable output(s)||4||||0|0]",
        "[SETTING:5|3|Invert limit inputs||4||||0|0]",
        "[SETTING:6|12|Invert probe inputs||1|Probe|||0|0]",
        "[SETTING:10|1|Status report options||1|Position in machine coordinate,Buffer state,Line numbers,Feed & speed,Pin state,Work coordinate offset,Overrides,Probe coordinates,Buffer sync on WCO change,Parser state,Alarm substatus,Run substatus,Enable when homing,Distance-to-go,Extended|||0|0]",
        "[SETTING:11|1|Junction deviation|mm|6|#####0.000|||0|0]",
        "[SETTING:12|1|Arc tolerance|mm|6|#####0.000|||0|0]",
        "[SETTING:13|1|Report in inches||0||||0|0]",
        "[SETTING:17|2|Pullup disable control inputs||1|N/A,Feed hold,Cycle start,N/A,N/A,N/A,EStop|||0|0]",
        "[SETTING:18|3|Pullup disable limit inputs||4||||0|0]",
        "[SETTING:19|12|Pullup disable probe inputs||1|Probe|||0|0]",
        "[SETTING:20|3|Soft limits enable||0||||0|0]",
        "[SETTING:21|3|Hard limits enable||2|Enable,Strict mode,Disable for rotary axes|||0|0]",
        "[SETTING:22|11|Homing cycle||2|Enable,Enable single axis commands,Homing on startup required,Set machine origin to 0,Two switches shares one input,Allow manual,Override locks,N/A,N/A,Per axis feedrates,Run startup scripts only on homing completed|||0|0]",
        "[SETTING:23|11|Homing direction invert||4||||0|0]",
        "[SETTING:24|11|Homing locate feed rate|mm/min|6|#####0.0|||0|0]",
        "[SETTING:25|11|Homing search seek rate|mm/min|6|#####0.0|||0|0]",
        "[SETTING:26|11|Homing switch debounce delay|milliseconds|5|##0|||0|0]",
        "[SETTING:27|11|Homing switch pull-off distance|mm|6|#####0.000|||0|0]",
        "[SETTING:30|6|Maximum spindle speed|RPM|6|#####0.000|||0|0]",
        "[SETTING:31|6|Minimum spindle speed|RPM|6|#####0.000|||0|0]",
        "[SETTING:32|1|Mode of operation||3|Normal,Laser mode,Lathe mode|||0|0]",
        "[SETTING:100|44|X-axis travel resolution|step/mm|6|#####0.000##|||0|0]",
        "[SETTING:101|45|Y-axis travel resolution|step/mm|6|#####0.000##|||0|0]",
        "[SETTING:102|46|Z-axis travel resolution|step/mm|6|#####0.000##|||0|0]",
        "[SETTING:103|47|A-axis travel resolution|step/deg|6|#####0.000##|||0|0]",
        "[SETTING:110|44|X-axis maximum rate|mm/min|6|#####0.000|||0|0]",
        "[SETTING:111|45|Y-axis maximum rate|mm/min|6|#####0.000|||0|0]",
        "[SETTING:112|46|Z-axis maximum rate|mm/min|6|#####0.000|||0|0]",
        "[SETTING:113|47|A-axis maximum rate|deg/min|6|#####0.000|||0|0]",
        "[SETTING:120|44|X-axis acceleration|mm/sec^2|6|#####0.000|||0|0]",
        "[SETTING:121|45|Y-axis acceleration|mm/sec^2|6|#####0.000|||0|0]",
        "[SETTING:122|46|Z-axis acceleration|mm/sec^2|6|#####0.000|||0|0]",
        "[SETTING:123|47|A-axis acceleration|deg/sec^2|6|#####0.000|||0|0]",
        "[SETTING:130|44|X-axis maximum travel|mm|6|#####0.000|||0|0]",
        "[SETTING:131|45|Y-axis maximum travel|mm|6|#####0.000|||0|0]",
        "[SETTING:132|46|Z-axis maximum travel|mm|6|#####0.000|||0|0]",
        "[SETTING:133|47|A-axis maximum travel|deg|6|#####0.000|||0|0]",
        "[SETTING:341|9|Tool change mode||3|Normal,Manual touch off,Manual touch off @ G59.3,Automatic touch off @ G59.3,Ignore M6|||0|0]",
        "[SETTING:342|9|Tool change probing distance|mm|6|#####0.0|||0|0]",
        "[SETTING:343|9|Tool change locate feed rate|mm/min|6|#####0.0|||0|0]",
        "[SETTING:344|9|Tool change search seek rate|mm/min|6|#####0.0|||0|0]",
        "[SETTING:345|9|Tool change probe pull-off rate|mm/min|6|#####0.0|||0|0]",
    };
    struct Block {
        std::array<double, 4> target{};
        double feed = 0.0;   // mm/min
        bool   rapid = false;
        bool   jog = false;
        bool   probe = false;
        double dwell = 0.0;  // seconds (> 0: a dwell)
        // G2 / G3: traced in the plane (u, w) around (cu, cw); the third axis moves linearly (helix)
        bool   arc = false;
        bool   clockwise = true;
        size_t u = 0, w = 1, n = 2;
        double cu = 0.0, cv = 0.0, radius = 0.0, a0 = 0.0, sweep = 0.0;
        std::array<double, 4> from{};
        double length = 0.0, done = 0.0;
        double s = 0.0;      // Spindle speed / laser power of this move
    };

    std::string welcome() const {
        switch (flavour_) {
            case Flavour::GrblHal: return "GrblHAL 1.1f ['$' or '$HELP' for help]";
            case Flavour::FluidNC: return "Grbl 4.1 [FluidNC v4.1.1 (fake) '$' for help]";
            default:               return "Grbl 1.1h ['$' for help]";
        }
    }

    void out(const std::string& line) { outbuf_ += line + "\r\n"; }

    void recountRx() {
        size_t used = partial_.size();
        for (const auto& l : input_) used += l.size() + 1;
        max_rx_used = std::max(max_rx_used, used);
        if (used > rx_size - 1) overflowed = true;
    }

    static bool realtimeByte(uint8_t c) { return c >= 0x80 || c == '?' || c == '!' || c == '~'; }
    // grblHAL without the legacy commands: ? ! ~ belong to the text from a $ on, until that line has been executed
    bool legacyAsText() const {
        if (legacy_rt || flavour_ != Flavour::GrblHal) return false;
        if (!partial_.empty() && partial_[0] == '$') return true;
        for (const auto& l : input_) if (!l.empty() && l[0] == '$') return true;
        return false;
    }

    bool handleRealtime(uint8_t c) {
        const bool hal = flavour_ == Flavour::GrblHal;
        if (c == 0x18) {
            doReset(true);
            return true;
        }
        if (!realtimeByte(c)) return false;
        if (c < 0x80 && legacyAsText()) return false;
        const bool status = c == '?' || (hal && c == 0x80);
        if (flavour_ == Flavour::Grbl11 && (locked_ || state == "Home")) {
            status_owed_ = status_owed_ || (status && !locked_); // Homing: answered once it has ended
            return true;
        }
        if (status) {
            statusReport();
            return true;
        }
        if (flavour_ == Flavour::FluidNC && c >= 0x87 && c <= 0x8A) {
            ++macros_run; // These bytes start the macros 0 to 3
            return true;
        }
        if (hal && c == 0x87) {
            homed_told_ = false;
            statusReport();
            return true;
        }
        if (locked_ || state == "Home") return true;
        if (c == '!' || (hal && c == 0x82)) {
            feedHold();
            return true;
        }
        if (c == '~' || (hal && c == 0x81)) {
            cycleStart();
            return true;
        }
        if (c == 0x85) {
            if (hal) { input_.clear(); partial_.clear(); } // In every state; the dropped lines get no ok
            if (state == "Jog") cancelJog();
            return true;
        }
        if (c >= 0x90 && c <= 0x94) {
            if (c == 0x90) feed_ov = 100;
            if (c == 0x91) feed_ov += 10;
            if (c == 0x92) feed_ov -= 10;
            if (c == 0x93) feed_ov += 1;
            if (c == 0x94) feed_ov -= 1;
            feed_ov = std::clamp(feed_ov, 10, 200);
            return true;
        }
        if (c >= 0x95 && c <= 0x97) {
            rapid_ov = (c == 0x95) ? 100 : (c == 0x96 ? 50 : 25);
            return true;
        }
        if (c >= 0x99 && c <= 0x9D) {
            if (c == 0x99) spindle_ov = 100;
            if (c == 0x9A) spindle_ov += 10;
            if (c == 0x9B) spindle_ov -= 10;
            if (c == 0x9C) spindle_ov += 1;
            if (c == 0x9D) spindle_ov -= 1;
            spindle_ov = std::clamp(spindle_ov, 10, 200);
            return true;
        }
        if (c == 0xA0) { flood = !flood; return true; }
        if (c == 0xA1) { mist = !mist; return true; }
        return true; // Other real-time bytes: ignored
    }

    double number(int n) const {
        const auto it = settings_.find(n);
        return it == settings_.end() ? 0.0 : std::atof(it->second.c_str());
    }
    // grblHAL, $22 bit 2 (4): after switching on and after a reset nothing but homing is allowed
    bool homingRequired() const {
        return flavour_ == Flavour::GrblHal && (static_cast<int>(number(22)) & 5) == 5 && homed_mask_ == 0;
    }
    bool critical(int code) const {
        if (code == 1 || code == 2) return true;
        if (flavour_ == Flavour::GrblHal) return code == 10 || code == 17 || code == 20;
        if (flavour_ == Flavour::FluidNC) return code == 13 || code == 16;
        return false;
    }
    int inputAlarm() const { return flavour_ != Flavour::GrblHal ? 0 : estop_ ? 10 : motor_fault_ ? 17 : 0; }

    // Where the next move starts for the G-code parser
    std::array<double, 4> parserPosition() const {
        std::array<double, 4> p = planner_.empty() ? pos : planner_.back().target;
        for (size_t a = 0; a < 4; ++a) p[a] += parser_off_[a];
        return p;
    }
    void clearMotion() {
        planner_.clear();
        input_.clear();
        partial_.clear();
        dwell_left_ = homing_left_ = stop_left_ = current_feed_ = 0.0;
        jog_cancel_ = jog_hung_ = waiting_completion_ = sync_counted_ = status_owed_ = false;
    }
    void outputsOff() {
        spindle_on = arc_ok = flood = mist = cutting_ = false;
        thc_offset_ = 0.0;
    }
    void alarm(int code) {
        clearMotion();
        state = "Alarm";
        out("ALARM:" + std::to_string(code));
        if (code == 1 || code == 3 || (code >= 6 && code <= 9)) homed_mask_ = 0; // Position lost
        if (!critical(code)) return;
        locked_ = true;
        outputsOff();
        out("[MSG:Reset to continue]");
    }
    // The homing cycle ended without success: the alarm, then the board resets itself
    void endHoming(int code) {
        alarm(code);
        outputsOff();
        feed_ov = rapid_ov = spindle_ov = 100;
        out(welcome());
        out("[MSG:'$H'|'$X' to unlock]");
    }

    // Decelerates the running motion with the X acceleration ($120); stop_left_ counts down to the standstill
    void beginStop() { stop_left_ = stop_total_ = std::max(1e-6, current_feed_ / 60.0 / std::max(1.0, number(120))); }
    void feedHold() {
        if (state == "Jog") {
            cancelJog();
        } else if (state == "Run" && !planner_.empty() && current_feed_ > 0.0) {
            state = "Hold:1";
            beginStop();
        } else if (state == "Run" || state == "Idle") {
            state = "Hold:0";
        }
    }
    void cycleStart() {
        if (state == "Hold:0" || state == "Door:0") state = planner_.empty() ? "Idle" : "Run"; // Hold:1 / Door:1: ignored
        if (plasmaActive() && spindle_on && !arc_ok) arc_ok = true; // Retried by the operator
    }
    void cancelJog() {
        if (jog_cancel_) return;
        if (flavour_ == Flavour::FluidNC) {
            while (!input_.empty() && input_.front().rfind("$J", 0) == 0) ok();
        }
        jog_cancel_ = true;
        beginStop();
    }
    void cancelJogNow() {
        jog_cancel_ = false;
        stop_left_ = 0.0;
        std::deque<Block> keep;
        for (const auto& b : planner_) if (!b.jog) keep.push_back(b);
        planner_ = keep;
        if (state == "Jog") state = "Idle";
    }

    bool locked_ = false; // Critical alarm waiting for a reset

    void doReset(bool from_command) {
        const bool homing = state == "Home";
        const bool moving = (state == "Run" && !planner_.empty()) || state == "Jog" || state == "Hold:1";
        const bool was_locked = locked_;
        locked_ = false;
        parser_off_ = {};
        clearMotion();
        outputsOff();
        feed_ov = rapid_ov = spindle_ov = 100;
        ++resets;
        if (flavour_ == Flavour::GrblHal) homed_mask_ = 0;
        if (!from_command) {
            homed_mask_ = 0;
            state = (flavour_ == Flavour::Grbl11 && number(22) != 0) ? "Alarm" : "Idle";
            out(welcome());
        } else if (homing) {
            endHoming(6);
        } else if (moving) {
            alarm(3);
            out(welcome());
            out("[MSG:'$H'|'$X' to unlock]");
        } else {
            if (flavour_ == Flavour::FluidNC && was_locked) {
                const unsigned all = axisCount() == 4 ? 15U : 7U;
                if ((homed_mask_ & all) != all) alarm(14); else state = "Idle";
            } else if (state != "Alarm") {
                state = "Idle";
            }
            out(welcome());
        }
        if (inputAlarm() != 0) alarm(inputAlarm()); // Still pressed: at once in alarm again
        else if (state != "Alarm" && homingRequired()) alarm(11);
    }

    void statusReport() {
        char buf[256];
        std::string st = state;
        std::array<double, 4> shown = pos;
        shown[2] += thc_offset_;
        std::string r = "<" + st + "|MPos:" + values(shown);
        // Laser mode: the output is off during rapids
        const bool dark = number(32) == 1 && state == "Run" && !planner_.empty() && planner_.front().rapid;
        std::snprintf(buf, sizeof(buf), "|FS:%.0f,%.0f", current_feed_, spindle_on && !dark ? spindle_s : 0.0);
        r += buf;
        std::string pins;
        if (probeTouching()) pins += 'P';
        pins += limit_pins + limit_noise;
        limit_noise.clear();
        if (door_) pins += 'D';
        if (estop_ && flavour_ != Flavour::Grbl11) pins += 'E';
        if (motor_fault_ && flavour_ != Flavour::Grbl11) pins += 'F';
        if (!pins.empty()) r += "|Pn:" + pins;
        std::snprintf(buf, sizeof(buf), "|Ov:%d,%d,%d", feed_ov, rapid_ov, spindle_ov);
        r += buf;
        std::string acc;
        if (spindle_on) acc += spindle_ccw ? 'C' : 'S';
        if (flood) acc += 'F';
        if (mist) acc += 'M';
        if (!acc.empty()) r += "|A:" + acc;
        // Only after a change (homing) and in a complete report (0x87). A reset forgets the homing without a word
        if (flavour_ == Flavour::GrblHal && !homed_told_) {
            homed_told_ = true;
            const unsigned all = axisCount() == 4 ? 15U : 7U; // 0: not every axis is homed; the mask tells which are
            r += std::string("|H:") + ((homed_mask_ & all) == all ? "1," : "0,") + std::to_string(homed_mask_);
        }
        if (plasmaActive()) {
            std::string f;
            if (arc_ok) f += 'A';
            if (spindle_on) f += 'T';
            if (plasma_mode != 0) f += 'E';
            if (thcRunning()) f += 'R';
            if (thc_locked_) f += 'V';
            std::snprintf(buf, sizeof(buf), "|THC:%.1f", arc_ok ? arc_voltage : 0.0);
            r += buf;
            if (!f.empty()) r += "," + f;
        }
        r += ">";
        out(r);
    }

    std::string values(const std::array<double, 4>& v) const {
        std::string r;
        char b[32];
        for (size_t a = 0; a < axisCount(); ++a) {
            std::snprintf(b, sizeof(b), a ? ",%.3f" : "%.3f", v[a]);
            r += b;
        }
        return r;
    }

    bool plasmaActive() const { return plasma_plugin && flavour_ == Flavour::GrblHal; }
    bool thcRunning() const { return plasmaActive() && plasma_mode != 0 && arc_ok && cutting_; }

    bool probeTouchingZ() const { return !std::isnan(probe_contact_z) && pos[2] <= probe_contact_z + 1e-9; }
    bool probeTouchingWall() const {
        if (std::isnan(probe_hole_radius)) return false;
        return std::hypot(pos[0] - probe_hole_x, pos[1] - probe_hole_y) >= probe_hole_radius - 1e-9;
    }
    bool probeTouching() const { return probe_touch_ || probeTouchingZ() || probeTouchingWall() || (solid && solid(pos)); }

    // Simulated time
    void advance() {
        const auto now = Clock::now();
        double dt = std::chrono::duration<double>(now - last_).count() * time_scale;
        last_ = now;
        if (silent) return;
        if (homing_left_ > 0.0) {
            homing_left_ -= dt;
            if (homing_left_ <= 0.0 && homing_fail_code != 0) {
                endHoming(homing_fail_code);
            } else if (homing_left_ <= 0.0) {
                homing_left_ = 0.0;
                for (size_t a = 0; a < axisCount(); ++a) {
                    if (homing_axes_ & (1U << a)) pos[a] = 0.0;
                }
                homed_told_ = false;
                homed_mask_ |= homing_axes_;
                state = "Idle";
                finishCompletion();
                if (status_owed_) statusReport();
                status_owed_ = false;
            }
            return;
        }
        if (stop_left_ > 0.0) {
            // Feed hold or jog cancel: the speed falls evenly to zero
            const double use = std::min(dt, stop_left_);
            const double mean = (stop_left_ - use / 2.0) / stop_total_;
            stop_left_ -= use;
            const std::string holding = state;
            travel(use * mean);
            if (state != "Alarm") state = holding;
            if (stop_left_ <= 1e-12) {
                stop_left_ = 0.0;
                current_feed_ = 0.0;
                if (jog_cancel_ && jog_hangs > 0) { --jog_hangs; jog_hung_ = true; }
                else if (jog_cancel_) cancelJogNow();
                else if (state == "Hold:1" && hold_hangs > 0) --hold_hangs;
                else if (state == "Hold:1") state = "Hold:0";
            }
            return;
        }
        if (suspended() || state == "Alarm") {
            current_feed_ = 0.0;
            return;
        }
        jog_refill_s = std::max(jog_refill_s, jogQueued());
        travel(dt);
        if (state == "Jog" && !planner_.empty()) jog_queue_s = std::min(jog_queue_s, jogQueued());
    }
    // Time of jog motion in the planner
    double jogQueued() const {
        if (planner_.empty() || !planner_.back().jog || planner_.back().feed <= 0.0) return 0.0;
        double d = 0.0;
        for (size_t a = 0; a < 4; ++a) d += std::pow(planner_.back().target[a] - pos[a], 2);
        return std::sqrt(d) * 60.0 / planner_.back().feed;
    }
    bool suspended() const { return jog_cancel_ || state.rfind("Hold", 0) == 0 || state.rfind("Door", 0) == 0; }

    void finishBlock() {
        const Block& b = planner_.front();
        if (!b.rapid && !b.jog && !b.probe && cuts.size() < 10000) cuts.push_back({b.target, b.s});
        planner_.pop_front();
    }

    // Runs the planned moves and dwells for dt simulated seconds
    void travel(double dt) {
        double left = dt;
        bool beam = false; // The time used last was a cutting move
        auto countTail = [&] {
            tail_ = beam ? 0.0 : tail_ + (left - dt);
            left = dt;
        };
        while (dt > 1e-12) {
            countTail();
            beam = false;
            if (dwell_left_ > 0.0) {
                const double use = std::min(dt, dwell_left_);
                if (spindle_on) dwell_beam_s += use;
                dwell_left_ -= use;
                dt -= use;
                countTail();
                if (dwell_left_ <= 1e-12) {
                    dwell_left_ = 0.0;
                    finishCompletion();
                }
                continue;
            }
            if (planner_.empty()) {
                current_feed_ = 0.0;
                if (state == "Jog") jog_queue_s = 0.0;
                if (state == "Run" || state == "Jog") state = "Idle";
                if (waiting_completion_ && completion_on_empty_) finishCompletion();
                break;
            }
            Block& b = planner_.front();
            state = b.jog ? "Jog" : "Run";
            beam = spindle_on && !b.rapid && !b.jog && !b.probe;
            const double feed = b.rapid ? 3000.0 * rapid_ov / 100.0 : (b.jog ? b.feed : b.feed * feed_ov / 100.0);
            current_feed_ = feed;
            if (!b.jog && !b.probe) spindle_s = b.s;
            cutting_ = !b.rapid && !b.jog && !b.probe && spindle_on;
            thc_locked_ = false;
            if (thcRunning() && thc_z_drift_mm != 0.0) {
                const double rate = std::abs(thc_z_drift_mm) * 2.0; // reaches the drift in 0.5 s
                thc_offset_ = std::clamp(thc_offset_ + (thc_z_drift_mm > 0 ? 1.0 : -1.0) * rate * dt, -std::abs(thc_z_drift_mm),
                                         std::abs(thc_z_drift_mm));
            }
            const double speed = std::max(1.0, feed) / 60.0;
            // However late this is called: arcs and probe moves go on in small steps, or it would jump over the farthest
            // point of an arc (max_x) or the probe contact
            if (b.arc) {
                const double step = std::min(speed * dt, 0.1);
                if (b.done + step >= b.length) {
                    dt -= (b.length - b.done) / speed;
                    pos = b.target;
                    max_x = std::max(max_x, pos[0]);
                    finishBlock();
                    continue;
                }
                b.done += step;
                const double f = b.done / b.length;
                const double ang = b.a0 + (b.clockwise ? -1.0 : 1.0) * b.sweep * f;
                pos[b.u] = b.cu + b.radius * std::cos(ang);
                pos[b.w] = b.cv + b.radius * std::sin(ang);
                pos[b.n] = b.from[b.n] + (b.target[b.n] - b.from[b.n]) * f;
                pos[3] = b.from[3] + (b.target[3] - b.from[3]) * f;
                max_x = std::max(max_x, pos[0]);
                dt -= step / speed;
                continue;
            }
            std::array<double, 4> d{};
            double len = 0.0;
            for (size_t a = 0; a < 4; ++a) {
                d[a] = b.target[a] - pos[a];
                len += d[a] * d[a];
            }
            len = std::sqrt(len);
            const double step = b.probe ? std::min(speed * dt, 0.01) : solid ? std::min(speed * dt, 0.1) : speed * dt;
            const bool ends = len <= step;
            const bool was_inside = solid && solid(pos);
            for (size_t a = 0; a < 4; ++a) pos[a] = ends ? b.target[a] : pos[a] + d[a] / len * step;
            max_x = std::max(max_x, pos[0]);
            if (solid && !b.probe && !was_inside && solid(pos)) ++crashes;
            dt -= (ends ? len : step) / speed;
            if (b.probe && probeTouching()) {
                if (probeTouchingZ()) pos[2] = probe_contact_z;
                if (probeTouchingWall()) {
                    // Back onto the wall along the radius (the last step went a little past it)
                    const double r = std::hypot(pos[0] - probe_hole_x, pos[1] - probe_hole_y);
                    pos[0] = probe_hole_x + (pos[0] - probe_hole_x) / r * probe_hole_radius;
                    pos[1] = probe_hole_y + (pos[1] - probe_hole_y) / r * probe_hole_radius;
                }
                planner_.clear();
                out("[PRB:" + values(pos) + ":1]");
                state = "Idle";
                finishCompletion();
            } else if (ends) {
                const bool was_probe = b.probe;
                finishBlock();
                if (was_probe) {
                    out("[PRB:" + values(pos) + ":0]");
                    finishCompletion();
                }
            }
        }
        countTail();
        tail_ += dt; // Time without motion
    }

    void finishCompletion() {
        if (!waiting_completion_) return;
        waiting_completion_ = false;
        completion_on_empty_ = false;
        out("ok");
        if (!input_.empty()) input_.pop_front();
        recountRx();
    }

    static bool word(const std::string& line, char letter, double& v) {
        for (size_t i = 0; i < line.size(); ++i) {
            if (std::toupper(static_cast<unsigned char>(line[i])) == letter) {
                // Skip letters inside "$J=" etc. are handled by callers
                char* end = nullptr;
                v = number(line.c_str() + i + 1, &end);
                if (end != line.c_str() + i + 1) return true;
            }
        }
        return false;
    }

    // G-code numbers: strtod would read the "0X6" of "G0X6" as hexadecimal
    static double number(const char* p, char** end) {
        const std::string digits(p, std::strspn(p, "+-.0123456789"));
        char* e = nullptr;
        const double v = std::strtod(digits.c_str(), &e);
        if (end) *end = const_cast<char*>(p) + (e - digits.c_str());
        return v;
    }
    static std::vector<double> allG(const std::string& line) {
        std::vector<double> gs;
        for (size_t i = 0; i < line.size(); ++i) {
            if (line[i] == 'G') {
                char* end = nullptr;
                const double v = number(line.c_str() + i + 1, &end);
                if (end != line.c_str() + i + 1) gs.push_back(v);
            }
        }
        return gs;
    }
    static bool hasG(const std::vector<double>& gs, double g) {
        for (double x : gs) {
            if (std::abs(x - g) < 1e-3) return true;
        }
        return false;
    }

    void process() {
        if (silent || freeze_lines || jog_hung_) return;
        if (locked_ && flavour_ != Flavour::FluidNC) return; // Lines stay unread until the reset
        while (!input_.empty() && !waiting_completion_ && homing_left_ <= 0.0 && !suspended()) {
            const std::string line = input_.front();
            if (!handleLine(line)) break; // Waits (planner full / sync)
        }
    }

    void ok() {
        sync_counted_ = false;
        if (lose_ok_every > 0 && ++ok_count_ % lose_ok_every == 0) ++oks_lost;
        else out("ok");
        input_.pop_front();
        recountRx();
    }
    void error(int code) {
        sync_counted_ = false;
        out("error:" + std::to_string(code));
        input_.pop_front();
        recountRx();
    }

    // false = cannot be processed yet
    bool handleLine(const std::string& raw) {
        std::string line;
        for (char c : raw) {
            if (c != ' ') line.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
        }
        if (line.empty()) { ok(); return true; }
        if (!reject_substring.empty() && raw.find(reject_substring) != std::string::npos) { error(reject_code); return true; }
        if (line.size() > (flavour_ == Flavour::Grbl11 ? 79U : 255U)) { error(11); return true; }
        if (line[0] == '$') return handleDollar(raw, line);
        if (state == "Alarm") { error(9); return true; }
        // Strip a line number
        if (line[0] == 'N') {
            size_t i = 1;
            while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) ++i;
            line = line.substr(i);
        }
        const auto gs = allG(line);
        double v = 0.0;
        if (hasG(gs, 90)) absolute_ = true;
        if (hasG(gs, 91)) absolute_ = false;
        if (hasG(gs, 17)) plane_ = 17;
        if (hasG(gs, 18)) plane_ = 18;
        if (hasG(gs, 19)) plane_ = 19;
        if (hasG(gs, 4)) {
            if (!planner_.empty()) return false;
            double p = 0.0;
            word(line, 'P', p);
            dwell_left_ = std::max(0.0, p);
            waiting_completion_ = true;
            if (dwell_left_ <= 0.0) finishCompletion();
            return true;
        }
        // Spindle / coolant: synchronised with motion
        const bool m_word = line.find('M') != std::string::npos;
        if (m_word) {
            // GRBL: one word per modal group in a block (M3 / M4 / M5, M7 / M8 / M9), else error 21
            int spindle_words = 0, coolant_words = 0;
            for (size_t i = 0; i < line.size(); ++i) {
                if (line[i] != 'M') continue;
                const int m = std::atoi(line.c_str() + i + 1);
                if (m == 3 || m == 4 || m == 5) ++spindle_words;
                if (m == 7 || m == 8 || m == 9) ++coolant_words;
            }
            if (spindle_words > 1 || coolant_words > 1) { error(21); return true; }
            if (!planner_.empty()) return false;
            for (size_t i = 0; i < line.size(); ++i) {
                if (line[i] != 'M') continue;
                const int m = std::atoi(line.c_str() + i + 1);
                if (m == 3 || m == 4) {
                    if (!spindle_on) spindle_on_at.push_back(pos);
                    spindle_on = true;
                    spindle_ccw = (m == 4);
                    if (plasmaActive() && plasma_mode != 0 && !arc_ok) {
                        ++torch_starts;
                        if (arc_failures > 0) {
                            --arc_failures;
                            out("[MSG:arc failed]");
                            state = "Hold:0"; // The plugin holds the program until Cycle Start
                        } else {
                            arc_ok = true;
                        }
                    }
                }
                if (m == 5) {
                    spindle_on = false;
                    arc_ok = false;
                    cutting_ = false;
                    thc_offset_ = 0.0;
                }
                if (m == 7) mist = true;
                if (m == 8) flood = true;
                if (m == 9) {
                    if (flood) air_tails.push_back(tail_);
                    flood = mist = false;
                }
            }
        }
        for (double g : gs) {
            if (std::abs(g - 0) < 1e-3) motion_ = 0;
            if (std::abs(g - 1) < 1e-3) motion_ = 1;
            if (std::abs(g - 2) < 1e-3) motion_ = 2;
            if (std::abs(g - 3) < 1e-3) motion_ = 3;
        }
        if (word(line, 'S', v) && v != s_modal_) {
            // Only a feed move in laser mode takes a new power along; every other change waits for the standstill
            const bool feed_move = motion_ != 0 && line.find_first_of("XYZA") != std::string::npos;
            const bool inline_power = number(32) == 1 && feed_move;
            if (spindle_on && !inline_power && !planner_.empty()) {
                if (!sync_counted_) ++sync_stops;
                sync_counted_ = true;
                return false;
            }
            s_modal_ = v;
        }
        if (planner_.empty()) spindle_s = s_modal_;
        if (word(line, 'F', v)) feed_ = v;
        const bool probe = hasG(gs, 38.3) || hasG(gs, 38.2);
        const bool machine = hasG(gs, 53);
        std::array<double, 4> target = parserPosition();
        const std::array<double, 4> start = target;
        bool axis = false;
        const char letters[4] = {'X', 'Y', 'Z', 'A'};
        for (size_t a = 0; a < axisCount(); ++a) {
            if (word(line, letters[a], v)) {
                axis = true;
                if (machine) target[a] = v;
                else if (absolute_) target[a] = v + g54[a];
                else target[a] = start[a] + v;
            }
        }
        if (!axis && !probe) { ok(); return true; }
        if (!beyondTravel(target)) parser_off_ = {};
        if (beyondTravel(target)) {
            if (!planner_.empty()) return false; // The moves before it are still made
            alarm(2);
            return true;
        }
        if (probe) {
            if (!planner_.empty()) return false;
            if (probeTouching()) {
                out("ALARM:4");
                state = "Alarm";
                input_.pop_front();
                recountRx();
                return true;
            }
            Block b;
            b.target = target;
            b.feed = feed_;
            b.probe = true;
            planner_.push_back(b);
            waiting_completion_ = true;
            return true;
        }
        Block arc;
        if (motion_ == 2 || motion_ == 3) {
            double i = 0, j = 0, k = 0;
            word(line, 'I', i);
            word(line, 'J', j);
            word(line, 'K', k);
            // GRBL's planes: G17 (X, Y), G18 (Z, X), G19 (Y, Z); G2 is clockwise looking down the third axis
            size_t u = 0, w = 1, n = 2;
            double cu = start[0] + i, cv = start[1] + j;
            if (plane_ == 18) { u = 2; w = 0; n = 1; cu = start[2] + k; cv = start[0] + i; }
            if (plane_ == 19) { u = 1; w = 2; n = 0; cu = start[1] + j; cv = start[2] + k; }
            const double r0 = std::hypot(start[u] - cu, start[w] - cv);
            const double r1 = std::hypot(target[u] - cu, target[w] - cv);
            if (std::abs(r0 - r1) > 0.005 && std::abs(r0 - r1) > 0.001 * r0) { error(33); return true; }
            arc.arc = true;
            arc.clockwise = motion_ == 2;
            arc.u = u; arc.w = w; arc.n = n;
            arc.cu = cu; arc.cv = cv; arc.radius = r0;
            arc.a0 = std::atan2(start[w] - cv, start[u] - cu);
            const double a1 = std::atan2(target[w] - cv, target[u] - cu);
            constexpr double kTwoPi = 6.283185307179586;
            double sweep = arc.clockwise ? arc.a0 - a1 : a1 - arc.a0;
            while (sweep < 0.0) sweep += kTwoPi;
            while (sweep >= kTwoPi) sweep -= kTwoPi;
            if (sweep < 1e-6) sweep = kTwoPi; // Same start and end: a full circle
            arc.sweep = sweep;
            arc.from = start;
            const double planar = sweep * r0;
            arc.length = std::max(1e-6, std::hypot(planar, target[n] - start[n]));
        }
        if (motion_ != 0 && feed_ <= 0.0) { error(22); return true; }
        if (planner_.size() >= planner_blocks) return false;
        Block b = arc;
        b.target = target;
        b.feed = feed_;
        b.rapid = motion_ == 0;
        b.s = s_modal_;
        planner_.push_back(b);
        if (state == "Idle") state = "Run";
        ok();
        return true;
    }

    // Soft limits ($20): the travel $130-$133 on the negative side of machine zero
    bool beyondTravel(const std::array<double, 4>& target) const {
        if (number(20) == 0) return false;
        for (size_t a = 0; a < axisCount(); ++a) {
            if (target[a] > 1e-6 || target[a] < -number(130 + static_cast<int>(a)) - 1e-6) return true;
        }
        return false;
    }

    bool handleDollar(const std::string& raw, const std::string& line) {
        if (line.rfind("$J=", 0) == 0) {
            if (state != "Idle" && state != "Jog") { error(8); return true; }
            std::string j = line.substr(3);
            double f = 0.0;
            if (!word(j, 'F', f)) { error(16); return true; }
            const bool inc = j.find("G91") != std::string::npos;
            std::array<double, 4> target = parserPosition();
            const std::array<double, 4> start = target;
            const char letters[4] = {'X', 'Y', 'Z', 'A'};
            double v = 0.0;
            for (size_t a = 0; a < axisCount(); ++a) {
                if (word(j, letters[a], v)) target[a] = inc ? start[a] + v : v + g54[a];
            }
            if (flavour_ == Flavour::FluidNC && number(20) != 0) { // Shortens the jog to the end of the travel
                for (size_t a = 0; a < axisCount(); ++a) target[a] = std::clamp(target[a], -number(130 + static_cast<int>(a)), 0.0);
            }
            if (beyondTravel(target)) { error(15); return true; }
            if (planner_.size() >= planner_blocks) return false;
            Block b;
            b.target = target;
            b.feed = f;
            b.jog = true;
            planner_.push_back(b);
            parser_off_ = {};
            state = "Jog";
            ok();
            return true;
        }
        if (state == "Run" && planner_.empty()) state = "Idle";
        if (line == "$G") {
            out("[GC:G0 G54 G17 G21 G90 G94 M5 M9 T0 F0 S0]");
            ok();
            return true;
        }
        if (state != "Idle" && state != "Alarm") { error(8); return true; } // Refused while anything moves
        if (line == "$I") {
            switch (flavour_) {
                case Flavour::GrblHal:
                    out("[VER:1.1f.20230610:]");
                    out("[OPT:VNMHSL,35,1024," + std::to_string(axisCount()) + ",0]");
                    out(axisCount() == 4 ? "[AXS:4:XYZA]" : "[AXS:3:XYZ]");
                    out(std::string("[NEWOPT:ENUMS,") + (legacy_rt ? "RT+" : "RT-") + ",HOME,TC,SED" +
                        (plasmaActive() && plasma_mode != 0 ? ",THC]" : "]"));
                    out("[FIRMWARE:grblHAL]");
                    if (plasmaActive()) {
                        static const char* modes[] = {"Off", "Voltage", "Up/down", "Arc ok"};
                        out(std::string("[PLUGIN:PLASMA (") + modes[std::clamp(plasma_mode, 0, 3)] + ") v0.27]");
                    }
                    out("[AUX IO:0,4,0,0]");
                    break;
                case Flavour::FluidNC:
                    out("[VER:4.1 FluidNC v4.1.1 (fake) :]");
                    out("[OPT:PHS]");
                    break;
                default:
                    out("[VER:1.1h.20190825:]");
                    out("[OPT:V,15,128]");
                    break;
            }
            ok();
            return true;
        }
        if (line == "$I+" && flavour_ == Flavour::GrblHal) {
            out("[VER:1.1f.20230610:]");
            out("[OPT:VNMHSL,35,1024," + std::to_string(axisCount()) + ",0]");
            out(std::string("[NEWOPT:ENUMS,") + (legacy_rt ? "RT+" : "RT-") + ",HOME,TC,SED]");
            out("[FIRMWARE:grblHAL]");
            out("[DRIVER:emulator]");
            ok();
            return true;
        }
        if (line == "$N" && flavour_ != Flavour::FluidNC) {
            out("$N0=");
            out("$N1=");
            ok();
            return true;
        }
        // The board's own alarm / error texts (grblHAL $EA / $EE, FluidNC $A / $E)
        if (line == "$EA" && flavour_ == Flavour::GrblHal) {
            out("[ALARMCODE:1||Hard limit has been triggered. Machine position is likely lost due to sudden halt.]");
            out("[ALARMCODE:10||EStop asserted. Clear and reset]");
            out("[ALARMCODE:14||Spindle at speed timeout. Clear and reset]");
            ok();
            return true;
        }
        if (line == "$EE" && flavour_ == Flavour::GrblHal) {
            out("[ERRORCODE:1||G-code words consist of a letter and a value. Letter was not found.]");
            out("[ERRORCODE:79||Emergency stop active.]");
            ok();
            return true;
        }
        if (line == "$A" && flavour_ == Flavour::FluidNC) {
            out("[MSG:1: Hard Limit]");
            out("[MSG:10: Spindle Control]");
            ok();
            return true;
        }
        if (line == "$E" && flavour_ == Flavour::FluidNC) {
            out("[MSG:1: Expected command letter]");
            out("[MSG:61: SD card failed to open file]");
            ok();
            return true;
        }
        if (line == "$$") {
            if (plasmaActive() && !settings_.count(350)) {
                settings_[350] = std::to_string(plasma_mode);
                settings_[351] = "3.0";
                settings_[352] = "1.0";
                settings_[356] = "90";
                settings_[358] = "3.0";
                settings_[360] = "3";
            }
            for (const auto& [n, v] : settings_) {
                // The ones a real FluidNC 4.1.1 lists
                if (flavour_ == Flavour::FluidNC && n != 13 && (n < 20 || n > 23) && n != 30 && n != 32 && n < 100) continue;
                out("$" + std::to_string(n) + "=" + v);
            }
            ok();
            return true;
        }
        // Groups and descriptions as a grblHAL 1.1f ESP32-S3 board reports them (group "Probing" and long names are
        // what the Board Settings panel must handle); settings this emulator has no value for are left out
        if (line == "$EG") {
            for (const char* g : kHalGroups) out(g);
            ok();
            return true;
        }
        if (line == "$ES") {
            for (const char* d : kHalSettings) {
                const int id = std::atoi(d + 9); // "[SETTING:<id>|..."
                if (settings_.count(id)) out(d);
            }
            ok();
            return true;
        }
        if (line == "$CD") {
            out("name: fake");
            out("axes: ");
            out("  X: "); // FluidNC 3: x, y, z
            out("    steps_per_mm: " + settings_[100]);
            out("    max_rate_mm_per_min: " + settings_[110]);
            out("    motor0: ");
            out("      limit_pos_pin: " + limit_pin_x);
            out("  Y: ");
            out("    steps_per_mm: 250.000");
            out("    motor0: ");
            out("      limit_pos_pin: NO_PIN");
            ok();
            return true;
        }
        if (line == "$#") {
            out("[G54:" + values(g54) + "]");
            out("[G55:" + values({}) + "]");
            out("[G28:0.000,0.000,0.000]");
            out("[G92:0.000,0.000,0.000]");
            out("[TLO:0.000]");
            out("[PRB:0.000,0.000,0.000:0]");
            ok();
            return true;
        }
        if (line == "$S" && flavour_ == Flavour::FluidNC) {
            out("$Config/Filename=config.yaml");
            out("$Report/Status=1");
            out("$Start/Message=Grbl \\V [FluidNC \\B (\\R) \\H]");
            ok();
            return true;
        }
        if (line == "$X") {
            if (flavour_ == Flavour::GrblHal && state == "Alarm" && door_) { error(13); return true; }
            if (state == "Alarm" && homingRequired()) { error(46); return true; }
            if (state == "Alarm" && !locked_) state = "Idle"; // FluidNC answers a critical alarm with ok and no effect
            out("[MSG:Caution: Unlocked]");
            ok();
            return true;
        }
        if (line.rfind("$H", 0) == 0) {
            if ((static_cast<int>(number(22)) & 1) == 0) { error(5); return true; }
            homing_axes_ = 0;
            if (line.size() == 2) homing_axes_ = axisCount() == 4 ? 15 : 7;
            for (char c : line.substr(2)) {
                if (c == 'X') homing_axes_ |= 1;
                if (c == 'Y') homing_axes_ |= 2;
                if (c == 'Z') homing_axes_ |= 4;
                if (c == 'A' && axisCount() == 4) homing_axes_ |= 8;
            }
            if (locked_) { error(9); return true; }
            homed_mask_ &= ~static_cast<unsigned>(homing_axes_);
            state = "Home";
            homing_left_ = homing_seconds;
            waiting_completion_ = true;
            return true;
        }
        if (line.size() > 2 && line[1] == '/' && flavour_ == Flavour::FluidNC) {
            // The one value $CD reads back from the settings
            if (line.rfind("$/AXES/X/STEPS_PER_MM=", 0) == 0) settings_[100] = raw.substr(raw.find('=') + 1);
            ok();
            return true;
        }
        const size_t eq = line.find('=');
        if (eq != std::string::npos) {
            const int n = std::atoi(line.c_str() + 1);
            if (n == 10 && std::atoi(line.c_str() + eq + 1) > 3) { error(3); return true; }
            if (flavour_ == Flavour::FluidNC && n != 10) { // Kept in config.yaml: $/axes/x/...=
                error(162);
                out("[MSG:ERR: Read-only setting]");
                return true;
            }
            const std::string value = raw.substr(raw.find('=') + 1);
            if (flavour_ == Flavour::Grbl11 && n >= 100 && n <= 102 && std::atof(value.c_str()) > 0.0) {
                // GRBL 1.1 counts steps: with a new scale the position it reports changes without a move.
                // Its parser keeps the old position until a reset: the next relative move goes wrong
                double& p = pos[static_cast<size_t>(n - 100)];
                const double was = p;
                p *= std::atof(settings_[n].c_str()) / std::atof(value.c_str());
                parser_off_[static_cast<size_t>(n - 100)] += was - p;
            }
            settings_[n] = value;
            ok();
            return true;
        }
        error(3);
        return true;
    }

    std::mutex m_;
    Flavour flavour_;
    Clock::time_point last_{Clock::now()};
    std::string outbuf_;
    std::string partial_;
    std::deque<std::string> input_;
    std::deque<Block> planner_;
    std::map<int, std::string> settings_;
    Clock::time_point starting_until_{};
    bool started_ = true;
    int ok_count_ = 0;
    std::array<double, 4> parser_off_{}; // Parser position minus machine position (GRBL 1.1 after new Steps/mm)
    bool absolute_ = true;
    int  plane_ = 17;
    int  motion_ = 0;
    double feed_ = 0.0;
    double current_feed_ = 0.0;
    double dwell_left_ = 0.0;
    double tail_ = 0.0; // Since the last cutting move (air_tails)
    double stop_left_ = 0.0, stop_total_ = 1.0; // Deceleration of a feed hold / jog cancel (simulated seconds)
    bool jog_cancel_ = false;
    bool jog_hung_ = false;  // At rest in state Jog: reads no lines, only a reset helps
    double s_modal_ = 0.0;      // Last programmed S (spindle_s: of the move being made)
    bool sync_counted_ = false; // The waiting line is already counted in sync_stops
    bool status_owed_ = false;  // GRBL 1.1: asked for a status report while homing
    bool estop_ = false, motor_fault_ = false, door_ = false, probe_touch_ = false;
    bool waiting_completion_ = false;
    bool completion_on_empty_ = false;
    double homing_left_ = 0.0;
    uint8_t homing_axes_ = 0;
    bool homed_told_ = true; // The homing state was reported
    unsigned homed_mask_ = 0;
    bool cutting_ = false;      // A feed move with the torch on
    bool thc_locked_ = false;
    double thc_offset_ = 0.0;   // Z moved by height control
};

// The stream the protocol opens; forwards to a shared FakeGrbl
class FakeGrblStream final : public transport::IByteStream {
public:
    explicit FakeGrblStream(std::shared_ptr<FakeGrbl> g) : g_(std::move(g)) {}
    bool open(const transport::ConnectionTarget&, const transport::StreamOptions&, std::string*) override {
        open_ = true;
        g_->onOpen();
        return true;
    }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    long read(uint8_t* buf, size_t max, uint32_t timeout_ms) override {
        if (!open_) return -1;
        return g_->read(buf, max, timeout_ms);
    }
    bool write(const uint8_t* data, size_t n) override {
        if (!open_) return false;
        g_->write(data, n);
        return true;
    }
    bool accessesRealHardware() const override { return false; }

private:
    std::shared_ptr<FakeGrbl> g_;
    bool open_ = false;
};

} // namespace rnr::test
