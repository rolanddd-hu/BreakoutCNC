#pragma once
// Steps/mm calibration: moves one axis by a known distance, the operator measures how far it really went, and the new
// Steps/mm follows from the two. No ImGui in here (tests/regression_tests.cpp, tests/board_tests.cpp); the card is in
// steps_calibration_card.cpp. Lengths are in mm (degrees for a rotary A axis).
#include "core/controller/motion_controller.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace rnr::ui {

// Where Steps/mm is kept: in the app's motor settings (RNR board) or in the board itself (GRBL family)
struct StepsPerMm {
    double      value = 0.0; // 0 = not known (board settings not read yet)
    std::string error;       // The board's answer when it refused the last value
};

inline std::string firmwareStepsSettingId(size_t axis, bool yaml) {
    if (!yaml) return std::to_string(100 + axis);
    return std::string("/axes/") + "xyza"[axis] + "/steps_per_mm";
}

inline StepsPerMm readStepsPerMm(const core::IMotionController& controller, bool firmware_board, size_t axis) {
    StepsPerMm out;
    if (axis >= 4) return out;
    if (!firmware_board) {
        out.value = controller.getConfigShared()->axes[axis].steps_per_mm;
        return out;
    }
    const auto st = controller.getFirmwareSettings();
    const std::string id = firmwareStepsSettingId(axis, st.yaml);
    for (const auto& it : st.items) {
        if (it.id != id) continue;
        out.value = std::atof(it.value.c_str());
        out.error = it.error;
    }
    return out;
}

inline bool writeStepsPerMm(core::IMotionController& controller, bool firmware_board, size_t axis, double steps) {
    if (axis >= 4 || !(steps > 0.0) || !std::isfinite(steps)) return false;
    if (firmware_board) {
        char value[48];
        std::snprintf(value, sizeof(value), "%.3f", steps);
        return controller.writeFirmwareSettings(
            {{firmwareStepsSettingId(axis, controller.getFirmwareSettings().yaml), value}});
    }
    auto cfg = controller.getConfig();
    cfg.axes[axis].steps_per_mm = steps;
    // The second motor of a gantry makes the same steps, so it has the same scale
    if (cfg.gantryMasterAxis() == static_cast<int>(axis)) cfg.axes[3].steps_per_mm = steps;
    controller.applyConfig(cfg);
    return true;
}

class StepsCalibration {
public:
    enum class Step { Off, Setup, TakeUp, Test, Measure, Done };
    enum class Move { None, TakeUp, Test, Back };
    enum class Hint { None, Matches, Microsteps, Inches, Large };

    static constexpr double kTakeUpMm      = 2.0;    // Play in the screw or belt is taken up before the measured move
    static constexpr double kMinDistanceMm = 1.0;
    static constexpr double kMaxDistanceMm = 2000.0;
    static constexpr double kMinSteps      = 0.1;
    static constexpr double kMaxSteps      = 50000.0;

    // Choices of the first step
    size_t axis         = 0;
    bool   positive     = true;
    double distance_mm  = 100.0;
    double feed_mm_min  = 500.0;
    double measured_mm  = 0.0;     // 0 = not entered yet

    Step step() const { return step_; }
    Move moving() const { return moving_; }
    const std::string& note() const { return note_; }
    double travelledMm() const { return travelled_; }       // What the test move covered in the machine's own units
    double backMm() const { return -net_; }                 // Signed move back to where the test started; 0 = none
    bool   movedSinceTest() const { return moved_since_; }
    double oldSteps() const { return old_steps_; }
    double savedSteps() const { return new_steps_; }

    void begin(const core::TelemetrySnapshot& t) {
        *this = StepsCalibration{axis, positive, distance_mm, feed_mm_min};
        step_ = Step::Setup;
        board_id_ = t.board_id;
    }
    void close() { step_ = Step::Off; moving_ = Move::None; note_.clear(); }
    void next() {                                           // Setup -> first move; also "test again"
        distance_mm = std::clamp(distance_mm, kMinDistanceMm, kMaxDistanceMm);
        feed_mm_min = std::max(1.0, feed_mm_min);
        step_ = Step::TakeUp;
        measured_mm = 0.0;
        moved_since_ = false;
        note_.clear();
    }
    void backToSetup() { step_ = Step::Setup; net_ = 0.0; note_.clear(); }

    static bool canMove(const core::TelemetrySnapshot& t) {
        return t.state == core::ControllerState::Idle && !t.board_busy && !t.board_connecting;
    }

    bool startMove(core::IMotionController& controller, Move what) {
        const auto before = controller.getTelemetry();
        if (step_ == Step::Off || moving_ != Move::None || what == Move::None || !canMove(before)) return false;
        const double dir = positive ? 1.0 : -1.0;
        target_ = (what == Move::TakeUp) ? dir * kTakeUpMm : (what == Move::Test) ? dir * distance_mm : -net_;
        if (std::abs(target_) < 1e-6) return false;
        steps_ = readStepsPerMm(controller, before.board_firmware_planned, axis).value;
        if (!(steps_ > 0.0)) {
            note_ = "The board's settings are not read yet";
            return false;
        }
        note_.clear();
        start_ = before.machine_pos_mm[axis];
        controller.jogStep(static_cast<core::Axis>(axis), target_, feed_mm_min);
        const auto after = controller.getTelemetry();
        if (after.state != core::ControllerState::Jogging && std::abs(after.machine_pos_mm[axis] - start_) < 1e-6) {
            note_ = "The axis did not move: it is at a soft limit, or the board refused the move";
            if (!after.active_fault_message.empty()) note_ += " (" + after.active_fault_message + ")";
            return false;
        }
        moving_ = what;
        return true;
    }

    // Every frame the card is shown
    void update(const core::TelemetrySnapshot& t) {
        if (step_ == Step::Off) return;
        if (t.board_id != board_id_) { close(); return; }
        const double pos = t.machine_pos_mm[axis];
        const auto s = t.state;
        const bool stopped = s == core::ControllerState::EStop || s == core::ControllerState::Disconnected;
        if (moving_ != Move::None) {
            if (stopped) {
                moving_ = Move::None;
                net_ = 0.0;
                restart("The move was interrupted.");
            } else if (s == core::ControllerState::Idle && !t.board_busy) {
                finishMove(pos - start_);
            }
        } else if (std::abs(pos - last_pos_) > 0.0015 && (step_ != Step::Done || s != core::ControllerState::Idle)) {
            // Moved by something else. (After saving, a GRBL board shows its position in the new scale without moving)
            net_ = 0.0;
            if (step_ == Step::Test) restart("The axis was moved.");
            if (step_ == Step::Measure) moved_since_ = true;
        }
        last_pos_ = pos;
    }

    // Steps/mm that makes the machine go as far as it says; 0 without a usable measurement
    double newSteps() const {
        if (!(measured_mm > 0.0) || !std::isfinite(measured_mm)) return 0.0;
        const double n = std::round(steps_ * std::abs(travelled_) / measured_mm * 1000.0) / 1000.0;
        return (n >= kMinSteps && n <= kMaxSteps) ? n : 0.0;
    }

    static Hint hint(double old_steps, double new_steps) {
        if (!(old_steps > 0.0) || !(new_steps > 0.0)) return Hint::None;
        const double r = new_steps / old_steps;
        if (std::abs(r - 1.0) < 0.0002) return Hint::Matches;
        if (std::abs(r - 1.0) <= 0.1) return Hint::None;
        const double big = std::max(r, 1.0 / r);
        if (std::abs(big / 25.4 - 1.0) < 0.03) return Hint::Inches;
        for (double f : {2.0, 4.0, 5.0, 8.0, 10.0, 16.0, 32.0}) {
            if (std::abs(big / f - 1.0) < 0.03) return Hint::Microsteps;
        }
        return Hint::Large;
    }

    bool save(core::IMotionController& controller) {
        const double n = newSteps();
        if (step_ != Step::Measure || !(n > 0.0)) return false;
        return store(controller, steps_, n);
    }

    bool undo(core::IMotionController& controller) {
        if (step_ != Step::Done || undone_) return false;
        const double before = old_steps_;
        if (!store(controller, new_steps_, old_steps_)) return false;
        old_steps_ = before;
        undone_ = true;
        return true;
    }
    bool undone() const { return undone_; }

    StepsCalibration() = default;

private:
    StepsCalibration(size_t a, bool pos, double dist, double feed)
        : axis(a), positive(pos), distance_mm(dist), feed_mm_min(feed) {}

    bool store(core::IMotionController& controller, double from, double to) {
        const auto t = controller.getTelemetry();
        if (!canMove(t) || !writeStepsPerMm(controller, t.board_firmware_planned, axis, to)) {
            note_ = "Not saved: the machine must be idle";
            if (!t.active_fault_message.empty()) note_ += " (" + t.active_fault_message + ")";
            return false;
        }
        net_ *= from / to; // The way back is the same number of steps
        old_steps_ = from;
        new_steps_ = to;
        undone_ = false;
        note_.clear();
        step_ = Step::Done;
        last_pos_ = controller.getTelemetry().machine_pos_mm[axis];
        return true;
    }

    void finishMove(double moved) {
        const Move what = moving_;
        moving_ = Move::None;
        net_ += moved;
        const double tolerance = std::max(0.02, 1.5 / steps_);
        const bool complete = std::abs(moved - target_) <= tolerance;
        if (what == Move::Back) {
            if (complete) net_ = 0.0;
            return;
        }
        if (!complete) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "The move ended after %.2f of %.2f: it was stopped, or a soft limit is in the way.",
                          std::abs(moved), std::abs(target_));
            restart(buf);
            return;
        }
        if (what == Move::TakeUp) {
            step_ = Step::Test;
        } else {
            travelled_ = moved;
            measured_mm = 0.0;
            moved_since_ = false;
            step_ = Step::Measure;
        }
    }

    void restart(const std::string& why) {
        if (step_ == Step::Test || step_ == Step::TakeUp) {
            step_ = Step::TakeUp;
            note_ = why + " Start again with the first move.";
        } else {
            note_ = why;
        }
    }

    Step        step_ = Step::Off;
    Move        moving_ = Move::None;
    std::string note_, board_id_;
    double      target_ = 0.0, start_ = 0.0, last_pos_ = 0.0;
    double      steps_ = 0.0;       // Steps/mm during the test move
    double      travelled_ = 0.0;
    double      net_ = 0.0;         // Sum of the wizard's own moves
    double      old_steps_ = 0.0, new_steps_ = 0.0;
    bool        moved_since_ = false, undone_ = false;
};

} // namespace rnr::ui
