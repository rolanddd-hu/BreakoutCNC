#pragma once
#include <algorithm>
#include <array>
#include <cstddef>

namespace rnr::ui {

// Fraction of each axis' maximum speed for a jog: the Jog Speed setting, or the full speed (rapid) with Shift held.
// The controller multiplies it with the axis' own limit, so every axis keeps within its maximum.
inline double jogSpeedRatio(float jog_speed_pct, bool rapid) noexcept {
    return rapid ? 1.0 : std::clamp(static_cast<double>(jog_speed_pct) / 100.0, 0.05, 1.0);
}

// Feed of a step jog (mm/min or deg/min). A rapid step asks for more than any axis can do: the controller limits
// it to the axis' maximum speed.
inline double jogStepFeed(float jog_speed_pct, bool rapid) noexcept {
    return rapid ? 1.0e6 : 3000.0 * (static_cast<double>(jog_speed_pct) / 100.0);
}

// Decides what the jog keys do in a frame. No ImGui and no controller in here, so the rules can be tested.
//  - Continuous: an axis moves while its key is down. The speed is worked out every frame: pressing or releasing
//    Shift during a jog speeds the axis up or slows it down without stopping it.
//  - Step (step mode, or Ctrl held): one step per key press.
//  - While a text field has the keyboard, or in an E-stop, nothing moves. A key that was down at that time, or that
//    made a step, does nothing until it has been released and pressed again: an arrow key held in the MDI history
//    cannot start a jog when the field loses the focus.
class KeyboardJog {
public:
    struct Input {
        std::array<bool, 4> pos_down{}; // X, Y, Z, A
        std::array<bool, 4> neg_down{};
        bool text_input = false;
        bool estop      = false;
        bool step       = false;
        bool a_enabled  = false;
    };
    struct Output {
        bool stop_all = false;             // Stop every continuous jog of the keyboard
        std::array<bool, 4> stop_axis{};   // The key of this axis was released
        std::array<int, 4>  continuous{};  // -1 / +1: jog (sent again every frame), 0 = no
        std::array<int, 4>  steps{};       // -1 / +1: one step
    };

    // The keyboard focus moves between two fields over a few frames in which no text field reports it
    static constexpr int kTextInputGraceFrames = 4;

    Output update(const Input& in) {
        Output out;
        if (in.text_input) grace_ = kTextInputGraceFrames;
        else if (grace_ > 0) --grace_;

        std::array<bool, 8> down{};
        for (size_t a = 0; a < 4; ++a) {
            down[a]     = in.pos_down[a];
            down[a + 4] = in.neg_down[a];
        }
        for (size_t k = 0; k < 8; ++k) {
            if (!down[k]) blocked_[k] = false;
        }

        if (in.text_input || grace_ > 0 || in.estop) {
            blockHeld(down);
            stopContinuous(out);
        } else if (in.step) {
            stopContinuous(out);
            for (size_t a = 0; a < 4; ++a) {
                if (a == 3 && !in.a_enabled) continue;
                if (pressed(a, down)) out.steps[a] = 1;
                else if (pressed(a + 4, down)) out.steps[a] = -1;
            }
            blockHeld(down);
        } else {
            for (size_t a = 0; a < 4; ++a) {
                const bool usable = (a != 3 || in.a_enabled);
                const bool pos = usable && down[a] && !blocked_[a];
                const bool neg = usable && down[a + 4] && !blocked_[a + 4];
                const int dir = (pos == neg) ? 0 : (pos ? 1 : -1);
                if (dir != 0) out.continuous[a] = dir;
                else if (active_[a] != 0) out.stop_axis[a] = true;
                active_[a] = dir;
            }
        }
        return out;
    }

    int  axisDir(size_t axis) const noexcept { return axis < 4 ? active_[axis] : 0; }
    bool active() const noexcept { return active_ != std::array<int, 4>{}; }

private:
    bool pressed(size_t key, const std::array<bool, 8>& down) const noexcept { return down[key] && !blocked_[key]; }
    void blockHeld(const std::array<bool, 8>& down) noexcept {
        for (size_t k = 0; k < 8; ++k) blocked_[k] = down[k];
    }
    void stopContinuous(Output& out) noexcept {
        out.stop_all = active();
        active_ = {};
    }

    std::array<int, 4>  active_{};  // Direction of the running keyboard jog per axis
    std::array<bool, 8> blocked_{}; // Keys to ignore until they are released: X+ Y+ Z+ A+ X- Y- Z- A-
    int grace_ = 0;
};

} // namespace rnr::ui
