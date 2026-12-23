// MachineController: End stop check, which unlocks homing (the class is split by topic; see machine_controller.h)
#include "core/controller/machine_controller_internal.h"

namespace rnr::core {

using namespace mc_detail;

namespace {

constexpr auto kReleasedFor = std::chrono::milliseconds(200); // Quiet for this long counts as released
constexpr auto kPressedFor  = std::chrono::milliseconds(50);  // Contact bounce and noise are shorter

constexpr const char* kProfileKey = "switches_checked"; // GRBL-family boards: "XYZ;5:0" = axes and limit polarity ($5; FluidNC: the limit pins)

} // namespace

// The switches of the machine, one entry for each switch to press. A home switch that is also the limit switch at that
// end is one switch. Axes that share an input (switches in series) are still pressed one by one.
std::vector<MachineController::SwitchDef> MachineController::switchListLocked() const {
    std::vector<SwitchDef> list;
    if (firmwareBoardSelectedLocked()) {
        // The board homes with its limit switches. A has one only when the board homes it ($44-$47 of grblHAL,
        // homing/cycle of FluidNC)
        const size_t n = fw_ ? std::min<size_t>(fw_->firmware().axis_count, 4) : 3;
        bool a_homed = false;
        if (fw_) {
            for (const auto& it : fw_->settings().items) {
                if (it.id == "44" || it.id == "45" || it.id == "46" || it.id == "47") {
                    a_homed = a_homed || (std::atoi(it.value.c_str()) & 8) != 0;
                }
                if (it.id == "/axes/a/homing/cycle") a_homed = std::atoi(it.value.c_str()) > 0;
            }
        }
        for (size_t a = 0; a < n; ++a) {
            if (a == 3 && !a_homed) continue;
            SwitchDef d;
            d.axis = a;
            d.letter = kAxisNames[a][0];
            list.push_back(d);
        }
        return list;
    }
    for (size_t a = 0; a < 4; ++a) {
        const auto& ax = config_.axes[a];
        const uint8_t home_side_pin = ax.homing_dir_negative ? ax.limit_minus_pin : ax.limit_plus_pin;
        const bool home_side_inv    = ax.homing_dir_negative ? ax.limit_minus_invert : ax.limit_plus_invert;
        const uint8_t home_side     = ax.homing_dir_negative ? kSwLimitMinus : kSwLimitPlus;
        const bool shared = ax.home_pin != 0 && home_side_pin == ax.home_pin && home_side_inv == ax.home_invert;
        auto add = [&](uint8_t functions, uint8_t pin, bool invert) {
            if (pin == 0) return;
            SwitchDef d;
            d.axis = a;
            d.functions = functions;
            d.pin = pin;
            d.invert = invert;
            list.push_back(d);
        };
        add(static_cast<uint8_t>(kSwHome | (shared ? home_side : 0)), ax.home_pin, ax.home_invert);
        if (!(shared && home_side == kSwLimitMinus)) add(kSwLimitMinus, ax.limit_minus_pin, ax.limit_minus_invert);
        if (!(shared && home_side == kSwLimitPlus)) add(kSwLimitPlus, ax.limit_plus_pin, ax.limit_plus_invert);
    }
    return list;
}

std::string MachineController::firmwareSwitchKeyLocked() const {
    // The limit polarity belongs to the result: with another one the switch would read the other way round
    std::string polarity = "-";
    if (fw_) {
        std::string pins; // FluidNC has no $5: the polarity is part of each pin ("gpio.5:low:pu")
        for (const auto& it : fw_->settings().items) {
            if (it.id == "5") polarity = it.value;
            if (it.id.rfind("/axes/", 0) == 0 && it.id.size() > 6 && it.id.find("/limit_") != std::string::npos &&
                it.value != "NO_PIN") {
                pins += (pins.empty() ? "" : " ") + std::string(1, it.id[6]) + "=" + it.value;
            }
        }
        if (!pins.empty()) polarity = pins;
    }
    return ";5:" + polarity;
}

bool MachineController::switchCheckedLocked(const SwitchDef& d) const {
    if (d.letter != 0) {
        const auto p = config_.board_profiles.find(config_.board_id);
        if (p == config_.board_profiles.end()) return false;
        const std::string v = p->second.get(kProfileKey);
        const size_t sep = v.find(';');
        return sep != std::string::npos && v.substr(sep) == firmwareSwitchKeyLocked() && v.find(d.letter) < sep;
    }
    const auto& ax = config_.axes[d.axis];
    const uint8_t code = AxisConfig::switchCode(d.pin, d.invert);
    return (!(d.functions & kSwHome) || ax.home_checked == code) &&
           (!(d.functions & kSwLimitMinus) || ax.limit_minus_checked == code) &&
           (!(d.functions & kSwLimitPlus) || ax.limit_plus_checked == code);
}

void MachineController::setSwitchCheckedLocked(const SwitchDef& d, bool checked) {
    if (d.letter != 0) {
        auto& p = config_.board_profiles[config_.board_id];
        const std::string v = p.get(kProfileKey), key = firmwareSwitchKeyLocked();
        const size_t sep = v.find(';');
        std::string axes = (sep != std::string::npos && v.substr(sep) == key) ? v.substr(0, sep) : std::string();
        axes.erase(std::remove(axes.begin(), axes.end(), d.letter), axes.end());
        if (checked) axes += d.letter;
        p.set(kProfileKey, axes + key);
    } else {
        auto& ax = config_.axes[d.axis];
        const uint8_t code = checked ? AxisConfig::switchCode(d.pin, d.invert) : static_cast<uint8_t>(0);
        if (d.functions & kSwHome) ax.home_checked = code;
        if (d.functions & kSwLimitMinus) ax.limit_minus_checked = code;
        if (d.functions & kSwLimitPlus) ax.limit_plus_checked = code;
    }
    ++config_.switch_check_revision;
}

std::string MachineController::switchLabel(const SwitchDef& d) {
    std::string s = kAxisNames[d.axis];
    if (d.letter != 0) return s + " limit / home";
    if (d.functions & kSwHome) s += " home";
    if (d.functions & kSwLimitMinus) s += (d.functions & kSwHome) ? " + limit-" : " limit-";
    if (d.functions & kSwLimitPlus) s += (d.functions & kSwHome) ? " + limit+" : " limit+";
    return s;
}

std::string MachineController::switchInput(const SwitchDef& d) {
    return d.letter != 0 ? std::string(1, d.letter) + " limit input" : "IN" + std::to_string(d.pin);
}

std::string MachineController::homingBlockedLocked(int axis) const {
    if (telemetry_.simulator_mode) return {}; // No machine, no switches
    if (switch_check_.active) return "the end stop check is running";
    const auto list = switchListLocked();
    if (!firmwareBoardSelectedLocked()) {
        std::string missing;
        for (size_t a = 0; a < 3; ++a) {
            if ((axis < 0 || static_cast<size_t>(axis) == a) && config_.axes[a].home_pin == 0) {
                missing += (missing.empty() ? "" : ", ") + std::string(kAxisNames[a]);
            }
        }
        if (axis == 3 && config_.axes[3].home_pin == 0) missing = "A";
        if (!missing.empty()) return "no home switch input is configured for " + missing + " (Limits & Homing)";
    }
    std::string open;
    for (const auto& d : list) {
        if (!switchCheckedLocked(d)) open += (open.empty() ? "" : ", ") + switchLabel(d);
    }
    if (!open.empty()) {
        return "the end stops have not all been checked. Run the End Stop Check in Limits & Homing. Open: " + open;
    }
    return {};
}

// ============================================================================
// Running the check
// ============================================================================
bool MachineController::startSwitchCheck(bool all) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (switch_check_.active) return true;
    auto refuse = [&](const char* why) {
        telemetry_.active_fault_message = std::string("End stop check: ") + why;
        return false;
    };
    if (telemetry_.simulator_mode) return refuse("connect the machine first, the simulator has no switches");
    if (!(firmwareBoardSelectedLocked() ? fwReadyLocked() : board_->isOpen())) return refuse("connect the board first");
    if (jobActiveLocked(true) || (script_runner_ && script_runner_->isRunning())) {
        return refuse("not possible while the machine is moving or a job or script is active");
    }
    const auto list = switchListLocked();
    if (list.empty()) return refuse("no home or limit switch inputs are configured (Limits & Homing)");
    // Hands are at the switches: the machine stays in E-stop, in which nothing moves
    if (telemetry_.state != ControllerState::EStop) faultLocked("End stop check: E-stop on, nothing can move");
    if (all) {
        for (const auto& d : list) setSwitchCheckedLocked(d, false);
    }
    switch_check_ = {};
    switch_check_.active = true;
    nextSwitchLocked();
    return true;
}

void MachineController::cancelSwitchCheck() {
    std::lock_guard<std::mutex> lock(mutex_);
    endSwitchCheckLocked("The check was cancelled.");
}

void MachineController::endSwitchCheckLocked(const std::string& notice) {
    if (!switch_check_.active) return;
    switch_check_ = {};
    switch_check_.notice = notice;
}

void MachineController::nextSwitchLocked() {
    const auto list = switchListLocked();
    for (size_t i = 0; i < list.size(); ++i) {
        if (switchCheckedLocked(list[i])) continue;
        switch_check_.current = list[i];
        switch_check_.phase = SwitchCheckPhase::WaitReleased;
        switch_check_.since = {};
        switch_check_.notice.clear();
        return;
    }
    endSwitchCheckLocked("Every end stop works: homing is unlocked. Press RESET E-STOP to use the machine.");
}

void MachineController::tickSwitchCheckLocked() {
    const auto list = switchListLocked();
    auto& sc = switch_check_;
    telemetry_.homing_locked = !telemetry_.simulator_mode &&
        (sc.active || std::any_of(list.begin(), list.end(), [&](const SwitchDef& d) { return !switchCheckedLocked(d); }));
    if (!sc.active) return;
    if (telemetry_.state != ControllerState::EStop) {
        endSwitchCheckLocked("The check ended because the E-stop was reset. Switches already checked stay checked.");
        return;
    }
    // A pressed limit switch raised a hard limit alarm: GRBL is silent until a soft reset, and in alarm after it reports
    // the switches without tripping again. Not at once: the board path ignores a reset that follows another too closely.
    if (sc.reset_board_at != Clock::time_point{} && Clock::now() >= sc.reset_board_at) {
        sc.reset_board_at = {};
        if (fw_ && fw_->isOpen()) fw_->emergencyStop();
    }

    // The settings may have changed meanwhile: go on with a switch that is still in the list
    if (std::find(list.begin(), list.end(), sc.current) == list.end()) {
        nextSwitchLocked();
        return;
    }

    // Raw inputs: IN1..IN12 as bits, or the letters X Y Z A P D ... a GRBL-family board reports
    uint32_t inputs = telemetry_.inputs_bitmask;
    uint32_t target = sc.current.pin ? 1u << (sc.current.pin - 1) : 0u;
    bool on = evaluatePinStateLocked(sc.current.pin, sc.current.invert);
    if (sc.current.letter != 0) {
        inputs = 0;
        if (fw_) {
            // The board reports its inputs a few times a second only: the same report twice is one reading
            if (fw_->feedback().reports == sc.report) return;
            sc.report = fw_->feedback().reports;
            for (char ch : fw_->feedback().pins) if (ch >= 'A' && ch <= 'Z') inputs |= 1u << (ch - 'A');
        }
        target = 1u << (sc.current.letter - 'A');
        on = (inputs & target) != 0;
    }
    // True once every reading has been `state` for at least `time`. That counts from the first such reading: counted from
    // the last other one, a single reading (noise) would be enough after a tick that came late
    const auto now = Clock::now();
    auto lasted = [&](bool state, std::chrono::milliseconds time) {
        if (!state) sc.since = {};
        else if (sc.since == Clock::time_point{}) sc.since = now;
        return state && now - sc.since >= time;
    };
    switch (sc.phase) {
        case SwitchCheckPhase::WaitReleased:
        case SwitchCheckPhase::WaitFreed:
            if (lasted(!on, kReleasedFor)) {
                if (sc.phase == SwitchCheckPhase::WaitFreed) {
                    setSwitchCheckedLocked(sc.current, true);
                    nextSwitchLocked();
                    return;
                }
                sc.baseline = inputs;
                sc.phase = SwitchCheckPhase::WaitPressed;
                sc.since = {};
            }
            break;
        case SwitchCheckPhase::WaitPressed: {
            const uint32_t others = (inputs ^ sc.baseline) & ~target;
            if (others != 0) {
                std::string names;
                for (int i = 0; i < 32; ++i) {
                    if (!((others >> i) & 1u)) continue;
                    names += (names.empty() ? "" : ", ") +
                             (sc.current.letter != 0 ? std::string(1, static_cast<char>('A' + i)) + " input" : "IN" + std::to_string(i + 1));
                }
                sc.notice = names + (on ? " reacted together with " : " reacted, not ") + switchInput(sc.current) +
                            ". Check the wiring and the pin settings, or press the right switch.";
                sc.since = {};
            } else if (lasted(on, kPressedFor)) {
                sc.phase = SwitchCheckPhase::WaitFreed;
                sc.since = {};
                sc.notice.clear();
            }
            break;
        }
        case SwitchCheckPhase::None: break;
    }
}

SwitchCheckStatus MachineController::getSwitchCheck() const {
    std::lock_guard<std::mutex> lock(mutex_);
    SwitchCheckStatus s;
    const auto list = switchListLocked();
    for (size_t i = 0; i < list.size(); ++i) {
        s.items.push_back({switchLabel(list[i]), switchInput(list[i]), switchCheckedLocked(list[i])});
        if (switch_check_.active && list[i] == switch_check_.current) s.current = i;
    }
    s.active = switch_check_.active;
    s.phase  = switch_check_.active ? switch_check_.phase : SwitchCheckPhase::None;
    s.notice = switch_check_.notice;
    s.homing_blocked = homingBlockedLocked(-1);
    return s;
}

} // namespace rnr::core
