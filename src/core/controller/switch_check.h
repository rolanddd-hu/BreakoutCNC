#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rnr::core {

// End stop check: every home and limit switch of the machine is pressed by hand once, on request, before homing is
// possible. The result is saved with the pin and polarity it was made with: changing one of them locks homing again.
enum class SwitchCheckPhase : uint8_t {
    None,         // Not running
    WaitReleased, // The switch must read "not pressed" first
    WaitPressed,  // Press this switch (and no other input may react)
    WaitFreed,    // Release it again
};

struct SwitchCheckItem {
    std::string label;           // "X home + limit-"
    std::string input;           // "IN5", or "X limit input" on a GRBL-family board
    bool        checked = false;
};

struct SwitchCheckStatus {
    std::vector<SwitchCheckItem> items;
    bool             active  = false;
    size_t           current = 0; // Item being checked
    SwitchCheckPhase phase   = SwitchCheckPhase::None;
    std::string      notice;      // Another input reacted, why the check ended
    std::string      homing_blocked; // Why homing all axes is refused, empty = possible
};

} // namespace rnr::core
