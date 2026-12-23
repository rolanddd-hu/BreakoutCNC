#pragma once
// Shared by the firmware_planned_path*.cpp files (one class, split by topic). Not for other code.
#include "core/motion/firmware_planned_path.h"
#include "core/board/board_registry.h"
#include "core/board/grbl/grbl_codes.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rnr::core::motion {

using board::grbl::FirmwareMessage;
using board::grbl::MessageKind;
using board::grbl::Realtime;
using LogDir = transport::ProtocolLogEntry::Dir;

namespace fpp_detail {

constexpr auto kSilenceTimeout   = std::chrono::milliseconds(2500);
constexpr auto kHomingTimeout    = std::chrono::seconds(180);
constexpr auto kIdentifyTimeout  = std::chrono::milliseconds(2500);
// Lost answers (GrblProtocol::sendQuery): asked every so many lines of a job, and when the machine rests this long with
// answers missing
constexpr int  kJobQueryLines   = 200;
constexpr auto kLostAnswerTime  = std::chrono::milliseconds(1000);
constexpr auto kLostAnswerAgain = std::chrono::seconds(5);
constexpr auto kSettingsTimeout  = std::chrono::seconds(6);
constexpr auto kHoldTimeout      = std::chrono::seconds(10);
constexpr auto kResetTimeout     = std::chrono::seconds(3);
constexpr auto kJogDropTime      = std::chrono::milliseconds(400); // At rest this long: unanswered jog lines were dropped
constexpr auto kHungTime         = std::chrono::milliseconds(700); // At rest this long in "Jog" / "Hold:1" after a cancel / feed hold: hung
// Tuned on a grblHAL board: it takes about 0.1 s of motion out of its planner in advance, and with a lead of 0.10 s
// slow jogs ran at 55 to 95 % of their speed (GRBL_FAMILY_PLAN 9.2)
constexpr double kJogLeadTime_s  = 0.20;
constexpr double kJogChunkTime_s = 0.05;
inline constexpr char kAxis[4] = {'X', 'Y', 'Z', 'A'};

inline bool isMotion(SegmentType t) {
    return t == SegmentType::RapidMove || t == SegmentType::CutLinear || t == SegmentType::CutArcCW ||
           t == SegmentType::CutArcCCW;
}

inline std::string fmt(double v) {
    return GcodeEmitter::num(v, 3);
}

} // namespace fpp_detail

} // namespace rnr::core::motion
