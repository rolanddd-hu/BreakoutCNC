// MachineController: Program loading, MDI, job planning and execution (the class is split by topic; see machine_controller.h)
#include "core/controller/machine_controller_internal.h"

namespace rnr::core {

using namespace mc_detail;

// ============================================================================
// Program loading & MDI
// ============================================================================
void MachineController::setProgramLocked(std::shared_ptr<const gcode::ParseResult> program) {
    program_ = program ? std::move(program) : std::make_shared<const gcode::ParseResult>();
    telemetry_.total_segments = program_->segments.size();
    slice_->dropJobPlanLocked();
}

std::shared_ptr<const gcode::ParseResult> MachineController::getProgram() const {
    const auto wait_start = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    diag::controllerReadWait().add(Clock::now() - wait_start);
    return program_;
}

bool MachineController::loadGCodeString(const std::string& gcode_text) {
    gcode::ParseOptions opts;
    std::array<double, 4> work_offset{};
    SurfaceHeightMap map;
    bool warp = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (jobActiveLocked(true)) {
            telemetry_.active_fault_message = "Stop the current job before loading a new program";
            return false;
        }
        opts.dwell_p_milliseconds = config_.dwell_p_milliseconds;
        opts.tool_length_mode     = config_.tool_table.mode;
        opts.initial_workspace    = kActiveWorkspace;
        opts.start_unknown        = true;
        work_offset = telemetry_.work_offset_mm;
        warp = telemetry_.surface_compensation_active && surface_height_map_.is_valid;
        map = surface_height_map_;
    }

    // Parsing (and warping) large files happens without holding the controller lock
    auto parsed = std::make_shared<gcode::ParseResult>(
        gcode::GCodeParser::parse(gcode_text, {0.0, 0.0, 0.0, 0.0}, 0.3, work_offset, opts));
    if (parsed->segments.empty() && !parsed->hasErrors()) {
        // Nothing to run and nothing to show: keep the loaded program
        std::lock_guard<std::mutex> lock(mutex_);
        telemetry_.active_fault_message = "The program has no moves: nothing was loaded";
        return false;
    }
    const std::shared_ptr<const gcode::ParseResult> active = warp ? warpProgram(*parsed, map) : parsed;

    std::lock_guard<std::mutex> lock(mutex_);
    if (jobActiveLocked(true)) {
        telemetry_.active_fault_message = "Stop the current job before loading a new program";
        return false;
    }
    unwarped_program_ = parsed;
    program_text_ = std::make_shared<const std::string>(gcode_text);
    program_reparse_needed_ = false;
    job_start_ = {};
    setProgramLocked(active);
    if (!warp) telemetry_.surface_compensation_active = false;

    telemetry_.active_gcode_line_index = 0;
    telemetry_.active_segment_index    = 0;
    telemetry_.segment_progress_0_to_1 = 0.0f;
    telemetry_.job_elapsed_seconds     = 0.0;
    telemetry_.pending_tool_number     = 0;
    telemetry_.pending_tool_description.clear();
    slice_->clearQueuedMotion();

    if (parsed->hasErrors()) {
        telemetry_.active_fault_message = "Program has " + std::to_string(parsed->errors.size()) +
                                          " error(s) and cannot run. " + parsed->firstErrorText();
    } else if (telemetry_.state != ControllerState::EStop && telemetry_.state != ControllerState::Disconnected) {
        telemetry_.active_fault_message.clear();
    }

    // Scan for initial commanded spindle speed (S word or M3 S...)
    for (const auto& seg : parsed->segments) {
        if (seg.spindle_rpm > 0) {
            setProgramSpindleRpmLocked(seg.spindle_rpm, true, false);
            break;
        }
    }

    return true; // Loaded (a program with errors is shown, but Cycle Start refuses it)
}

bool MachineController::executeMdiCommand(const std::string& gcode_line) {
    if (gcode_line.empty()) return false;

    std::vector<gcode::GCodeWord> words;
    std::string tok_err;
    const bool tok_ok = gcode::tokenizeBlock(gcode_line, words, nullptr, &tok_err);

    std::lock_guard<std::mutex> lock(mutex_);
    if (!tok_ok) {
        telemetry_.active_fault_message = "MDI rejected: " + tok_err;
        return false;
    }
    if (!readyForCommandLocked(true, "MDI")) {
        return false;
    }
    telemetry_.last_mdi_command = gcode_line;

    auto hasG = [&](double g) {
        for (const auto& w : words) if (w.letter == 'G' && std::abs(w.value - g) < 1e-3) return true;
        return false;
    };
    auto hasM = [&](int m) {
        for (const auto& w : words) if (w.letter == 'M' && static_cast<int>(std::lround(w.value)) == m) return true;
        return false;
    };
    auto wordValue = [&](char letter, double& out) {
        for (const auto& w : words) if (w.letter == letter) { out = w.value; return true; }
        return false;
    };
    // Each MDI command is parsed on its own, so a rotation would not reach the next command
    if (hasG(68)) {
        telemetry_.active_fault_message = "MDI rejected: G68 rotation works only inside a program";
        return false;
    }
    const double unit_scale = hasG(20) || hasG(70) ? 25.4 : 1.0;

    // Custom M-code macros M100..M999 (e.g. M101.lua)
    for (const auto& w : words) {
        const int m_num = static_cast<int>(std::lround(w.value));
        if (w.letter == 'M' && m_num >= 100 && m_num <= 999) {
            if (!config_.scripting.enabled || !script_runner_) {
                telemetry_.active_fault_message = "MDI rejected: scripting is disabled (M" + std::to_string(m_num) + ")";
                return false;
            }
            const std::string macro_path = config_.scripting.scripts_dir + "/macros/M" + std::to_string(m_num) + ".lua";
            const std::string resolved = scripting::resolveScriptPath(macro_path);
            if (resolved.empty()) {
                telemetry_.active_fault_message = "MDI rejected: macro M" + std::to_string(m_num) + " not found";
                return false;
            }
            return script_runner_->runFileAsync(resolved);
        }
    }

    // G54..G59 and G43 / G49 take effect before the motion of the same block is parsed. If the block is then
    // refused (bad word, soft limit, unhomed axis), they are undone: a refused command changes nothing.
    const uint8_t  wcs_before      = telemetry_.active_workspace;
    const uint16_t tlo_tool_before = telemetry_.active_tlo_tool;
    const double   tlo_mm_before   = telemetry_.active_tlo_mm;
    bool mdi_accepted = false;
    struct MdiRollback {
        std::function<void()> undo;
        ~MdiRollback() { undo(); }
    } rollback{[&] {
        if (mdi_accepted) return;
        if (telemetry_.active_workspace == wcs_before && telemetry_.active_tlo_tool == tlo_tool_before &&
            telemetry_.active_tlo_mm == tlo_mm_before) return;
        telemetry_.active_workspace = wcs_before;
        config_.active_workspace    = wcs_before;
        telemetry_.active_tlo_tool  = tlo_tool_before;
        telemetry_.active_tlo_mm    = tlo_mm_before;
        bumpWorkspaceRevisionLocked();
        refreshWorkFrameLocked();
    }};

    // Workspace selection G54 .. G59
    for (int w = 0; w < 6; ++w) {
        if (hasG(54.0 + w)) {
            telemetry_.active_workspace = static_cast<uint8_t>(w);
            config_.active_workspace    = static_cast<uint8_t>(w);
            bumpWorkspaceRevisionLocked();
            refreshWorkFrameLocked();
            break;
        }
    }

    // Tool length offset G43 H<n> / G49 (applied before any motion on the same block)
    if (hasG(44) || hasG(43.1)) {
        telemetry_.active_fault_message = "MDI rejected: only G43 H<n> / G49 tool length offsets are supported";
        return false;
    }
    if (hasG(43)) {
        double h_val = static_cast<double>(telemetry_.current_tool_number);
        wordValue('H', h_val);
        const long h = std::lround(h_val);
        if (h < 0 || h > 255 || !setToolLengthOffsetLocked(static_cast<uint16_t>(h))) {
            if (h < 0 || h > 255) telemetry_.active_fault_message = "MDI rejected: G43 H value out of range";
            return false;
        }
    } else if (hasG(49)) {
        setToolLengthOffsetLocked(0);
    }

    // G10 L2 / L20 P1..P6: set work coordinate system offsets
    if (hasG(10)) {
        double l_val = 0.0, p_val = 0.0;
        if (!wordValue('L', l_val) || !wordValue('P', p_val) ||
            (std::lround(l_val) != 2 && std::lround(l_val) != 20) || p_val < 1.0 || p_val > 6.0)
        {
            telemetry_.active_fault_message = "MDI rejected: only G10 L2/L20 P1..P6 is supported";
            return false;
        }
        const bool l20 = (std::lround(l_val) == 20);
        const uint8_t target_wcs = static_cast<uint8_t>(std::lround(p_val) - 1);
        const char letters[4] = {'X', 'Y', 'Z', 'A'};
        std::array<double, 4> offsets = telemetry_.workspace_offsets_mm[target_wcs];
        for (size_t a = 0; a < 4; ++a) {
            double v = 0.0;
            if (wordValue(letters[a], v)) {
                if (a < 3) v *= unit_scale; // A is in degrees
                // L2: offset value given directly. L20: offset such that the current tool tip reads `v`.
                offsets[a] = l20 ? wcsOffsetForLocked(a, v) : v;
                if (!workOffsetAllowedLocked(offsets[a])) return false;
            }
        }
        telemetry_.workspace_offsets_mm[target_wcs] = offsets;
        config_.workspace_offsets_mm = telemetry_.workspace_offsets_mm;
        bumpWorkspaceRevisionLocked();
        refreshWorkFrameLocked();
        mdi_accepted = true;
        return true;
    }

    // G92: make the current position read as the given work coordinates (adjusts the active WCS offset)
    if (hasG(92)) {
        const char letters[4] = {'X', 'Y', 'Z', 'A'};
        bool any = false, z_set = false;
        std::array<double, 4> offsets = telemetry_.workspace_offsets_mm[telemetry_.active_workspace];
        for (size_t a = 0; a < 4; ++a) {
            double v = 0.0;
            if (wordValue(letters[a], v)) {
                any = true;
                if (a < 3) v *= unit_scale;
                offsets[a] = wcsOffsetForLocked(a, v);
                if (!workOffsetAllowedLocked(offsets[a])) return false;
                z_set |= a == 2;
            }
        }
        if (!any) {
            telemetry_.active_fault_message = "MDI rejected: G92 needs at least one axis word";
            return false;
        }
        telemetry_.workspace_offsets_mm[telemetry_.active_workspace] = offsets;
        if (z_set) telemetry_.thc_z_offset_mm = 0.0;
        config_.workspace_offsets_mm = telemetry_.workspace_offsets_mm;
        bumpWorkspaceRevisionLocked();
        refreshWorkFrameLocked();
        mdi_accepted = true;
        return true;
    }

    gcode::ParseOptions opts;
    opts.dwell_p_milliseconds = config_.dwell_p_milliseconds;
    opts.initial_feed_mm_min  = mdi_feed_mm_min_;
    opts.tool_length_mode     = config_.tool_table.mode;
    opts.initial_workspace    = telemetry_.active_workspace;
    auto mdi_res = gcode::GCodeParser::parse(gcode_line, telemetry_.work_pos_mm, 0.3, telemetry_.work_offset_mm, opts);
    if (mdi_res.hasErrors()) {
        telemetry_.active_fault_message = "MDI rejected: " + mdi_res.errors.front().text;
        return false;
    }
    if (telemetry_.pending_tool_number > 0) {
        // It would take the place of the waiting one, and the program would go on with the wrong tool
        for (const auto& seg : mdi_res.segments) {
            if (seg.type != SegmentType::ToolChange) continue;
            telemetry_.active_fault_message = "MDI rejected: a tool change is already waiting (T" +
                                              std::to_string(telemetry_.pending_tool_number) + "). Finish or stop it first.";
            return false;
        }
    }
    double f_val = 0.0;
    if (wordValue('F', f_val) && f_val > 0.0) {
        mdi_feed_mm_min_ = f_val * unit_scale; // Feed rate is modal across MDI commands
    }
    if (!telemetry_.simulator_mode && config_.require_homing) {
        for (size_t a = 0; a < 4; ++a) {
            if (((mdi_res.machine_axes_used >> a) & 1U) && !telemetry_.axis_homed[a]) {
                telemetry_.active_fault_message = std::string("MDI rejected: machine-coordinate move on unhomed axis ") + kAxisNames[a];
                return false;
            }
        }
    }

    // Soft limits for every move of this command
    for (const auto& seg : mdi_res.segments) {
        if (seg.type == SegmentType::RapidMove || seg.type == SegmentType::CutLinear ||
            seg.type == SegmentType::CutArcCW || seg.type == SegmentType::CutArcCCW) {
            if (!checkLinearMoveLocked(seg.start_xyza_mm, seg.end_xyza_mm)) return false;
        }
    }
    // All of it is planned at once: with a decimal point forgotten (G1 X100000 F1) that took all memory, and the program
    // stood still
    double seconds = 0.0;
    for (const auto& seg : mdi_res.segments) {
        double move_s = 0.0;
        for (size_t a = 0; a < 4; ++a) {
            const double way = std::abs(seg.end_xyza_mm[a] - seg.start_xyza_mm[a]);
            move_s = std::max(move_s, way / planner::TrajectoryPlanner::motionVelocityLimit(config_, a));
        }
        if (seg.type != SegmentType::RapidMove) move_s = std::max(move_s, seg.length_mm / std::max(0.05, seg.feed_mm_min / 60.0));
        seconds += move_s + seg.dwell_seconds;
    }
    if (seconds > kMaxMdiSeconds) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "MDI rejected: this would take %.0f hours. Check the distance and the feed rate", seconds / 3600.0);
        telemetry_.active_fault_message = buf;
        return false;
    }

    // S word: update commanded spindle speed
    double s_val = 0.0;
    if (wordValue('S', s_val) && s_val > 0.0) {
        setProgramSpindleRpmLocked(clampRpm(static_cast<uint32_t>(std::lround(s_val))), true, true);
    }

    // Spindle / torch & coolant M-codes
    bool outputs_changed = false;
    if (hasM(3) || hasM(4)) {
        if (!telemetry_.dry_run_mode) {
            if (config_.vfd.enabled && !vfd_controller_.isConnected()) {
                faultLocked("Huanyang VFD is not responding (offline). Spindle cannot start.");
                return false;
            }
            telemetry_.torch_or_spindle_on = true;
            telemetry_.outputs_bitmask |= core::OutputBit::OUT1_TorchOrSpindle;
            if (config_.is_mill && hasM(4)) {
                telemetry_.outputs_bitmask |= core::OutputBit::OUT2_SpindleDir;
            } else if (config_.is_mill) {
                telemetry_.outputs_bitmask &= ~core::OutputBit::OUT2_SpindleDir;
            }
            manual_spindle_requested_ = true;
            outputs_changed = true;
        }
    }
    if (hasM(5)) {
        telemetry_.torch_or_spindle_on = false;
        telemetry_.outputs_bitmask &= ~core::OutputBit::OUT1_TorchOrSpindle;
        if (config_.is_mill) telemetry_.outputs_bitmask &= ~core::OutputBit::OUT2_SpindleDir;
        manual_spindle_requested_ = false;
        outputs_changed = true;
    }
    if (hasM(7)) { telemetry_.outputs_bitmask |= core::OutputBit::OUT4_MistCoolant;  outputs_changed = true; }
    if (hasM(8) || hasM(9)) air_off_at_ = {}; // By hand from here on
    if (hasM(8)) { telemetry_.outputs_bitmask |= core::OutputBit::OUT3_FloodCoolant; outputs_changed = true; }
    if (hasM(9)) {
        telemetry_.outputs_bitmask &= ~(core::OutputBit::OUT3_FloodCoolant | core::OutputBit::OUT4_MistCoolant);
        outputs_changed = true;
    }
    if (outputs_changed && outputsLiveLocked()) {
        setBoardOutputsLocked(telemetry_.outputs_bitmask, config_.limit_override);
    }

    // Motion
    std::vector<ToolpathSegment> moves;
    moves.reserve(mdi_res.segments.size());
    for (auto& seg : mdi_res.segments) {
        if (seg.type == SegmentType::ProgramStop) continue; // M0/M1 have no meaning in MDI
        seg.outputs_mask    = telemetry_.outputs_bitmask;
        seg.workspace_index = telemetry_.active_workspace;
        moves.push_back(seg);
    }
    if (!moves.empty()) {
        mdi_accepted = motionLocked().startManualMoves(moves, ControllerState::Jogging, ManualMovePlan::Mdi);
        if (mdi_accepted && config_.toolChangeIsDwell()) {
            // T2 M6 with an auto toolchanger and no script: nobody confirms the tool, the change is this wait
            for (const auto& seg : moves) {
                if (seg.type == SegmentType::ToolChange) telemetry_.current_tool_number = seg.tool_number;
            }
        }
        return mdi_accepted;
    }
    mdi_accepted = true;
    return true;
}

void MachineController::setNextGCodeLine(size_t line_index) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (motionActiveLocked()) {
        return;
    }
    if (program_->lines.empty()) return;

    const size_t clamped_line = std::min(line_index, program_->lines.size() - 1);
    telemetry_.active_gcode_line_index = clamped_line;
    telemetry_.segment_progress_0_to_1 = 0.0f;
    telemetry_.pending_tool_number     = 0;
    telemetry_.pending_tool_description.clear();
    if (clamped_line == 0) {
        telemetry_.job_elapsed_seconds = 0.0;
        telemetry_.thc_z_offset_mm     = 0.0;
    }

    size_t target_seg = 0;
    if (clamped_line > 0) {
        target_seg = program_->segments.size();
        for (size_t i = 0; i < program_->segments.size(); ++i) {
            if (program_->segments[i].gcode_line >= clamped_line) {
                target_seg = i;
                break;
            }
        }
    }
    telemetry_.active_segment_index = target_seg;
    const bool discard_held_job = telemetry_.state == ControllerState::PausedHold ||
                                  telemetry_.state == ControllerState::ToolChangeHold;
    slice_->forgetJobPositionLocked(discard_held_job);
    if (discard_held_job) telemetry_.state = ControllerState::Idle;
}

// ============================================================================
// Job planning & execution
// ============================================================================
uint8_t MachineController::startWorkspaceLocked() const {
    // A stopped program that had selected another one with G54 ... G59 left that active. Unless the operator has chosen
    // one since, the program starts again in the one it was started in.
    const uint8_t active = telemetry_.active_workspace;
    return (job_start_.valid && active == job_left_workspace_) ? job_start_.workspace : active;
}

MachineController::JobStart MachineController::jobStartLocked(size_t start_seg) const {
    const auto& segs = program_->segments;
    bool moved_before = false; // Has the program moved anything up to here?
    for (size_t i = 0; i < std::min(start_seg, segs.size()) && !moved_before; ++i) {
        moved_before = segs[i].type == SegmentType::RapidMove || segs[i].type == SegmentType::CutLinear ||
                       segs[i].type == SegmentType::CutArcCW || segs[i].type == SegmentType::CutArcCCW;
    }
    JobStart s;
    s.valid      = true;
    s.machine_mm = telemetry_.machine_pos_mm;
    s.workspace  = startWorkspaceLocked();
    s.homed      = telemetry_.axis_homed;
    if (!moved_before || !job_start_.valid) return s; // It begins here

    // It goes on after a stop. An axis it counts from its start goes on from there. One it has not named yet stays where
    // the operator has moved it to meanwhile.
    for (size_t a = 0; a < 4; ++a) {
        const uint8_t bit = static_cast<uint8_t>(1U << a);
        if (job_start_.lost_axes & bit) {
            s.lost_axes |= bit;
            continue;
        }
        const bool counts = (program_->start_relative_axes & bit) != 0;
        const bool moved  = moved_since_job_ && std::abs(telemetry_.machine_pos_mm[a] - job_left_mm_[a]) > 0.01;
        if (counts || !moved) {
            s.machine_mm[a] = job_start_.machine_mm[a];
            s.homed[a]      = job_start_.homed[a];
        }
    }
    return s;
}

void MachineController::noteJobPlaceLocked() {
    const auto st = telemetry_.state;
    if (st == ControllerState::RunningGCode || st == ControllerState::DwellPierce) {
        moved_since_job_ = false;
    } else if (st == ControllerState::Jogging || st == ControllerState::Probing || st == ControllerState::Homing) {
        // Not the moves the program itself asked for: its tool change and its touch-off
        const bool tool_change = telemetry_.pending_tool_number > 0 && !telemetry_.pending_tool_typed;
        if (!tool_change && !pierceTouchOffActiveLocked()) moved_since_job_ = true;
    }
    if (!moved_since_job_) job_left_mm_ = telemetry_.machine_pos_mm;
}

void MachineController::axisHomedLocked(size_t axis) {
    // Homed before as well: the machine coordinates are the same again. Otherwise they are new from here on.
    if (job_start_.valid && !job_start_.homed[axis]) job_start_.lost_axes |= static_cast<uint8_t>(1U << axis);
}

void MachineController::takeProgramFrameLocked(uint8_t workspace, uint16_t tlo_tool, double tlo_mm) {
    bool changed = false;
    if (workspace < 6) {
        job_left_workspace_ = workspace;
        if (workspace != telemetry_.active_workspace) {
            telemetry_.active_workspace = workspace;
            config_.active_workspace    = workspace;
            bumpWorkspaceRevisionLocked();
            changed = true;
        }
    }
    if (config_.tool_table.mode == ToolLengthMode::ToolTable && tlo_tool != kTloInherit &&
        (tlo_tool != telemetry_.active_tlo_tool || std::abs(tlo_mm - telemetry_.active_tlo_mm) > 1e-9)) {
        telemetry_.active_tlo_tool = tlo_tool;
        telemetry_.active_tlo_mm   = tlo_mm;
        changed = true;
    }
    if (changed) refreshWorkFrameLocked();
}

void MachineController::programFinishedLocked() {
    // The next start of a program that begins in the active work coordinate system is in the same one again
    if (job_start_.valid && program_->uses_active_workspace) takeProgramFrameLocked(job_start_.workspace, kTloInherit, 0.0);
    job_start_ = {};
}

planner::FrameContext MachineController::jobFrameLocked(const JobStart* start) const {
    planner::FrameContext f;
    f.enabled           = true;
    f.workspace_offsets = telemetry_.workspace_offsets_mm;
    f.plan_workspace    = telemetry_.active_workspace;
    if (config_.tool_table.mode == ToolLengthMode::ToolTable) {
        f.apply_tool_lengths = true;
        for (const auto& [tool, entry] : config_.tool_table.tools) {
            if (tool < f.tool_lengths.size()) f.tool_lengths[tool] = entry.length_mm;
        }
        f.inherit_tlo_mm = telemetry_.active_tlo_mm;
    }
    // Shares the program's table: stays valid while a job holds the frame, even if a new program is loaded
    f.machine_targets = std::shared_ptr<const std::vector<MachineTarget>>(program_, &program_->machine_targets);
    f.parse_offset_mm = program_->parse_offset_mm;
    f.start_workspace = start ? start->workspace : startWorkspaceLocked();
    if (start) {
        f.start_known      = true;
        f.start_machine_mm = start->machine_mm;
    }
    return f;
}

std::array<double, 4> MachineController::planFramePosLocked() const {
    // Planning frame = spindle frame of the active WCS (work position without the tool length offset)
    std::array<double, 4> p = telemetry_.work_pos_mm;
    p[2] += activeTloLocked();
    return p;
}

bool MachineController::validateProgramForRunLocked(size_t start_seg, const JobStart& start) {
    const auto& prog = *program_;
    if (prog.hasErrors()) {
        telemetry_.active_fault_message = "Cannot start: program has errors. " + prog.firstErrorText();
        return false;
    }
    // Homing, tool table and soft limits: the same checks the program panel lists after loading
    MachineCheckInput in;
    in.frame            = jobFrameLocked(&start);
    in.homed            = telemetry_.axis_homed;
    in.simulator        = telemetry_.simulator_mode;
    in.start_segment    = start_seg;
    in.include_warnings = false;
    in.board_thc        = motionLocked().boardRunsThc();
    fillBoardLimitsLocked(in.board);
    for (size_t a = 0; a < 4; ++a) {
        if (!((start.lost_axes & prog.start_relative_axes) >> a & 1U)) continue;
        telemetry_.active_fault_message = std::string("Cannot start here: the program counts ") + kAxisNames[a] +
                                          " from where it was started (G91 / G92), and homing has changed the machine "
                                          "coordinates since. Start it from the first line.";
        return false;
    }
    const auto check = checkProgramAgainstMachine(prog, config_, in);
    if (!check.start_refusal.empty()) {
        telemetry_.active_fault_message = check.start_refusal;
        return false;
    }
    return true;
}

std::shared_ptr<const ProgramCheckResult> MachineController::getProgramCheck() const {
    std::shared_ptr<const gcode::ParseResult> prog;
    MachineCheckInput in;
    ProgramCheckKey key;
    MachineConfig cfg;
    {
        const auto wait_start = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        diag::controllerReadWait().add(Clock::now() - wait_start);
        prog         = program_;
        in.frame     = jobFrameLocked();
        in.homed     = telemetry_.axis_homed;
        in.simulator = telemetry_.simulator_mode;
        in.board_thc = fw_ && fw_->isOpen() && fw_->boardRunsThc();
        fillBoardLimitsLocked(in.board);
        key.program          = prog.get();
        key.board_thc        = in.board_thc;
        key.board            = in.board;
        key.frame            = in.frame;
        key.homed            = in.homed;
        key.simulator        = in.simulator;
        key.config_revision  = config_revision_;
        key.tool_revision    = config_.tool_table_revision;
        {
            std::lock_guard<std::mutex> check_lock(program_check_mutex_);
            if (program_check_ && key == program_check_key_) return program_check_;
        }
        cfg = config_;
    }
    // Only when the program or one of its inputs changed: a pass over the segments, outside the controller lock
    auto result = std::make_shared<const ProgramCheckResult>(buildProgramCheck(prog, &cfg, in));
    std::lock_guard<std::mutex> check_lock(program_check_mutex_);
    program_check_     = result;
    program_check_key_ = key;
    return result;
}

bool MachineController::ProgramCheckKey::operator==(const ProgramCheckKey& o) const {
    return program == o.program && homed == o.homed && simulator == o.simulator && board_thc == o.board_thc &&
           board == o.board &&
           config_revision == o.config_revision && tool_revision == o.tool_revision &&
           frame.enabled == o.frame.enabled && frame.workspace_offsets == o.frame.workspace_offsets &&
           frame.plan_workspace == o.frame.plan_workspace && frame.apply_tool_lengths == o.frame.apply_tool_lengths &&
           frame.tool_lengths == o.frame.tool_lengths && frame.inherit_tlo_mm == o.frame.inherit_tlo_mm &&
           frame.machine_targets == o.frame.machine_targets && frame.start_workspace == o.frame.start_workspace;
}



// Approach moves before a job (start lift to safe Z, Run From Line, resume in place), in the planning frame of
// job_frame_ (set by the caller). Shared by the slice planner and firmware-planned boards.
std::vector<ToolpathSegment> MachineController::buildJobPrefixLocked(size_t start_from_segment, JobStartMode mode,
                                                                     size_t& program_first, std::array<double, 4>& plan_start) {
    const auto& segs = program_->segments;
    const uint8_t plan_ws = job_frame_.plan_workspace;
    const auto& offsets = job_frame_.workspace_offsets;
    auto isMotion = [](const ToolpathSegment& s) {
        return s.type == SegmentType::RapidMove || s.type == SegmentType::CutLinear ||
               s.type == SegmentType::CutArcCW || s.type == SegmentType::CutArcCCW;
    };

    std::vector<ToolpathSegment> prefix;
    // Planning frame = spindle frame of the active WCS (tool length offsets come from the segments)
    std::array<double, 4> cur = planFramePosLocked();
    plan_start = cur;

    // Safe retract height (configured for the tool tip): never above the Z soft limit of a homed machine
    double safe_z = std::max(cur[2], config_.start_safe_z_mm + activeTloLocked());
    {
        const auto& zax = config_.axes[2];
        if (zax.soft_limits_enabled && telemetry_.axis_homed[2]) {
            const double z_max_work = zax.soft_limit_max_mm - offsets[plan_ws][2] - 0.5;
            safe_z = std::max(cur[2], std::min(safe_z, z_max_work));
        }
    }

    // Scan upcoming segments in the current tool block to check if spindle is required.
    // RULE: Never start spindle before M03 if starting from the beginning (start_from_segment == 0).
    bool spindle_needed = false;
    uint16_t target_spindle_rpm = (telemetry_.commanded_spindle_rpm > 0) ? telemetry_.commanded_spindle_rpm : kFallbackSpindleRpm;
    uint8_t approach_mask = 0;

    const bool is_plasma = plasmaModeLocked();
    // Torch and laser act where they are switched on: only the place the program names will do
    const bool is_beam = !config_.is_mill;
    const bool resume_in_place = mode == JobStartMode::InPlace;
    auto torchOn = [&](size_t i) {
        return i < segs.size() && (segs[i].outputs_mask & core::OutputBit::OUT1_TorchOrSpindle) != 0 &&
               segs[i].type != SegmentType::ToolChange && segs[i].type != SegmentType::ProgramStop;
    };
    // Fresh start, restart after Stop, or jump to a line: find the first segment with physical motion. For a torch or
    // laser a pierce delay (G4 with the output on) counts as well: it belongs to its pierce point
    size_t first_motion = segs.size();
    for (size_t i = start_from_segment; i < segs.size(); ++i) {
        if (isMotion(segs[i]) || (is_beam && start_from_segment > 0 && torchOn(i))) {
            first_motion = i;
            break;
        }
    }

    if (is_plasma) {
        // The torch is no spindle: it is only lit at the point where the program has it on, never while it travels
        const size_t at = (mode == JobStartMode::Approach) ? first_motion : start_from_segment;
        if (torchOn(at) && (start_from_segment > 0 || mode != JobStartMode::Approach)) {
            spindle_needed = true;
            approach_mask  = segs[at].outputs_mask;
            if (segs[at].spindle_rpm > 0) target_spindle_rpm = segs[at].spindle_rpm;
        }
    } else if (start_from_segment > 0 && !is_beam) { // A laser has nothing to spin up: the cut itself switches it on
        bool m3_active_before = false;
        for (size_t i = start_from_segment; i > 0; --i) {
            const auto& s = segs[i - 1];
            if (s.type == SegmentType::ToolChange && config_.tool_change.mode != ToolChangeMode::IgnoreM6) {
                break; // Tool change stops spindle
            }
            if ((s.outputs_mask & core::OutputBit::OUT1_TorchOrSpindle) != 0) {
                m3_active_before = true;
                break;
            }
        }
        if (m3_active_before || telemetry_.torch_or_spindle_on) {
            for (size_t i = start_from_segment; i < segs.size(); ++i) {
                const auto& s = segs[i];
                if (s.type == SegmentType::ToolChange && i > start_from_segment &&
                    config_.tool_change.mode != ToolChangeMode::IgnoreM6) {
                    break; // Do not scan beyond next tool change
                }
                if (s.spindle_rpm > 0) {
                    target_spindle_rpm = s.spindle_rpm;
                }
                if ((s.outputs_mask & core::OutputBit::OUT1_TorchOrSpindle) != 0 ||
                    s.type == SegmentType::CutLinear || s.type == SegmentType::CutArcCW || s.type == SegmentType::CutArcCCW)
                {
                    spindle_needed = true;
                    approach_mask = s.outputs_mask | core::OutputBit::OUT1_TorchOrSpindle;
                    break;
                }
            }
        }
    }

    // Continuing where it stopped, after M5 (M5 M0, or a hold on the way to the next cut): it stays off until the program's
    // next M3. Switched on here it came on for a moment, with a laser as a burn mark
    if (resume_in_place && !torchOn(start_from_segment)) spindle_needed = false;

    if (spindle_needed) {
        setProgramSpindleRpmLocked(target_spindle_rpm, false, false);
    }

    auto makePrefix = [&](SegmentType type, const ToolpathSegment& meta) {
        ToolpathSegment s{};
        s.type            = type;
        s.segment_index   = meta.segment_index;
        s.gcode_line      = meta.gcode_line;
        s.start_xyza_mm   = cur;
        s.end_xyza_mm     = cur;
        s.workspace_index = plan_ws; // Prefix moves are already in the planning frame
        s.tlo_tool        = 0;       // ...including any tool length offset
        s.tool_number     = meta.tool_number;
        return s;
    };
    auto spinUpDwell = [&](const ToolpathSegment& meta) {
        ToolpathSegment d = makePrefix(SegmentType::Dwell, meta);
        // Spindle needs its ramp time; a plasma torch needs a fresh pierce before it moves
        d.dwell_seconds = is_plasma
            ? std::max(0.1, telemetry_.pierce_delay_override_s > 0.01f ? static_cast<double>(telemetry_.pierce_delay_override_s) : 0.5)
            : std::max(0.1, config_.spindle_ramp_up_s);
        d.outputs_mask  = approach_mask;
        d.spindle_rpm   = target_spindle_rpm;
        d.torch_active  = true;
        return d;
    };

    program_first = start_from_segment;

    // A torch that was cutting when the job was held is still at its height: only a new pierce needs a touch-off
    job_pierce_ready_ = mode == JobStartMode::AfterTouchOff ||
                        (resume_in_place && !resume_after_stop_ && torchOn(start_from_segment));

    if (mode == JobStartMode::AfterTouchOff) {
        ToolpathSegment up = makePrefix(SegmentType::RapidMove, segs[start_from_segment]);
        up.end_xyza_mm[2] = touch_off_.return_plan_z;
        prefix.push_back(up);
        cur = up.end_xyza_mm;
        if (touch_off_.pierce_delay && spindle_needed && segs[start_from_segment].type != SegmentType::Dwell) {
            prefix.push_back(spinUpDwell(segs[start_from_segment]));
        }
    } else if (resume_in_place) {
        // Resuming from Feed Hold: the tool sits on the path; continue the interrupted segment from here
        const bool own_pierce_delay = is_plasma && segs[start_from_segment].type == SegmentType::Dwell;
        if (spindle_needed && !own_pierce_delay && !telemetry_.dry_run_mode && (!telemetry_.torch_or_spindle_on || is_plasma)) {
            prefix.push_back(spinUpDwell(segs[start_from_segment]));
        }
    } else {
        // Non-motion segments (tool change, dwell, program stop) before the first motion run in place
        for (size_t i = start_from_segment; i < first_motion; ++i) {
            ToolpathSegment non_motion = segs[i];
            non_motion.start_xyza_mm = cur;
            non_motion.end_xyza_mm   = cur;
            non_motion.workspace_index = plan_ws;
            non_motion.machine_target = kNoMachineTarget;
            non_motion.axis_frames = 0;
            non_motion.tlo_tool = 0;
            prefix.push_back(non_motion);
        }
        program_first = first_motion;

        if (first_motion < segs.size()) {
            const auto& fm = segs[first_motion];
            // Planning-frame start point of the first motion = end of the segment before it
            const std::array<double, 4> target_motion_start = (first_motion > 0)
                ? planner::TrajectoryPlanner::transformTarget(segs[first_motion - 1], job_frame_)
                : cur;
            const std::array<double, 4> fm_end = planner::TrajectoryPlanner::transformTarget(fm, job_frame_);

            if (start_from_segment > 0) {
                // MID-PROGRAM START: lift (spindle off) -> spin up -> XY at safe Z -> descend -> continue
                // Plasma and laser: off until it is at the pierce point
                if (safe_z - cur[2] > 0.05) {
                    ToolpathSegment lift = makePrefix(SegmentType::RapidMove, fm);
                    lift.end_xyza_mm = {cur[0], cur[1], safe_z, cur[3]};
                    prefix.push_back(lift);
                    cur = lift.end_xyza_mm;
                }
                if (spindle_needed && !is_plasma && !telemetry_.dry_run_mode) {
                    prefix.push_back(spinUpDwell(fm));
                }
                const uint8_t travel_mask = (spindle_needed && !is_plasma) ? approach_mask : 0;
                const bool is_cutting_motion = (fm.type == SegmentType::CutLinear ||
                                                fm.type == SegmentType::CutArcCW || fm.type == SegmentType::CutArcCCW);
                // A rapid goes to its own end from here: across at travel height, then down. Straight there it came down on
                // the way, through whatever stands between. Torch and beam must be at the point where the program has them on
                if (is_cutting_motion || (is_plasma && spindle_needed) || (is_beam && fm.type == SegmentType::Dwell)) {
                    if (std::hypot(target_motion_start[0] - cur[0], target_motion_start[1] - cur[1]) > 0.05) {
                        ToolpathSegment xy_move = makePrefix(SegmentType::RapidMove, fm);
                        xy_move.end_xyza_mm  = {target_motion_start[0], target_motion_start[1], cur[2], target_motion_start[3]};
                        xy_move.outputs_mask = travel_mask;
                        prefix.push_back(xy_move);
                        cur = xy_move.end_xyza_mm;
                    }
                    if (cur[2] - target_motion_start[2] > 0.05) {
                        ToolpathSegment z_approach = makePrefix(SegmentType::RapidMove, fm);
                        z_approach.end_xyza_mm  = target_motion_start;
                        z_approach.outputs_mask = travel_mask;
                        prefix.push_back(z_approach);
                        cur = target_motion_start;
                    }
                }
                else if (fm.type == SegmentType::RapidMove && cur[2] - fm_end[2] > 0.05 &&
                         std::hypot(fm_end[0] - cur[0], fm_end[1] - cur[1]) > 0.05) {
                    ToolpathSegment across = makePrefix(SegmentType::RapidMove, fm);
                    across.end_xyza_mm  = {fm_end[0], fm_end[1], cur[2], fm_end[3]};
                    across.outputs_mask = travel_mask;
                    prefix.push_back(across);
                    cur = across.end_xyza_mm;
                }
                if (is_plasma && spindle_needed && !telemetry_.dry_run_mode && fm.type != SegmentType::Dwell) {
                    prefix.push_back(spinUpDwell(fm)); // The cut is started in the middle: pierce again
                }
            } else {
                // START FROM THE BEGINNING: a first RAPID that travels in XY never drags the tool sideways
                // at a low height: go up, across at travel height, then the rapid itself only descends.
                // A first FEED move is executed exactly as programmed, and so is everything when the lift is off.
                const bool moves_xy = std::hypot(fm_end[0] - cur[0], fm_end[1] - cur[1]) > 0.05;
                if (config_.start_lift_to_safe_z && fm.type == SegmentType::RapidMove && moves_xy) {
                    double travel_z = std::max(cur[2], fm_end[2]);
                    if (std::abs(fm_end[2] - cur[2]) <= 0.05) {
                        travel_z = std::max(travel_z, safe_z); // Pure XY rapid at the current (possibly low) Z
                    }
                    if (travel_z - cur[2] > 0.05) {
                        ToolpathSegment lift = makePrefix(SegmentType::RapidMove, fm);
                        lift.end_xyza_mm = {cur[0], cur[1], travel_z, cur[3]};
                        prefix.push_back(lift);
                        cur = lift.end_xyza_mm;
                    }
                    if (travel_z - fm_end[2] > 0.05) {
                        ToolpathSegment across = makePrefix(SegmentType::RapidMove, fm);
                        across.end_xyza_mm = {fm_end[0], fm_end[1], travel_z, fm_end[3]};
                        prefix.push_back(across);
                        cur = across.end_xyza_mm;
                    }
                }
            }
        }
    }

    for (auto& p : prefix) {
        p.length_mm = dist3(p.start_xyza_mm, p.end_xyza_mm);
    }

    return prefix;
}



void MachineController::startJob() {
    std::lock_guard<std::mutex> lock(mutex_);
    // Cycle Start while a typed tool change waits confirms the tool and starts nothing. The next one starts the program.
    if (telemetry_.state == ControllerState::ToolChangeHold && telemetry_.pending_tool_typed) {
        finishTypedToolChangeLocked();
        return;
    }
    if (program_->segments.empty()) return;

    // SAFETY LOCK: Never allow Cycle Start while E-Stop is active or the board is disconnected
    if (telemetry_.state == ControllerState::EStop || telemetry_.state == ControllerState::Disconnected) {
        return;
    }
    if (telemetry_.surface_probing_active) {
        telemetry_.active_fault_message = "Cycle Start rejected: surface probing in progress";
        return;
    }

    // SAFETY LOCK: If Huanyang VFD is enabled but not answering, the spindle cannot start
    if (config_.vfd.enabled && !vfd_controller_.isConnected()) {
        faultLocked("Huanyang VFD is not responding (offline). Spindle cannot start.");
        return;
    }

    auto& motion = motionLocked();
    const bool paused = telemetry_.state == ControllerState::PausedHold;
    resume_after_stop_ = false;
    // Feed hold still decelerating, an M0 with motion queued, or a hold on a firmware board: continue that motion
    if (paused && motion.resumeHeldJob()) return;
    const ResumePoint resume = paused ? motion.pausedResumePoint() : ResumePoint{};

    if (telemetry_.state != ControllerState::Idle &&
        telemetry_.state != ControllerState::PausedHold &&
        telemetry_.state != ControllerState::ToolChangeHold)
    {
        return;
    }
    if (cont_jog_active_ || (motion.motionQueued() && telemetry_.state == ControllerState::Idle)) {
        return;
    }
    if (motion.boardBusy()) {
        telemetry_.active_fault_message = "Cycle Start rejected: the board is busy";
        return;
    }
    if (!config_.is_mill && config_.operation_mode == OperationMode::Plasma &&
        (config_.thc.enabled || config_.thc.wait_for_arc_ok) && !motion.thcAvailable()) {
        telemetry_.active_fault_message = "Cycle Start rejected: torch height control and Wait for Arc OK need a board "
                                          "with real-time control; switch THC off for this board";
        return;
    }

    if (touchOffBeforePierceLocked()) {
        if (probeInputMissingLocked()) {
            telemetry_.active_fault_message = "Cycle Start rejected: \"Touch off before each pierce\" is on, but no IHS probe pin is set";
            return;
        }
        if (telemetry_.surface_compensation_active) {
            telemetry_.active_fault_message = "Cycle Start rejected: \"Touch off before each pierce\" and the surface height "
                                              "map both correct the torch height; switch one of them off";
            return;
        }
    }

    resume_after_stop_ = resume.after_stop;

    // If resuming from Manual Tool Change Hold (M6), confirm the new tool is installed
    const bool was_tool_hold = (telemetry_.state == ControllerState::ToolChangeHold || telemetry_.pending_tool_number > 0);

    size_t start_seg = resume.has_segment ? resume.segment : telemetry_.active_segment_index;
    // The tool change was the last thing in the program (T1 M6, M30): confirming the tool ends it, it does not run it again
    if (was_tool_hold && (start_seg >= program_->segments.size() ||
                          (start_seg + 1 == program_->segments.size() && program_->segments[start_seg].type == SegmentType::ToolChange))) {
        if (telemetry_.pending_tool_number > 0) telemetry_.current_tool_number = telemetry_.pending_tool_number;
        telemetry_.pending_tool_number = 0;
        telemetry_.pending_tool_description.clear();
        telemetry_.active_fault_message.clear();
        motion.finishJob();
        return;
    }
    if (start_seg >= program_->segments.size()) {
        start_seg = 0;
    }
    // If resuming after confirming an M6 tool change, advance past the ToolChange segment
    if (was_tool_hold && start_seg < program_->segments.size() &&
        program_->segments[start_seg].type == SegmentType::ToolChange)
    {
        start_seg++;
    }

    const JobStart job_start = telemetry_.state == ControllerState::Idle || !job_start_.valid ? jobStartLocked(start_seg) : job_start_;
    if (!validateProgramForRunLocked(start_seg, job_start)) {
        return;
    }
    job_start_          = job_start;
    job_left_workspace_ = telemetry_.active_workspace;

    if (was_tool_hold) {
        if (telemetry_.pending_tool_number > 0) {
            telemetry_.current_tool_number = telemetry_.pending_tool_number;
        }
        telemetry_.pending_tool_number = 0;
        telemetry_.pending_tool_description.clear();
    }

    telemetry_.limit_switch_triggered = false;
    telemetry_.soft_limit_triggered   = false;
    telemetry_.active_fault_message.clear();

    if (start_seg == 0) {
        telemetry_.active_gcode_line_index = 0;
        telemetry_.job_elapsed_seconds = 0.0;
        telemetry_.thc_z_offset_mm     = 0.0;
    }
    telemetry_.active_segment_index    = start_seg;
    telemetry_.segment_progress_0_to_1 = 0.0f;

    motion.startJob(start_seg, resume.in_place ? JobStartMode::InPlace : JobStartMode::Approach);
}

void MachineController::pauseJob() {
    std::lock_guard<std::mutex> lock(mutex_);
    pauseJobLocked();
}

void MachineController::pauseJobLocked() {
    if (pierceTouchOffActiveLocked()) {
        // The search stops; the job is held once the machine rests (finishPierceTouchOffLocked)
        touch_off_.pause_requested = true;
        motionLocked().stopForEvent();
        return;
    }
    if (telemetry_.state != ControllerState::RunningGCode && telemetry_.state != ControllerState::DwellPierce) {
        return;
    }
    motionLocked().pauseJob();
}

void MachineController::stopJobLocked(bool is_estop) {
    surface_probing_cancel_requested_.store(true);
    if (script_runner_) {
        script_runner_->cancel();
    }

    // The active firmware board stops; the slice path is reset in any case (it holds nothing for a firmware board)
    if (fwActiveLocked()) firmware_->stopMotion(is_estop);
    slice_->stopMotion(is_estop);
    const bool hw = board_->isOpen() && !telemetry_.simulator_mode;

    active_probe_mode_         = ProbeMode::None;
    cont_jog_active_           = false;
    cont_jog_held_             = {false, false, false, false};
    cont_jog_target_vel_mm_s_  = {0.0, 0.0, 0.0, 0.0};
    torch_on_duration_s_       = 0.0;
    manual_spindle_requested_  = false;
    pulse_active_              = false;
    last_sent_laser_pwm_duty_  = 0xFFFF;
    telemetry_.live_laser_power_pct = 0.0f;
    telemetry_.axis_vel_mm_min = {0.0, 0.0, 0.0, 0.0};
    telemetry_.current_feed_mm_min  = 0.0;
    telemetry_.segment_progress_0_to_1 = 0.0f;
    if (is_estop || !keep_tool_change_) {
        telemetry_.pending_tool_number = 0;
        telemetry_.pending_tool_description.clear();
    }
    keep_tool_change_ = false;

    if (is_estop) {
        // Immediate hard cut-off of every output on E-Stop
        air_off_at_                     = {};
        spindle_ramp_pct_               = 0.0;
        telemetry_.spindle_speed_pct    = 0.0f;
        telemetry_.spindle_ramping_up   = false;
        telemetry_.spindle_ramping_down = false;
        telemetry_.torch_or_spindle_on  = false;
        telemetry_.outputs_bitmask      = 0;
        telemetry_.laser_air_assist_active  = false;
        telemetry_.laser_red_pointer_active = false;
        telemetry_.spindle_pwm_duty     = 0;
        config_.limit_override          = false;
        telemetry_.limit_override_active = false;
        if (hw) {
            board_->setSpindlePwm(0, false);
        }
        if (config_.vfd.enabled) {
            vfd_controller_.emergencyStop();
        }
        vfd_last_run_cmd_ = 0;
    } else {
        // Normal Stop: if spindle is active, engage controlled deceleration ramp down
        if ((spindle_ramp_pct_ > 0.05 || telemetry_.torch_or_spindle_on) && config_.spindle_ramp_down_s > 0.01) {
            telemetry_.spindle_ramping_up   = false;
            telemetry_.spindle_ramping_down = true;
            telemetry_.torch_or_spindle_on  = true;
            telemetry_.outputs_bitmask     |= core::OutputBit::OUT1_TorchOrSpindle;
        } else {
            spindle_ramp_pct_               = 0.0;
            telemetry_.spindle_speed_pct    = 0.0f;
            telemetry_.spindle_ramping_up   = false;
            telemetry_.spindle_ramping_down = false;
            telemetry_.torch_or_spindle_on  = false;
            telemetry_.outputs_bitmask     &= ~core::OutputBit::OUT1_TorchOrSpindle;
        }
        if (hw) {
            setBoardOutputsLocked(telemetry_.outputs_bitmask, config_.limit_override);
        }
    }

    if (telemetry_.state != ControllerState::Disconnected && telemetry_.state != ControllerState::EStop) {
        telemetry_.state = restStateLocked();
    }
}

void MachineController::stopJob() {
    std::lock_guard<std::mutex> lock(mutex_);
    keep_tool_change_ = false;
    if (pierceTouchOffActiveLocked()) {
        touch_off_.stop_requested = true;
        motionLocked().stopForEvent();
        return;
    }
    // Path motion decelerates first (no lost steps); a firmware board runs its own stop sequence
    if (motionLocked().controlledStop()) return;
    stopJobLocked();
}

void MachineController::setFeedOverride(float percent) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(percent)) return;
    const float max_pct = firmwareBoardSelectedLocked() ? 200.0f : 250.0f;
    telemetry_.feed_override_pct = std::clamp(percent, 10.0f, max_pct);
    motionLocked().setFeedOverride(telemetry_.feed_override_pct);
}

void MachineController::setPierceDelayOverride(float seconds) {
    std::lock_guard<std::mutex> lock(mutex_);
    telemetry_.pierce_delay_override_s = std::clamp(seconds, 0.0f, 10.0f);
    motionLocked().setPierceDelayOverride(telemetry_.pierce_delay_override_s);
}

} // namespace rnr::core
