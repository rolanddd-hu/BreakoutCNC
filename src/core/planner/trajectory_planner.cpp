#include "core/planner/trajectory_planner.h"
#include <cmath>
#include <algorithm>

namespace rnr::planner {

namespace {

// Upper bound on segments examined per planning window
constexpr size_t kMaxWindowSegments = 4000;
// Curve radius estimate: points this far along the path on each side of a junction, so that rounding in the
// coordinates of very short moves does not read as a tight curve
constexpr double kCurveSpanMm = 0.5;
constexpr int    kCurveSpanMaxSegments = 32;

bool isCutType(core::SegmentType t) noexcept {
    return t == core::SegmentType::CutLinear || t == core::SegmentType::CutArcCW || t == core::SegmentType::CutArcCCW;
}

struct Phase {
    double duration = 0.0;
    double v0       = 0.0;
    double acc      = 0.0; // signed
};

// Velocity profile for a segment of length L entering at v_in, cruising at <= v_c and leaving at v_out.
std::array<Phase, 3> buildProfile(double L, double v_in, double v_c, double v_out, double a, double d, int& n_phases) {
    std::array<Phase, 3> ph{};
    n_phases = 0;
    v_c = std::max(v_c, 1e-6);
    v_out = std::min(v_out, std::max(v_c, v_in));

    if (v_in <= v_c) {
        const double s_acc = (v_c * v_c - v_in * v_in) / (2.0 * a);
        const double s_dec = (v_c * v_c - v_out * v_out) / (2.0 * d);
        double vp = v_c;
        if (s_acc + s_dec > L) {
            vp = std::sqrt(std::max(0.0, (2.0 * a * d * L + d * v_in * v_in + a * v_out * v_out) / (a + d)));
        }
        if (vp + 1e-9 < std::max(v_in, v_out)) {
            // Infeasible (should not happen after the planner passes): uniform ramp between the two speeds
            const double vm = std::max(1e-6, 0.5 * (v_in + v_out));
            ph[n_phases++] = {L / vm, v_in, (v_out - v_in) / (L / vm)};
            return ph;
        }
        const double t1 = (vp - v_in) / a;
        const double t3 = (vp - v_out) / d;
        const double s1 = 0.5 * (v_in + vp) * t1;
        const double s3 = 0.5 * (vp + v_out) * t3;
        const double s2 = std::max(0.0, L - s1 - s3);
        if (t1 > 1e-12) ph[n_phases++] = {t1, v_in, a};
        if (s2 > 1e-12) ph[n_phases++] = {s2 / vp, vp, 0.0};
        if (t3 > 1e-12) ph[n_phases++] = {t3, vp, -d};
    } else {
        // Entering faster than the cruise limit (e.g. feed override was lowered): slow down first
        const double s1 = (v_in * v_in - v_c * v_c) / (2.0 * d);
        const double s3 = (v_c * v_c - v_out * v_out) / (2.0 * d);
        if (s1 + s3 <= L) {
            const double t1 = (v_in - v_c) / d;
            const double t3 = (v_c - v_out) / d;
            const double s2 = L - s1 - s3;
            if (t1 > 1e-12) ph[n_phases++] = {t1, v_in, -d};
            if (s2 > 1e-12) ph[n_phases++] = {s2 / v_c, v_c, 0.0};
            if (t3 > 1e-12) ph[n_phases++] = {t3, v_c, -d};
        } else {
            const double vm = std::max(1e-6, 0.5 * (v_in + v_out));
            ph[n_phases++] = {L / vm, v_in, (v_out - v_in) / (L / vm)};
        }
    }
    if (n_phases == 0) {
        ph[n_phases++] = {L / v_c, v_c, 0.0};
    }
    return ph;
}

double profileDistance(const std::array<Phase, 3>& ph, int n, double t) {
    double s = 0.0;
    for (int i = 0; i < n; ++i) {
        if (t <= ph[i].duration) {
            return s + ph[i].v0 * t + 0.5 * ph[i].acc * t * t;
        }
        s += ph[i].v0 * ph[i].duration + 0.5 * ph[i].acc * ph[i].duration * ph[i].duration;
        t -= ph[i].duration;
    }
    return s;
}

double profileDuration(const std::array<Phase, 3>& ph, int n) {
    double t = 0.0;
    for (int i = 0; i < n; ++i) t += ph[i].duration;
    return t;
}

} // namespace

// ============================================================================
// StreamingPlanner
// ============================================================================
StreamingPlanner::StreamingPlanner(const core::MachineConfig& cfg,
                                   const std::array<double, 4>& start_pos_mm,
                                   const PlannerOptions& opts,
                                   const FrameContext& frame)
    : cfg_(cfg), opts_(opts), frame_(frame)
{
    pos_ = start_pos_mm;
    laser_locked_z_ = start_pos_mm[2];
    emitted_pos_ = pos_;
    for (size_t a = 0; a < 4; ++a) {
        accum_steps_[a] = static_cast<int32_t>(std::llround(pos_[a] * cfg_.axes[a].steps_per_mm));
        axis_vmax_[a]   = TrajectoryPlanner::motionVelocityLimit(cfg_, a);
    }
    t_next_ = opts_.slice_dt_sec;
    pierce_ready_ = opts_.pierce_ready;
}

void StreamingPlanner::setSource(std::vector<core::ToolpathSegment> prefix,
                                 std::shared_ptr<const std::vector<core::ToolpathSegment>> program,
                                 size_t first_index,
                                 bool prefix_from_program)
{
    prefix_        = std::move(prefix);
    program_       = std::move(program);
    program_first_ = first_index;
    prefix_from_program_ = prefix_from_program;
    next_          = 0;
}

void StreamingPlanner::setInitialMotion(double v_mm_s, const std::array<double, 4>& unit_dir) {
    v_entry_       = std::max(0.0, v_mm_s);
    prev_unit_     = unit_dir;
    have_prev_dir_ = v_entry_ > 1e-9;
    recent_moves_partial_ = have_prev_dir_;
}

bool StreamingPlanner::isProgramSegment(const core::ToolpathSegment* s) const noexcept {
    if (prefix_from_program_) return true;
    if (prefix_.empty()) return true;
    return !(s >= prefix_.data() && s < prefix_.data() + prefix_.size());
}

size_t StreamingPlanner::sourceSize() const noexcept {
    size_t n = prefix_.size();
    if (program_ && program_first_ < program_->size()) {
        n += program_->size() - program_first_;
    }
    return n;
}

const core::ToolpathSegment& StreamingPlanner::segAt(size_t i) const {
    if (i < prefix_.size()) return prefix_[i];
    return (*program_)[program_first_ + (i - prefix_.size())];
}

bool StreamingPlanner::finished() const noexcept {
    return next_ >= sourceSize();
}

size_t StreamingPlanner::nextProgramIndex() const noexcept {
    if (next_ < prefix_.size()) return program_first_;
    return program_first_ + (next_ - prefix_.size());
}

bool StreamingPlanner::isMotion(const core::ToolpathSegment& s) const noexcept {
    return s.type == core::SegmentType::RapidMove || isCutType(s.type);
}

uint8_t StreamingPlanner::outputsFor(const core::ToolpathSegment& s) const noexcept {
    uint8_t out_mask = s.outputs_mask;
    if (opts_.dry_run_no_torch) {
        out_mask &= ~core::OutputBit::OUT1_TorchOrSpindle;
    }
    if (cfg_.operation_mode == core::OperationMode::Laser && !cfg_.is_mill) {
        if (s.type == core::SegmentType::RapidMove) {
            // Laser is strictly forced OFF during G0 rapid positioning moves
            out_mask &= ~core::OutputBit::OUT1_TorchOrSpindle;
        } else if ((out_mask & core::OutputBit::OUT1_TorchOrSpindle) != 0 && cfg_.laser.auto_air_assist) {
            // Auto Air Assist: energize OUT3 air solenoid whenever laser is cutting
            out_mask |= core::OutputBit::OUT3_FloodCoolant;
        }
    }
    return out_mask;
}

std::array<double, 4> StreamingPlanner::targetFor(const core::ToolpathSegment& s) const {
    auto t = TrajectoryPlanner::transformTarget(s, frame_);
    if (cfg_.operation_mode == core::OperationMode::Laser && !cfg_.is_mill && cfg_.laser.ignore_z_motion) {
        t[2] = laser_locked_z_; // Lock focal distance across entire program, suppress Z motion
    }
    return t;
}

bool StreamingPlanner::buildMotionItem(const core::ToolpathSegment& s, const std::array<double, 4>& from, MotionItem& m) const {
    m.seg   = &s;
    m.start = from;
    m.end   = targetFor(s);
    // A slaved A motor makes its master's steps and none of its own: an A distance (its position follows the master,
    // programs leave it at 0) must not lengthen or slow down the move
    if (cfg_.gantryMasterAxis() >= 0) m.end[3] = from[3];
    double L2 = 0.0;
    std::array<double, 4> d{};
    for (size_t a = 0; a < 4; ++a) {
        d[a] = m.end[a] - m.start[a];
        L2 += d[a] * d[a];
    }
    m.length = std::sqrt(L2);
    if (m.length <= 1e-6) return false;
    for (size_t a = 0; a < 4; ++a) m.unit[a] = d[a] / m.length;

    // Path velocity / acceleration limits imposed by every moving motor: v_a = v * |u_a|
    double v_lim = 1e9, a_lim = 1e9, d_lim = 1e9;
    for (size_t a = 0; a < 4; ++a) {
        const double ua = std::abs(m.unit[a]);
        if (ua > 1e-9) {
            v_lim = std::min(v_lim, axis_vmax_[a] / ua);
            a_lim = std::min(a_lim, std::max(1.0, cfg_.axes[a].acceleration_mm_s2) / ua);
            d_lim = std::min(d_lim, std::max(1.0, cfg_.axes[a].deceleration_mm_s2) / ua);
        }
    }
    const double feed_scale = std::clamp(static_cast<double>(opts_.feed_override_pct) / 100.0, 0.1, 3.0);
    m.rapid = (s.type == core::SegmentType::RapidMove);
    if (m.rapid) {
        // Rapids run at the motor limit; override can only slow them down, never exceed the limit
        m.v_max = v_lim * std::min(1.0, feed_scale);
    } else {
        // Programmed feed * override, never above what the motors are configured for
        m.v_max = std::clamp((s.feed_mm_min / 60.0) * feed_scale, 0.05, v_lim);
    }
    m.accel    = a_lim;
    m.decel    = d_lim;
    m.out_mask = outputsFor(s);
    return true;
}

PlannedSlice StreamingPlanner::makeSliceFromTarget(const std::array<double, 4>& target,
                                                   const core::ToolpathSegment& meta,
                                                   uint8_t out_mask, float progress)
{
    PlannedSlice ps{};
    ps.segment_index      = meta.segment_index;
    ps.gcode_line         = meta.gcode_line;
    ps.segment_progress   = progress;
    ps.slice.outputs_mask = out_mask;
    ps.tool_number        = meta.tool_number;
    ps.spindle_rpm        = meta.spindle_rpm;
    ps.spindle_s_set      = meta.spindle_s_set;
    ps.workspace_index    = TrajectoryPlanner::workspaceFor(meta, frame_);
    ps.target_pos_mm      = target;
    ps.from_program       = isProgramSegment(&meta);
    ps.tlo_tool           = meta.tlo_tool;
    ps.tlo_mm             = TrajectoryPlanner::toolLengthFor(meta, frame_);
    for (size_t a = 0; a < 4; ++a) {
        const int32_t target_steps = static_cast<int32_t>(std::llround(target[a] * cfg_.axes[a].steps_per_mm));
        ps.slice.delta_steps[a] = target_steps - accum_steps_[a];
        accum_steps_[a] = target_steps;
    }
    if (const int master = cfg_.gantryMasterAxis(); master >= 0) {
        ps.slice.delta_steps[3] = ps.slice.delta_steps[master];
    }
    emitted_pos_ = target;
    return ps;
}

void StreamingPlanner::emitSliceAt(const MotionItem& m, double s_mm, std::deque<PlannedSlice>& out, size_t& count) {
    const double frac = std::clamp(s_mm / m.length, 0.0, 1.0);
    std::array<double, 4> p{};
    for (size_t a = 0; a < 4; ++a) {
        p[a] = m.start[a] + (m.end[a] - m.start[a]) * frac;
    }
    out.push_back(makeSliceFromTarget(p, *m.seg, m.out_mask, static_cast<float>(frac)));
    ++count;
}

bool StreamingPlanner::touchOffDue(const core::ToolpathSegment& s) noexcept {
    if (!opts_.touch_off_before_pierce) return false;
    // An output change ends every planning window, so each change of the torch is seen here
    const bool on = (outputsFor(s) & core::OutputBit::OUT1_TorchOrSpindle) != 0 &&
                    s.type != core::SegmentType::ToolChange && s.type != core::SegmentType::ProgramStop;
    if (torch_was_on_ && !on) pierce_ready_ = false;
    torch_was_on_ = on;
    if (!on || pierce_ready_) return false;
    pierce_ready_ = true;
    return true;
}

void StreamingPlanner::flushToCommittedPosition(std::deque<PlannedSlice>& out, size_t& count) {
    // Land exactly on the committed position before a hard stop (a slightly shorter final slice).
    bool differs = false;
    for (size_t a = 0; a < 4; ++a) {
        if (static_cast<int32_t>(std::llround(pos_[a] * cfg_.axes[a].steps_per_mm)) != accum_steps_[a]) {
            differs = true;
        }
    }
    if (differs && last_motion_meta_) {
        out.push_back(makeSliceFromTarget(pos_, *last_motion_meta_, last_motion_mask_, 1.0f));
        ++count;
    }
    emitted_pos_ = pos_;
    t_next_  = opts_.slice_dt_sec;
    v_entry_ = 0.0;
    have_prev_dir_ = false;
}

void StreamingPlanner::emitSegmentProfile(const MotionItem& m, double v_in, double v_out,
                                          std::deque<PlannedSlice>& out, size_t& count)
{
    int n = 0;
    const auto ph = buildProfile(m.length, v_in, m.v_max, v_out, m.accel, m.decel, n);
    const double T = profileDuration(ph, n);
    const double dt = opts_.slice_dt_sec;
    while (t_next_ <= T + 1e-9) {
        const double s = (t_next_ >= T - 1e-9) ? m.length : profileDistance(ph, n, t_next_);
        emitSliceAt(m, s, out, count);
        t_next_ += dt;
    }
    t_next_ -= T; // Carry the remaining slice time into the next segment (continuous motion)
    pos_ = m.end;
    last_motion_meta_ = m.seg;
    last_motion_mask_ = m.out_mask;
}

void StreamingPlanner::emitNonMotion(const core::ToolpathSegment& seg, std::deque<PlannedSlice>& out, size_t& count) {
    const double dt = opts_.slice_dt_sec;
    uint8_t out_mask = outputsFor(seg);
    const bool is_laser = (cfg_.operation_mode == core::OperationMode::Laser && !cfg_.is_mill);
    const bool is_plasma = (cfg_.operation_mode == core::OperationMode::Plasma && !cfg_.is_mill);

    auto marker = [&](float progress) {
        PlannedSlice ps{};
        ps.slice.delta_steps  = {0, 0, 0, 0};
        ps.slice.outputs_mask = out_mask;
        ps.segment_index      = seg.segment_index;
        ps.gcode_line         = seg.gcode_line;
        ps.segment_progress   = progress;
        ps.target_pos_mm      = pos_;
        ps.tool_number        = seg.tool_number;
        ps.spindle_rpm        = seg.spindle_rpm;
        ps.spindle_s_set      = seg.spindle_s_set;
        ps.workspace_index    = TrajectoryPlanner::workspaceFor(seg, frame_);
        ps.from_program       = isProgramSegment(&seg);
        ps.tlo_tool           = seg.tlo_tool;
        ps.tlo_mm             = TrajectoryPlanner::toolLengthFor(seg, frame_);
        return ps;
    };

    if (seg.type == core::SegmentType::ToolChange) {
        if (cfg_.tool_change.mode == core::ToolChangeMode::IgnoreM6) {
            return;
        }
        out_mask = 0; // Spindle off for any tool change
        if (!cfg_.toolChangeIsDwell()) { // The operator or the M6 script changes the tool
            PlannedSlice ps = marker(1.0f);
            ps.is_tool_change   = true;
            out.push_back(std::move(ps));
            ++count;
        } else {
            // Auto toolchanger without the M6 script: wait for the change, then go on
            const double swap_sec = std::max(0.2, cfg_.tool_change.atc_dwell_seconds);
            const int num_slices = std::max(1, static_cast<int>(std::ceil(swap_sec / dt)));
            for (int i = 1; i <= num_slices; ++i) {
                PlannedSlice ps = marker(static_cast<float>(i) / static_cast<float>(num_slices));
                ps.is_dwell         = true;
                out.push_back(std::move(ps));
                ++count;
            }
        }
        return;
    }

    if (seg.type == core::SegmentType::ProgramStop) {
        PlannedSlice ps = marker(1.0f);
        ps.is_program_stop = true;
        out.push_back(std::move(ps));
        ++count;
        return;
    }

    if (seg.type == core::SegmentType::Dwell) {
        double dwell_sec = seg.dwell_seconds;
        // The operator pierce-delay override only applies to plasma torch pierce dwells
        if (is_plasma && opts_.pierce_delay_override_s > 0.01f && seg.torch_active) {
            dwell_sec = static_cast<double>(opts_.pierce_delay_override_s);
        }
        if (is_laser && dwell_sec <= 0.05) {
            return; // Laser: pierce delays are bypassed (instant cut initiation)
        }
        if (dwell_sec <= 1e-6) {
            return;
        }
        const int num_slices = std::max(1, static_cast<int>(std::ceil(dwell_sec / dt)));
        for (int i = 1; i <= num_slices; ++i) {
            PlannedSlice ps = marker(static_cast<float>(i) / static_cast<float>(num_slices));
            ps.is_dwell = true;
            out.push_back(std::move(ps));
            ++count;
        }
    }
}

double StreamingPlanner::cornerToleranceFor(const core::ToolpathSegment& s) const noexcept {
    return s.corner_tolerance_mm > 0.0 ? s.corner_tolerance_mm : cfg_.corner_tolerance_mm;
}

// Highest speed through the junction between win[i - 1] and win[i] that keeps the sideways acceleration within the
// axis limits and the straight line between two motion slices within the tolerance of the path.
double StreamingPlanner::curveSpeedLimit(const std::vector<MotionItem>& win, size_t i, double tolerance_mm) const {
    size_t back = i - 1;
    double back_len = win[back].length;
    std::array<double, 4> p0 = win[back].start;
    size_t recent_used = 0;
    for (int s = 0; s < kCurveSpanMaxSegments && back_len < kCurveSpanMm; ++s) {
        if (back > 0) {
            back_len += win[--back].length;
            p0 = win[back].start;
        } else if (recent_used < recent_moves_.size()) {
            ++recent_used;
            const auto& r = recent_moves_[recent_moves_.size() - recent_used];
            back_len += r.length;
            p0 = r.start;
        } else {
            // Entered at speed with the path behind unknown: this estimate could be lower than the one the speed
            // was planned with, so the corner speed alone applies for the first moves
            if (recent_moves_partial_) return 1e9;
            break;
        }
    }
    size_t fwd = i;
    double fwd_len = win[fwd].length;
    for (int s = 0; s < kCurveSpanMaxSegments && fwd_len < kCurveSpanMm && fwd + 1 < win.size(); ++s) {
        fwd_len += win[++fwd].length;
    }

    const auto& p1 = win[i].start;
    const auto& p2 = win[fwd].end;
    double aa = 0.0, bb = 0.0, ab = 0.0, cc = 0.0;
    for (size_t a = 0; a < 4; ++a) {
        const double u = p1[a] - p0[a], v = p2[a] - p1[a], w = p2[a] - p0[a];
        aa += u * u;
        bb += v * v;
        ab += u * v;
        cc += w * w;
    }
    double limit = 1e9;
    const double dt = opts_.slice_dt_sec;

    // A single corner: a slice that spans it cuts the corner by (slice length / 2) * sin(turn / 2)
    double c = 0.0;
    for (size_t a = 0; a < 4; ++a) c += win[i - 1].unit[a] * win[i].unit[a];
    const double sin_half_turn = std::sqrt(std::max(0.0, 0.5 * (1.0 - c)));
    if (sin_half_turn > 1e-9) limit = std::min(limit, 2.0 * tolerance_mm / (dt * sin_half_turn));

    // Radius of the circle through the three points: R = |a| |b| |c| / (2 |a x b|)
    const double cross2 = aa * bb - ab * ab;
    if (aa <= 1e-12 || bb <= 1e-12 || cross2 <= 1e-18) return limit;
    const double radius = std::sqrt(aa * bb * cc) / (2.0 * std::sqrt(cross2));

    // A slice is a chord of the curve: it stays inside by (slice length)^2 / (8 R)
    limit = std::min(limit, std::sqrt(8.0 * radius * tolerance_mm) / dt);

    // Sideways acceleration v^2 / R, split over the axes along the direction of the turn
    std::array<double, 4> turn{};
    double turn_len2 = 0.0;
    for (size_t a = 0; a < 4; ++a) {
        turn[a] = (p2[a] - p1[a]) / std::sqrt(bb) - (p1[a] - p0[a]) / std::sqrt(aa);
        turn_len2 += turn[a] * turn[a];
    }
    if (turn_len2 > 1e-18) {
        const double turn_len = std::sqrt(turn_len2);
        const double accel_scale = std::clamp(cfg_.curve_accel_pct, core::MachineConfig::kMinCurveAccelPct,
                                              core::MachineConfig::kMaxCurveAccelPct) / 100.0;
        for (size_t a = 0; a < 4; ++a) {
            const double share = std::abs(turn[a]) / turn_len;
            if (share > 1e-6) {
                const double axis_accel = std::max(1.0, std::min(cfg_.axes[a].acceleration_mm_s2, cfg_.axes[a].deceleration_mm_s2));
                limit = std::min(limit, std::sqrt(axis_accel * accel_scale * radius / share));
            }
        }
    }
    return limit;
}

size_t StreamingPlanner::plan(std::deque<PlannedSlice>& out, size_t max_slices) {
    size_t count = 0;
    const size_t total = sourceSize();
    // Buffers kept by the planner: plan() runs every motion tick under the machine lock
    auto& win = win_buf_;
    auto& junction = junction_buf_;

    while (count < max_slices && next_ < total) {
        const auto& seg = segAt(next_);
        if (touchOffDue(seg)) {
            flushToCommittedPosition(out, count);
            PlannedSlice ps{};
            ps.slice.outputs_mask = static_cast<uint8_t>(outputsFor(seg) & ~core::OutputBit::OUT1_TorchOrSpindle);
            ps.segment_index      = seg.segment_index;
            ps.gcode_line         = seg.gcode_line;
            ps.target_pos_mm      = pos_;
            ps.tool_number        = seg.tool_number;
            ps.workspace_index    = TrajectoryPlanner::workspaceFor(seg, frame_);
            ps.from_program       = isProgramSegment(&seg);
            ps.is_touch_off       = true;
            out.push_back(std::move(ps));
            ++count;
        }
        if (!isMotion(seg)) {
            flushToCommittedPosition(out, count);
            emitNonMotion(seg, out, count);
            ++next_;
            continue;
        }

        // ---- Collect a look-ahead window of smoothly connected motion segments ----
        win.clear();
        junction.clear();
        bool hard_end = false;
        double window_len = 0.0;
        double v_peak = cfg_.limit_curve_speed ? v_entry_ : 0.0;
        double min_decel = 1e9;
        std::array<double, 4> from = pos_;
        size_t idx = next_;
        while (idx < total && win.size() < kMaxWindowSegments) {
            const auto& s = segAt(idx);
            if (!isMotion(s)) {
                hard_end = true;
                break;
            }
            MotionItem m{};
            if (!buildMotionItem(s, from, m)) {
                // Zero-length move: skip it (the cursor advance below steps over it)
                if (win.empty()) {
                    ++next_;
                }
                ++idx;
                continue;
            }
            if (!win.empty()) {
                const auto& p = win.back();
                if (p.out_mask != m.out_mask || p.rapid != m.rapid) {
                    hard_end = true; // Outputs change or rapid<->feed: come to a stop between them
                    break;
                }
            }
            win.push_back(m);
            from = m.end;
            window_len += m.length;
            v_peak    = std::max(v_peak, m.v_max);
            min_decel = std::min(min_decel, m.decel);
            ++idx;
            if (s.exact_stop) {
                hard_end = true; // G61: land on the end of this move and stop
                break;
            }
            const double brake = (v_peak * v_peak) / (2.0 * min_decel);
            if (window_len >= 2.0 * brake + 1.0 && win.size() >= 2 &&
                (!cfg_.limit_curve_speed || window_len - win.front().length >= brake + kCurveSpanMm)) {
                break;
            }
        }
        if (idx >= total) hard_end = true;
        if (win.empty()) {
            continue; // Only zero-length moves were skipped
        }

        // If the previous committed run ended at a boundary that requires a stop, the new run starts from rest
        if (!have_prev_dir_) {
            v_entry_ = 0.0;
            recent_moves_.clear();
            recent_moves_partial_ = false;
        } else {
            // Junction between the last committed segment and the first window segment
            double c = 0.0;
            for (size_t a = 0; a < 4; ++a) c += prev_unit_[a] * win[0].unit[a];
            if (c < -0.999999) v_entry_ = 0.0;
        }

        // Junction speed limits inside the window (junction-deviation cornering model)
        const size_t n = win.size();
        junction.assign(n, 0.0);
        junction[0] = v_entry_;
        for (size_t i = 1; i < n; ++i) {
            double c = 0.0;
            for (size_t a = 0; a < 4; ++a) c += win[i - 1].unit[a] * win[i].unit[a];
            double vj = 0.0;
            const double vcap = std::min(win[i - 1].v_max, win[i].v_max);
            if (c > 0.999999) {
                vj = vcap;
            } else if (c > -0.999999) {
                const double sin_half = std::sqrt(std::max(0.0, 0.5 * (1.0 + c)));
                const double a_j = std::min(win[i - 1].accel, win[i].accel);
                vj = std::sqrt(std::max(0.0, a_j * cornerToleranceFor(*win[i].seg) * sin_half / std::max(1e-9, 1.0 - sin_half)));
                vj = std::min(vj, vcap);
            }
            if (cfg_.limit_curve_speed && vj > 0.0) {
                vj = std::min(vj, curveSpeedLimit(win, i, cornerToleranceFor(*win[i].seg)));
            }
            junction[i] = vj;
        }

        // The next window can still see more path after these junctions and may lower their curve limit: plan to stand
        // still before them, so the speed committed now can always meet that limit. Never reached, see the commit below.
        double unsettled_len = 0.0;
        if (cfg_.limit_curve_speed && !hard_end) {
            size_t first_unsettled = n;
            double tail = 0.0;
            for (size_t k = n; k-- > 1;) {
                tail += win[k].length;
                if (tail >= kCurveSpanMm || n - 1 - k >= static_cast<size_t>(kCurveSpanMaxSegments)) break;
                first_unsettled = k;
                unsettled_len = tail;
            }
            for (size_t k = first_unsettled; k < n; ++k) junction[k] = 0.0;
        }

        // Backward pass: from standstill at the end of the window
        auto& v_exit = v_exit_buf_;
        auto& v_entry_max = v_entry_max_buf_;
        v_exit.assign(n, 0.0);
        v_entry_max.assign(n, 0.0);
        double next_entry = 0.0;
        for (size_t k = n; k-- > 0;) {
            v_exit[k] = next_entry;
            const double reach = std::sqrt(v_exit[k] * v_exit[k] + 2.0 * win[k].decel * win[k].length);
            v_entry_max[k] = std::min({junction[k], win[k].v_max, reach});
            if (k == 0) v_entry_max[k] = std::min(v_entry_max[k], std::max(v_entry_, 0.0));
            next_entry = v_entry_max[k];
        }

        // Commit segments while enough distance remains in the window to stop (unless the window ends hard)
        size_t commit = n;
        if (!hard_end) {
            const double brake = (v_peak * v_peak) / (2.0 * min_decel);
            double remaining = window_len;
            commit = 0;
            while (commit < n && (remaining - win[commit].length) >= brake + unsettled_len) {
                remaining -= win[commit].length;
                ++commit;
            }
            commit = std::max<size_t>(commit, 1);
        }

        // Forward pass + emission
        double v_in = v_entry_;
        for (size_t k = 0; k < commit; ++k) {
            const double reach = std::sqrt(v_in * v_in + 2.0 * win[k].accel * win[k].length);
            const double v_out = std::min(v_exit[k], reach);
            emitSegmentProfile(win[k], v_in, v_out, out, count);
            v_in = v_out;
            prev_unit_ = win[k].unit;
            have_prev_dir_ = true;
            recent_moves_.push_back({win[k].start, win[k].length});
            if (recent_moves_.size() > static_cast<size_t>(kCurveSpanMaxSegments)) recent_moves_.pop_front();
        }
        v_entry_ = v_in;

        // Advance the source cursor past the committed segments (and any zero-length moves between them)
        const core::ToolpathSegment* last_committed = win[commit - 1].seg;
        while (next_ < total && &segAt(next_) != last_committed) ++next_;
        ++next_;

        if (hard_end && commit == n) {
            flushToCommittedPosition(out, count);
        }
    }

    if (next_ >= total) {
        flushToCommittedPosition(out, count);
    }
    return count;
}

// ============================================================================
// TrajectoryPlanner (one-shot helpers)
// ============================================================================
double TrajectoryPlanner::axisVelocityLimit(const core::MachineConfig& cfg, size_t axis) {
    const auto& ax = cfg.axes[axis];
    double v = std::max(0.1, ax.max_velocity_mm_s);
    const double spm = std::max(1e-6, ax.steps_per_mm);
    const double pulse_hz = std::max<double>(1.0, cfg.pulse_rate_khz) * 1000.0;
    // Stay 5% under the maximum step pulse rate of the board
    v = std::min(v, 0.95 * pulse_hz / spm);
    return v;
}

double TrajectoryPlanner::motionVelocityLimit(const core::MachineConfig& cfg, size_t axis) {
    const double v = axisVelocityLimit(cfg, axis);
    // The slaved A motor follows its master step-for-step, so the master must respect both motors' limits
    return (cfg.gantryMasterAxis() == static_cast<int>(axis)) ? std::min(v, axisVelocityLimit(cfg, 3)) : v;
}

std::array<double, 4> TrajectoryPlanner::transformTarget(const core::ToolpathSegment& seg, const FrameContext& frame) {
    std::array<double, 4> t = seg.end_xyza_mm;
    if (!frame.enabled) {
        return t;
    }
    const auto& plan = frame.workspace_offsets[std::min<uint8_t>(frame.plan_workspace, 5)];
    auto inWorkspace = [&](uint8_t index, size_t a, double mm) {
        return mm + frame.workspace_offsets[workspaceFor(index, frame)][a] + (a == 2 ? toolLengthFor(seg, frame) : 0.0);
    };
    // The machine coordinate of a value that counts from `from` (ToolpathSegment::axisFrame)
    auto toMachine = [&](uint8_t from, size_t a, double mm) {
        if (from == core::kAxisInProgram) return inWorkspace(seg.workspace_index, a, mm);
        if (from == core::kAxisFromMachine) return mm + frame.parse_offset_mm[a];
        if (from == core::kAxisFromStart) {
            return frame.start_known ? frame.start_machine_mm[a] + mm : inWorkspace(core::kActiveWorkspace, a, mm);
        }
        return inWorkspace(static_cast<uint8_t>(from - core::kAxisInWorkspace), a, mm);
    };
    const core::MachineTarget* mt = machineTargetFor(seg, frame);
    const uint8_t machine_axes = mt ? mt->axes_mask : 0;
    for (size_t a = 0; a < 4; ++a) {
        if ((machine_axes >> a) & 1U) {
            // Machine coordinates (G53 / G28) address the spindle: no tool length offset
            t[a] = (a == 2 && mt->z_frame != core::kAxisInProgram) ? toMachine(mt->z_frame, a, mt->mm[a]) : mt->mm[a];
            if (a != 2) continue;
            for (const auto& fl : mt->z_floors) t[a] = std::max(t[a], toMachine(fl.frame, a, fl.mm));
        } else {
            t[a] = toMachine(seg.axisFrame(a), a, seg.end_xyza_mm[a]);
        }
    }
    for (size_t a = 0; a < 4; ++a) t[a] -= plan[a];
    return t;
}

const core::MachineTarget* TrajectoryPlanner::machineTargetFor(const core::ToolpathSegment& seg, const FrameContext& frame) {
    if (!seg.hasMachineTarget() || !frame.machine_targets) return nullptr;
    const auto& table = *frame.machine_targets;
    return seg.machine_target < table.size() ? &table[seg.machine_target] : nullptr;
}

bool TrajectoryPlanner::resolvable(const core::ToolpathSegment& seg, const FrameContext& frame) {
    return !frame.enabled || !seg.hasMachineTarget() || machineTargetFor(seg, frame) != nullptr;
}

double TrajectoryPlanner::toolLengthFor(const core::ToolpathSegment& seg, const FrameContext& frame) {
    if (!frame.enabled || !frame.apply_tool_lengths) return 0.0;
    if (seg.tlo_tool == core::kTloInherit) return frame.inherit_tlo_mm;
    return (seg.tlo_tool < frame.tool_lengths.size()) ? frame.tool_lengths[seg.tlo_tool] : 0.0;
}

std::deque<PlannedSlice> TrajectoryPlanner::sliceProgram(
    const std::vector<core::ToolpathSegment>& segments,
    const core::MachineConfig& cfg,
    float feed_override_pct,
    float pierce_delay_override_s,
    bool dry_run_no_torch,
    double slice_dt_sec)
{
    std::deque<PlannedSlice> out;
    if (segments.empty()) return out;

    PlannerOptions opts;
    opts.feed_override_pct       = feed_override_pct;
    opts.pierce_delay_override_s = pierce_delay_override_s;
    opts.dry_run_no_torch        = dry_run_no_torch;
    opts.slice_dt_sec            = slice_dt_sec;

    StreamingPlanner sp(cfg, segments.front().start_xyza_mm, opts);
    sp.setSource(segments, nullptr, 0);
    while (!sp.finished()) {
        sp.plan(out, 4096);
    }
    return out;
}

std::deque<PlannedSlice> TrajectoryPlanner::sliceLinearMove(
    const std::array<double, 4>& start_mm,
    const std::array<double, 4>& end_mm,
    double feed_mm_min,
    const core::MachineConfig& cfg,
    uint8_t outputs_mask,
    double slice_dt_sec)
{
    core::ToolpathSegment seg{};
    seg.type          = core::SegmentType::CutLinear;
    seg.segment_index = 0;
    seg.gcode_line    = 0;
    seg.start_xyza_mm = start_mm;
    seg.end_xyza_mm   = end_mm;
    seg.feed_mm_min   = feed_mm_min;
    seg.outputs_mask  = outputs_mask;

    double dx = end_mm[0] - start_mm[0];
    double dy = end_mm[1] - start_mm[1];
    double dz = end_mm[2] - start_mm[2];
    double da = end_mm[3] - start_mm[3];
    seg.length_mm = std::sqrt(dx * dx + dy * dy + dz * dz + da * da);

    // Manual moves are never subject to laser Z locking: plan them as a plain machine move
    core::MachineConfig plain = cfg;
    plain.operation_mode = core::OperationMode::Plasma;
    plain.is_mill = true;

    std::vector<core::ToolpathSegment> vec{seg};
    return sliceProgram(vec, plain, 100.0f, 0.0f, false, slice_dt_sec);
}

double TrajectoryPlanner::pathLength(const std::array<double, 4>& a, const std::array<double, 4>& b) noexcept {
    return std::hypot(std::hypot(b[0] - a[0], b[1] - a[1]), std::hypot(b[2] - a[2], b[3] - a[3]));
}

size_t TrajectoryPlanner::slicesToStop(double v_mm_s, const core::MachineConfig& cfg, double slice_dt_sec) noexcept {
    double decel = 1e9;
    for (const auto& ax : cfg.axes) decel = std::min(decel, std::max(1.0, ax.deceleration_mm_s2));
    return static_cast<size_t>(std::ceil(std::max(0.0, v_mm_s) / (decel * slice_dt_sec))) + 4;
}

void TrajectoryPlanner::planFeedHoldDeceleration(
    std::deque<PlannedSlice>& queue,
    const std::array<double, 4>& from_pos,
    double v0_mm_s,
    const core::MachineConfig& cfg,
    double slice_dt_sec)
{
    // Path made of the queued slices, up to the first non-motion marker
    size_t n = 0;
    while (n < queue.size() && !queue[n].is_dwell && !queue[n].is_tool_change && !queue[n].is_program_stop && !queue[n].is_touch_off) ++n;
    if (v0_mm_s <= 1e-6 || n == 0) {
        queue.clear();
        return;
    }

    // The plan: cum[k] is the way made after k slices (A in degrees counts as well, as in the planner)
    std::vector<double> cum(n + 1, 0.0);
    auto pointBefore = [&](size_t k) -> const std::array<double, 4>& { return k == 0 ? from_pos : queue[k - 1].target_pos_mm; };
    for (size_t k = 0; k < n; ++k) cum[k + 1] = cum[k] + pathLength(pointBefore(k), queue[k].target_pos_mm);

    double decel_xyz = 1e9;
    for (size_t a = 0; a < 3; ++a) decel_xyz = std::min(decel_xyz, std::max(1.0, cfg.axes[a].deceleration_mm_s2));
    auto decelIn = [&](size_t k) {
        const double len = cum[k + 1] - cum[k];
        const double da  = std::abs(queue[k].target_pos_mm[3] - pointBefore(k)[3]);
        if (da < 1e-9 || len < 1e-9 || cfg.gantryMasterAxis() >= 0) return decel_xyz;
        return std::min(decel_xyz, std::max(1.0, cfg.axes[3].deceleration_mm_s2) * len / da);
    };

    std::array<int32_t, 4> accum{};
    for (size_t a = 0; a < 4; ++a) {
        accum[a] = static_cast<int32_t>(std::llround(from_pos[a] * cfg.axes[a].steps_per_mm));
    }

    // Slow down from v0, and never go faster than the plan: it is slower in a corner, in an arc or in the cut after a rapid.
    // `at` is the place in the plan, in slices
    std::deque<PlannedSlice> result;
    double at = 0.0, v = v0_mm_s;
    bool done = false;
    while (!done && at < static_cast<double>(n) - 1e-9) {
        const size_t k0   = std::min(n - 1, static_cast<size_t>(at + 1e-9));
        const double s0   = cum[k0] + (cum[k0 + 1] - cum[k0]) * std::clamp(at - static_cast<double>(k0), 0.0, 1.0);
        const double dv   = decelIn(k0) * slice_dt_sec;
        const bool   last = v <= dv;
        const double slow = last ? v * v / (2.0 * decelIn(k0)) : (v - 0.5 * dv) * slice_dt_sec;

        const double next = std::min(at + 1.0, static_cast<double>(n));
        const size_t kn   = std::min(n - 1, static_cast<size_t>(next + 1e-9));
        const double plan = cum[kn] + (cum[kn + 1] - cum[kn]) * std::clamp(next - static_cast<double>(kn), 0.0, 1.0) - s0;
        if (plan <= slow) {
            at = next;
            if (plan < 1e-6) break; // The plan rests here
            v = std::min(v - dv, plan / slice_dt_sec);
        } else {
            size_t k = k0;
            while (k + 1 < n && cum[k + 1] < s0 + slow) ++k;
            const double len = cum[k + 1] - cum[k];
            at = static_cast<double>(k) + (len > 1e-12 ? std::clamp((s0 + slow - cum[k]) / len, 0.0, 1.0) : 1.0);
            v -= dv;
        }
        done = last;

        const size_t k    = std::min(n - 1, static_cast<size_t>(std::max(0.0, std::ceil(at - 1e-9) - 1.0)));
        const double frac = std::clamp(at - static_cast<double>(k), 0.0, 1.0);
        PlannedSlice ps = queue[k];
        ps.is_hold_decel = true;
        // A slice that goes round a corner counts to the segment after it: a stop inside of it can be before the corner
        ps.segment_from = queue[k].segment_index;
        if (frac < 1.0 - 1e-9) {
            ps.segment_from = k > 0 ? queue[k - 1].segment_index : SIZE_MAX;
            if (k > 0) ps.from_program = ps.from_program && queue[k - 1].from_program;
        }
        const auto& a_pos = pointBefore(k);
        for (size_t a = 0; a < 4; ++a) {
            ps.target_pos_mm[a] = a_pos[a] + (queue[k].target_pos_mm[a] - a_pos[a]) * frac;
            const int32_t steps = static_cast<int32_t>(std::llround(ps.target_pos_mm[a] * cfg.axes[a].steps_per_mm));
            ps.slice.delta_steps[a] = steps - accum[a];
            accum[a] = steps;
        }
        if (const int master = cfg.gantryMasterAxis(); master >= 0) {
            ps.slice.delta_steps[3] = ps.slice.delta_steps[master];
        }
        result.push_back(std::move(ps));
    }
    queue.swap(result);
}

std::vector<core::ToolpathSegment> TrajectoryPlanner::warpToolpathWithHeightMap(
    const std::vector<core::ToolpathSegment>& original_segments,
    const core::SurfaceHeightMap& map,
    double max_subdivision_len)
{
    std::vector<core::ToolpathSegment> out;
    if (original_segments.empty() || !map.is_valid) {
        return original_segments;
    }

    if (max_subdivision_len < 0.2) max_subdivision_len = 0.2;
    out.reserve(original_segments.size() * 2);

    for (const auto& seg : original_segments) {
        if (seg.type == core::SegmentType::ToolChange || seg.type == core::SegmentType::Dwell ||
            seg.type == core::SegmentType::ProgramStop || seg.hasMachineTarget() ||
            seg.axisFrame(2) == core::kAxisFromStart || seg.axisFrame(2) == core::kAxisFromMachine)
        {
            // Non-motion and machine-coordinate (G53/G28) moves are never warped, nor is a height that does not count
            // from the workpiece
            core::ToolpathSegment copy = seg;
            copy.segment_index = out.size();
            out.push_back(copy);
            continue;
        }

        double dx = seg.end_xyza_mm[0] - seg.start_xyza_mm[0];
        double dy = seg.end_xyza_mm[1] - seg.start_xyza_mm[1];
        double dz = seg.end_xyza_mm[2] - seg.start_xyza_mm[2];
        double da = seg.end_xyza_mm[3] - seg.start_xyza_mm[3];
        double len_xy = std::hypot(dx, dy);

        int num_sub = 1;
        if (len_xy > max_subdivision_len) {
            num_sub = static_cast<int>(std::ceil(len_xy / max_subdivision_len));
        }

        if (num_sub <= 1) {
            core::ToolpathSegment wseg = seg;
            wseg.segment_index = out.size();
            wseg.start_xyza_mm[2] += map.getInterpolatedZ(wseg.start_xyza_mm[0], wseg.start_xyza_mm[1]);
            wseg.end_xyza_mm[2]   += map.getInterpolatedZ(wseg.end_xyza_mm[0], wseg.end_xyza_mm[1]);
            double d_x = wseg.end_xyza_mm[0] - wseg.start_xyza_mm[0];
            double d_y = wseg.end_xyza_mm[1] - wseg.start_xyza_mm[1];
            double d_z = wseg.end_xyza_mm[2] - wseg.start_xyza_mm[2];
            double d_a = wseg.end_xyza_mm[3] - wseg.start_xyza_mm[3];
            wseg.length_mm = std::sqrt(d_x * d_x + d_y * d_y + d_z * d_z + d_a * d_a);
            out.push_back(wseg);
        } else {
            for (int k = 0; k < num_sub; ++k) {
                double u0 = static_cast<double>(k) / static_cast<double>(num_sub);
                double u1 = static_cast<double>(k + 1) / static_cast<double>(num_sub);

                core::ToolpathSegment sub = seg;
                sub.segment_index = out.size();
                sub.exact_stop = seg.exact_stop && (k == num_sub - 1); // G61: stop at the end of the programmed move
                sub.start_xyza_mm = {
                    seg.start_xyza_mm[0] + dx * u0,
                    seg.start_xyza_mm[1] + dy * u0,
                    seg.start_xyza_mm[2] + dz * u0,
                    seg.start_xyza_mm[3] + da * u0
                };
                sub.end_xyza_mm = {
                    seg.start_xyza_mm[0] + dx * u1,
                    seg.start_xyza_mm[1] + dy * u1,
                    seg.start_xyza_mm[2] + dz * u1,
                    seg.start_xyza_mm[3] + da * u1
                };

                sub.start_xyza_mm[2] += map.getInterpolatedZ(sub.start_xyza_mm[0], sub.start_xyza_mm[1]);
                sub.end_xyza_mm[2]   += map.getInterpolatedZ(sub.end_xyza_mm[0], sub.end_xyza_mm[1]);

                double sx = sub.end_xyza_mm[0] - sub.start_xyza_mm[0];
                double sy = sub.end_xyza_mm[1] - sub.start_xyza_mm[1];
                double sz = sub.end_xyza_mm[2] - sub.start_xyza_mm[2];
                double sa = sub.end_xyza_mm[3] - sub.start_xyza_mm[3];
                sub.length_mm = std::sqrt(sx * sx + sy * sy + sz * sz + sa * sa);

                out.push_back(sub);
            }
        }
    }
    return out;
}

} // namespace rnr::planner
