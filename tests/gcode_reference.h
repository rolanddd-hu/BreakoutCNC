#pragma once
// A second, independent reading of G-code: where the machine must go, line by line, in machine coordinates. Random programs
// go through it and through the parser and planner; both must name the same places. The programs leave out what a program
// may leave out: the place of an axis at the start, after G54 ... G59, after G53 / G28, after a drilling cycle and with G91.
#include "core/gcode/gcode_parser.h"
#include "core/planner/trajectory_planner.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace gcode_reference {

using Point = std::array<double, 4>;

inline std::string format(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    return buf;
}

struct Random {
    std::mt19937_64 engine;
    explicit Random(uint64_t seed) : engine(seed * 7919 + 13) {}
    double real(double a, double b) { return a + (b - a) * (static_cast<double>(engine() >> 11) / 9007199254740992.0); }
    double hundredths(double a, double b) { return std::round(real(a, b) * 100.0) / 100.0; }
    int    whole(int a, int b) { return a + static_cast<int>(engine() % static_cast<uint64_t>(b - a + 1)); }
    bool   chance(double p) { return real(0.0, 1.0) < p; }
};

struct Leg {
    size_t line = 0;
    char   kind = 'R'; // R rapid, F feed, A arc
    Point  to{};
    double cu = 0.0, cv = 0.0; // Arc centre in its plane
    int    plane = 17, direction = 2;
};

struct Machine {
    std::array<Point, 6> offsets{};
    Point  at{};
    int    workspace = 0;
    Point  g92{};
    bool   g92_set = false;
    bool   incremental = false, inch = false, rotated = false, return_to_r = false, ended = false;
    double cosine = 1.0, sine = 0.0, centre_x = 0.0, centre_y = 0.0;
    int    motion = 0, plane = 17;
    double hole_z = 0.0, r_plane = 0.0, first_z = 0.0;
    std::array<bool, 4> named{};   // In the current work coordinates (what the program itself can know)
    bool   z_from_cycle = false;   // Z is at the height G98 returned to
    std::vector<Leg> legs;

    Point turn(Point p, double s) const {
        if (!rotated) return p;
        const double x = p[0] - centre_x, y = p[1] - centre_y;
        p[0] = centre_x + x * cosine - y * s;
        p[1] = centre_y + x * s + y * cosine;
        return p;
    }
    Point work() const {
        Point p{};
        for (size_t a = 0; a < 4; ++a) p[a] = at[a] - offsets[static_cast<size_t>(workspace)][a];
        return p;
    }
    Point programmed() const {
        Point p = turn(work(), -sine);
        for (size_t a = 0; a < 4; ++a) p[a] -= g92[a];
        return p;
    }
    void go(size_t line, char kind, const Point& to) {
        Leg leg;
        leg.line = line;
        leg.kind = kind;
        leg.to = to;
        legs.push_back(leg);
        at = to;
    }
    void toMachineCoordinate(size_t a) {
        named[a] = false;
        if (a == 2) z_from_cycle = false;
    }

    void run(size_t line, const std::string& text) {
        if (ended) return;
        std::map<char, double> words;
        std::vector<int> g; // G-codes times 10
        std::istringstream in(text);
        for (std::string word; in >> word;) {
            const double v = std::atof(word.c_str() + 1);
            if (word[0] == 'G') g.push_back(static_cast<int>(std::lround(v * 10.0)));
            else if (word[0] == 'M') ended = ended || v == 30.0;
            else words[word[0]] = v;
        }
        auto has = [&](int code) { return std::find(g.begin(), g.end(), code) != g.end(); };
        for (const int code : g) {
            if (code == 0 || code == 10 || code == 20 || code == 30 || code == 800) motion = code == 800 ? 0 : code / 10;
            if (code == 730 || code == 810 || code == 820 || code == 830) { motion = code / 10; first_z = at[2]; }
            if (code >= 170 && code <= 190) plane = code / 10;
            if (code == 200 || code == 210) inch = code == 200;
            if (code == 900 || code == 910) incremental = code == 910;
            if (code == 980 || code == 990) return_to_r = code == 990;
            if (code >= 540 && code <= 590) {
                if (workspace != code / 10 - 54) named = {};
                workspace = code / 10 - 54;
            }
            if (code == 921) { g92 = {}; g92_set = false; named = {}; }
        }
        const double unit = inch ? 25.4 : 1.0;
        std::array<bool, 4> given{};
        Point value{};
        for (size_t a = 0; a < 4; ++a) {
            const auto it = words.find("XYZA"[a]);
            if (it == words.end()) continue;
            given[a] = true;
            value[a] = it->second * (a < 3 ? unit : 1.0); // A is in degrees
        }
        const bool any = given[0] || given[1] || given[2] || given[3];
        const Point& offset = offsets[static_cast<size_t>(workspace)];
        if (has(680)) {
            rotated = true;
            centre_x = words['A'] * unit;
            centre_y = words['B'] * unit;
            cosine = std::cos(words['R'] * 3.14159265358979323846 / 180.0);
            sine = std::sin(words['R'] * 3.14159265358979323846 / 180.0);
            return;
        }
        if (has(690)) rotated = false;
        if (has(920)) {
            const Point p = work();
            for (size_t a = 0; a < 4; ++a) if (given[a]) { g92[a] = p[a] - value[a]; named[a] = true; }
            g92_set = true;
            return;
        }

        Point to = at;
        if (any && !has(530) && !has(280)) {
            if (incremental) {
                Point d{};
                for (size_t a = 0; a < 4; ++a) if (given[a]) d[a] = value[a];
                if (rotated) d = {d[0] * cosine - d[1] * sine, d[0] * sine + d[1] * cosine, d[2], d[3]};
                for (size_t a = 0; a < 4; ++a) to[a] = at[a] + d[a];
            } else {
                Point p = turn(work(), -sine);
                for (size_t a = 0; a < 4; ++a) {
                    if (!given[a]) continue;
                    p[a] = value[a] + g92[a];
                    named[a] = true;
                    if (a == 2) z_from_cycle = false;
                }
                p = turn(p, sine);
                const bool both = rotated && (given[0] || given[1]);
                for (size_t a = 0; a < 4; ++a) if (given[a] || (both && a < 2)) to[a] = p[a] + offset[a];
            }
        }

        if (has(530)) {
            for (size_t a = 0; a < 4; ++a) if (given[a]) { to[a] = value[a]; toMachineCoordinate(a); }
            go(line, motion == 0 ? 'R' : 'F', to);
        } else if (has(280)) { // Only written with G91
            for (size_t a = 0; a < 4; ++a) if (given[a]) to[a] = at[a] + value[a];
            go(line, 'R', to);
            for (size_t a = 0; a < 4; ++a) if (given[a]) { to[a] = 0.0; toMachineCoordinate(a); }
            go(line, 'R', to);
        } else if (motion >= 73) {
            if (words.count('R')) r_plane = words['R'] * unit;
            if (given[2]) hole_z = value[2];
            if (any) {
                const double r = r_plane + g92[2] + offset[2];
                Point p = at;
                if (p[2] < r) { p[2] = r; go(line, 'R', p); }
                p[0] = to[0]; p[1] = to[1];                                     go(line, 'R', p);
                p[2] = r;                                                       go(line, 'R', p);
                p[2] = hole_z + g92[2] + offset[2];                             go(line, 'F', p);
                p[2] = return_to_r ? r : std::max(r, first_z);                  go(line, 'R', p);
                named[2] = return_to_r;
                z_from_cycle = !return_to_r;
            }
        } else if (motion >= 2) {
            if (any) {
                Leg leg;
                const size_t u = plane == 19 ? 1 : 0, v = plane == 17 ? 1 : 2;
                leg.line = line;
                leg.kind = 'A';
                leg.to = to;
                leg.plane = plane;
                leg.direction = motion;
                leg.cu = at[u] + words["IJK"[u]] * unit;
                leg.cv = at[v] + words["IJK"[v]] * unit;
                legs.push_back(leg);
                at = to;
            }
        } else if (any) {
            go(line, motion == 0 ? 'R' : 'F', to);
        }
    }
};

inline std::string randomProgram(Random& r, Machine m, int blocks) {
    std::string text;
    size_t line = 0;
    auto add = [&](const std::string& s) { text += s + "\n"; m.run(line++, s); };
    auto word = [&](size_t a, double mm) { return format(" %c%.5f", "XYZA"[a], m.inch && a < 3 ? mm / 25.4 : mm); };
    auto value = [&](size_t a) { return m.incremental ? r.hundredths(-3, 3) : a == 2 ? r.hundredths(-3, 6) : r.hundredths(0, 12); };
    auto g80 = [&] { return std::string(m.motion >= 73 ? "G80 " : ""); };
    add("G21 G90");
    for (int b = 0; b < blocks; ++b) {
        const int pick = r.whole(0, 25), axes = r.whole(1, 7);
        const double unit = m.inch ? 25.4 : 1.0;
        const Point p = m.programmed();
        const bool knows_xy = m.named[0] && m.named[1];
        if (pick <= 8) {
            std::string s = g80() + (pick <= 3 ? "G0" : "G1");
            const bool both = m.rotated && !m.incremental && (axes & 3) != 0 && !knows_xy; // Turned: it must know both
            for (size_t a = 0; a < 3; ++a) if (((axes >> a) & 1) != 0 || (both && a < 2)) s += word(a, value(a));
            if (r.chance(0.1)) s += word(3, r.hundredths(-20, 20));
            add(s + (pick <= 3 ? "" : " F1500"));
        } else if (pick <= 12) {
            const size_t u = m.plane == 19 ? 1 : 0, v = m.plane == 17 ? 1 : 2, n = 3 - u - v;
            if (m.rotated || (!m.incremental && !(m.named[u] && m.named[v]))) continue; // It must know where the arc begins
            const double radius = r.real(0.5, 4), from = r.real(-3.14, 3.14), sweep = r.real(0.2, 6.0);
            const bool cw = r.chance(0.5);
            const double du = -radius * std::cos(from), dv = -radius * std::sin(from);
            const double to = from + (cw ? -sweep : sweep) * (m.plane == 18 ? -1 : 1);
            const double eu = du + radius * std::cos(to), ev = dv + radius * std::sin(to);
            std::string s = g80() + (cw ? "G2" : "G3");
            s += word(u, m.incremental ? eu : p[u] + eu) + word(v, m.incremental ? ev : p[v] + ev);
            if (r.chance(0.3)) s += word(n, value(n));
            add(s + format(" %c%.5f %c%.5f F1500", "IJK"[u], du / unit, "IJK"[v], dv / unit));
        } else if (pick == 13) {
            add(m.inch ? "G21" : "G20");
        } else if (pick <= 15) {
            add(m.incremental ? "G90" : "G91");
        } else if (pick <= 17) {
            if (!m.g92_set) add(format("G%d", r.whole(54, 59)));
        } else if (pick == 18) {
            if (m.incremental) continue;
            std::string s = g80() + "G53 G0";
            for (size_t a = 0; a < 3; ++a) if (((axes >> a) & 1) != 0) s += word(a, r.hundredths(-5, 5));
            add(s);
        } else if (pick == 19) {
            if (!m.incremental) add("G91");
            std::string s = g80() + "G28";
            for (size_t a = 0; a < 3; ++a) if (((axes >> a) & 1) != 0) s += word(a, 0);
            add(s);
            if (r.chance(0.7)) add("G90");
        } else if (pick <= 21) {
            if (m.incremental) continue;
            if (m.plane != 17) add("G17");
            const bool both = m.rotated && !knows_xy;
            std::string s = std::string(r.chance(0.7) ? "G98" : "G99") + format(" G%d", std::array{73, 81, 82, 83}[static_cast<size_t>(r.whole(0, 3))]);
            for (size_t a = 0; a < 2; ++a) if (both || r.chance(0.8)) s += word(a, r.hundredths(0, 12));
            s += word(2, r.hundredths(-3, -0.5));
            add(s + format(" R%.5f Q%.5f P0.01 F1500", r.hundredths(0.5, 2) / unit, 0.7 / unit));
            for (int more = r.whole(0, 2); more > 0; --more) {
                add((word(0, r.hundredths(0, 12)) + (r.chance(0.5) ? word(1, r.hundredths(0, 12)) : "")).substr(1));
            }
            if (r.chance(0.6)) add("G80");
        } else if (pick == 22) {
            if (m.rotated || m.incremental || m.motion >= 73 || (m.z_from_cycle && (axes & 4) != 0)) continue;
            std::string s = "G92";
            for (size_t a = 0; a < 3; ++a) if (((axes >> a) & 1) != 0) s += word(a, r.hundredths(0, 5));
            add(s);
        } else if (pick == 23) {
            if (m.g92_set) add("G92.1");
        } else if (pick == 24) {
            if (m.motion >= 73) add("G80");
            if (m.rotated) add("G69");
            else if (m.plane == 17 && !m.g92_set) add(format("G68 A%.4f B%.4f R%.3f", 6 / unit, 6 / unit, r.real(-90, 90)));
        } else if (!m.rotated) {
            add(format("G%d", r.whole(17, 19)));
        }
    }
    add("M30");
    return text;
}

inline double farthest(const Point& a, const Point& b) {
    double d = 0.0;
    for (size_t i = 0; i < 4; ++i) d = std::max(d, std::abs(a[i] - b[i]));
    return d;
}

// Empty when the parser and the planner's targets say the same as the reading above
inline std::string compare(uint64_t seed, std::string* program = nullptr) {
    using namespace rnr;
    Random r(seed);
    Machine m;
    std::array<Point, 6> offsets_at_load{}; // The work offsets change between loading and Cycle Start
    for (size_t w = 0; w < 6; ++w) {
        for (size_t a = 0; a < 4; ++a) {
            m.offsets[w][a] = r.hundredths(-5, 5);
            offsets_at_load[w][a] = r.hundredths(-5, 5);
        }
    }
    for (double& v : m.at) v = r.hundredths(-8, 8);
    m.workspace = r.whole(0, 5);
    const Point start = m.at;
    const std::string text = randomProgram(r, m, r.whole(3, 25));
    if (program) *program = text;

    gcode::ParseOptions options;
    options.start_unknown = true;
    options.initial_workspace = core::kActiveWorkspace;
    const auto parsed = std::make_shared<const gcode::ParseResult>(
        gcode::GCodeParser::parse(text, {0, 0, 0, 0}, 0.3, offsets_at_load[static_cast<size_t>(m.workspace)], options));
    if (parsed->hasErrors()) return "refused: " + parsed->firstErrorText();

    planner::FrameContext frame;
    frame.enabled = true;
    frame.workspace_offsets = m.offsets;
    frame.plan_workspace = static_cast<uint8_t>(r.whole(0, 5));
    frame.start_workspace = static_cast<uint8_t>(m.workspace);
    frame.start_known = true;
    frame.start_machine_mm = start;
    frame.parse_offset_mm = parsed->parse_offset_mm;
    frame.machine_targets = std::shared_ptr<const std::vector<core::MachineTarget>>(parsed, &parsed->machine_targets);
    auto place = [&](const core::ToolpathSegment& s) {
        Point p = planner::TrajectoryPlanner::transformTarget(s, frame);
        for (size_t a = 0; a < 4; ++a) p[a] += frame.workspace_offsets[frame.plan_workspace][a];
        return p;
    };

    std::istringstream in(text);
    size_t line = 0;
    for (std::string l; std::getline(in, l);) m.run(line++, l);
    std::vector<Leg> want;
    Point at = start;
    for (const auto& leg : m.legs) {
        if (leg.kind != 'A' && farthest(leg.to, at) < 1e-3) continue;
        want.push_back(leg);
        at = leg.to;
    }

    struct Corner { size_t line; bool feed; Point to; uint32_t arc; };
    std::vector<Corner> got;
    at = start;
    for (const auto& s : parsed->segments) {
        const Point to = place(s);
        const bool moves = s.type != core::SegmentType::Dwell && s.type != core::SegmentType::ToolChange &&
                           s.type != core::SegmentType::ProgramStop;
        if (!moves) {
            if (farthest(to, at) > 2e-3) return format("line %zu: a stop is at another place", s.gcode_line + 1);
            continue;
        }
        const bool arc = s.arc_index != core::kNoArc;
        if (!arc && farthest(to, at) < 1e-3) continue;
        if (arc) {
            const auto leg = std::find_if(want.begin(), want.end(), [&](const Leg& l) { return l.kind == 'A' && l.line == s.gcode_line; });
            if (leg == want.end()) return format("line %zu: not an arc", s.gcode_line + 1);
            const size_t u = leg->plane == 19 ? 1 : 0, v = leg->plane == 17 ? 1 : 2;
            const double u0 = at[u] - leg->cu, v0 = at[v] - leg->cv, u1 = to[u] - leg->cu, v1 = to[v] - leg->cv;
            const double cross = u0 * v1 - v0 * u1;
            const bool ccw = (leg->direction == 3) != (leg->plane == 18);
            if (std::abs(std::hypot(u0, v0) - std::hypot(u1, v1)) > 4e-3) return format("line %zu: off the arc", s.gcode_line + 1);
            if (std::abs(cross) > 1e-6 && (cross > 0.0) != ccw) return format("line %zu: the arc turns the wrong way", s.gcode_line + 1);
        }
        const size_t k = got.empty() ? 0 : got.size() - 1;
        if (arc && !got.empty() && got.back().arc == s.arc_index) {
            got.back().to = to; // The same arc
        } else if (!got.empty() && k < want.size() && got.back().arc == core::kNoArc && want[k].kind == 'F' && got.back().line == s.gcode_line &&
                   got.back().to[2] > want[k].to[2] + 1e-3) {
            got.back().to = to; // Pecking, still on the way to the bottom of the hole
        } else {
            got.push_back({s.gcode_line, s.type != core::SegmentType::RapidMove, to, s.arc_index});
        }
        at = to;
    }
    for (size_t i = 0; i < std::max(got.size(), want.size()); ++i) {
        if (i >= got.size()) return format("line %zu: a move is missing", want[i].line + 1);
        if (i >= want.size()) return format("line %zu: a move too many", got[i].line + 1);
        if (got[i].line != want[i].line || got[i].feed != (want[i].kind != 'R') || farthest(got[i].to, want[i].to) > 2e-3) {
            const Point &g = got[i].to, &w = want[i].to;
            return format("line %zu goes to X%.3f Y%.3f Z%.3f A%.3f, line %zu should go to X%.3f Y%.3f Z%.3f A%.3f", got[i].line + 1,
                          g[0], g[1], g[2], g[3], want[i].line + 1, w[0], w[1], w[2], w[3]);
        }
    }
    return {};
}

} // namespace gcode_reference
