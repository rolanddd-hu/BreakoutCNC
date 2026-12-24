-- ============================================================================
-- BreakoutCNC - Mill Probing Macro Library (probe_lib.lua)
-- Reusable routines for Outside, Inside, Center (Web/Slot/Bore/Boss), & Z touch
-- ============================================================================

local M = {}

-- Retrieve probing parameters configured in the UI (with safe fallbacks)
function M.get_config()
    local cfg = cnc.get_probe_config() or {}
    return {
        tip_dia       = cfg.tip_diameter or 6.0,
        tip_radius    = (cfg.tip_diameter or 6.0) * 0.5,
        plate_h       = cfg.plate_thickness or 15.0,
        fast_feed     = cfg.fast_feed or 300.0,
        slow_feed     = cfg.slow_feed or 60.0,
        max_travel    = cfg.max_travel or 40.0,
        retract       = cfg.retract or 3.0,
        diameter      = cfg.diameter or 25.0,
        xy_clearance  = cfg.xy_clearance or 10.0,
        probe_depth   = cfg.probe_depth or 6.0,
        size_x        = cfg.size_x or 50.0,
        size_y        = cfg.size_y or 50.0,
    }
end

-- Moves one axis by a distance at rapid speed (G91 counts for this one command only)
function M.step(axis, distance)
    cnc.gcode(string.format("G91 G0 %s%.3f", axis, distance))
    cnc.wait_idle()
end

-- Core two-stage probing along a single axis
-- Returns the probed work coordinate (number) on success, or nil on failure. The axis runs on a little after the contact:
-- set zeros from this number, not from where the axis stands
-- inside: true in a hole, a slot or a pocket. The probe then goes back no further than it came: the other wall may be near
function M.touch(axis, travel_dir, max_dist, inside)
    axis = string.upper(axis)
    local cfg = M.get_config()
    max_dist = max_dist or cfg.max_travel
    local signed_travel = (travel_dir >= 0) and max_dist or -max_dist

    if cnc.is_probe_tripped() then
        cnc.log("Probe aborted: Touch probe is already in contact!", true)
        return nil
    end

    -- 1. Fast approach
    local name = string.lower(axis)
    local start = cnc.get_work_pos()[name]
    local res = cnc.probe(axis, signed_travel, cfg.fast_feed)
    if not res.hit then
        cnc.log(string.format("Probe %s: No contact within %.1f mm search travel.", axis, max_dist), true)
        return nil
    end

    -- 2. Small retract back
    local back = cfg.retract
    if inside then back = math.min(back, math.abs(res[name] - start)) end
    local back_dir = (travel_dir >= 0) and -back or back
    M.step(axis, back_dir)
    cnc.sleep_ms(80)

    -- 3. Slow precision latch
    local latch_travel = (travel_dir >= 0) and (cfg.retract * 1.6) or -(cfg.retract * 1.6)
    res = cnc.probe(axis, latch_travel, cfg.slow_feed)
    if not res.hit then
        cnc.log(string.format("Probe %s: Precision latch failed.", axis), true)
        return nil
    end

    local hit_pos = res[name]

    -- 4. Retract back to start clearance
    M.step(axis, back_dir)

    return hit_pos
end

-- Moves the work zero of one axis so that `coord` (as returned by M.touch) becomes `value`
function M.set_zero_at(axis, coord, value)
    local new_pos = cnc.get_work_pos()[string.lower(axis)] - coord + value
    cnc.set_work_pos(axis, new_pos)
    cnc.gcode(string.format("G90 G92 %s%.4f", axis, new_pos))
    cnc.wait_idle()
end

-- Drives one axis to a work position at the probing feed, on a way that should be free. This is a probe move: when the probe
-- touches something, the board stops at once and it goes back a little. Returns true when the position was reached.
function M.guarded_move(axis, target)
    local name = string.lower(axis)
    local feed = M.get_config().fast_feed
    if not cnc.board().connected then -- Simulator: nothing to touch, but every probe move finds a contact there
        cnc.gcode(string.format("G90 G1 %s%.3f F%.1f", axis, target, feed))
        cnc.wait_idle()
        return true
    end
    local start = cnc.get_work_pos()[name]
    local distance = target - start
    if math.abs(distance) < 0.005 then return true end
    local res = cnc.probe(axis, distance, feed)
    if res.hit or cnc.is_probe_tripped() then
        cnc.log(string.format("Probe touched something on the way in %s and stopped.", axis), true)
        local back = math.min(M.get_config().retract, math.abs(cnc.get_work_pos()[name] - start))
        if back > 0.0 then M.step(axis, (distance > 0) and -back or back) end
        return false
    end
    if math.abs(cnc.get_work_pos()[name] - target) > 0.05 then
        cnc.log(string.format("The way in %s was not finished.", axis), true)
        return false
    end
    return true
end

-- ----------------------------------------------------------------------------
-- PROBE Z ROUTINE (Tool Setter / Touch Plate or Direct Workpiece Surface)
-- ----------------------------------------------------------------------------
function M.probe_z(on_workpiece)
    local cfg = M.get_config()
    local is_direct_workpiece = (on_workpiece == true)
    local z_target = is_direct_workpiece and 0.0 or cfg.plate_h

    if is_direct_workpiece then
        cnc.log("Starting Z Direct Workpiece Touch-Off (Z=0 on metal stock)...")
    else
        cnc.log(string.format("Starting Z Tool Setter Touch-Off (Plate: %.3f mm)...", cfg.plate_h))
    end

    local hit_z = M.touch("Z", -1, cfg.max_travel)
    if not hit_z then return false end

    -- Set Work Z: the contact point is the plate surface or the workpiece
    M.set_zero_at("Z", hit_z, z_target)

    -- Retract to clearance above plate or workpiece
    local safe_retract_z = z_target + cfg.retract + 5.0
    cnc.gcode(string.format("G90 G0 Z%.3f", safe_retract_z))
    cnc.wait_idle()

    if is_direct_workpiece then
        cnc.log("Z touch-off complete! Work Z zeroed to workpiece surface (0.000 mm).")
    else
        cnc.log(string.format("Z touch-off complete! Work Z set to %.3f mm (Plate thickness).", cfg.plate_h))
    end
    return true
end

-- ----------------------------------------------------------------------------
-- OUTSIDE EDGE & CORNER ROUTINES
-- ----------------------------------------------------------------------------
-- Probes single outside edge along axis ("X" or "Y").
-- travel_dir: +1 (probing toward +) or -1 (probing toward -)
-- Operator positions probe outside the edge, at or slightly above probe depth.
function M.probe_outside_edge(axis, travel_dir, set_zero, max_dist)
    axis = string.upper(axis)
    local cfg = M.get_config()
    cnc.log(string.format("Probing Outside Edge %s (%s)...", axis, (travel_dir > 0) and "+" or "-"))

    local hit_pos = M.touch(axis, travel_dir, max_dist)
    if not hit_pos then return false end

    -- Edge position accounts for tip radius (contact occurs at tip boundary)
    local edge_coord = (travel_dir > 0) and (hit_pos + cfg.tip_radius) or (hit_pos - cfg.tip_radius)

    if set_zero ~= false then
        M.set_zero_at(axis, edge_coord, 0.0)
        cnc.log(string.format("Outside %s Edge set to 0.000 mm (Tip compensated: %.3f mm)", axis, cfg.tip_radius))
    else
        cnc.log(string.format("Outside %s Edge found at %.3f mm", axis, edge_coord))
    end

    return true, edge_coord
end

-- Probes outside corner (e.g. Top-Left, Bottom-Right): touches the X edge, drives around the corner, touches the Y edge.
-- dir_x: +1 (probe right) or -1 (probe left)
-- dir_y: +1 (probe up/North) or -1 (probe down/South)
-- Operator positions probe beside the X edge, below the upper side, at most XY Clearance from the corner. Z does not move.
function M.probe_outside_corner(dir_x, dir_y)
    local cfg = M.get_config()
    cnc.log("Probing Outside Corner...")

    -- Probe X edge first
    local ok_x, x_val = M.probe_outside_edge("X", dir_x, true)
    if not ok_x then return false end

    -- Around the corner. The tip is beside the X edge, up to `clear` from the corner along Y: past the corner it has at
    -- least `clear` of air. Then in front of the Y edge, `clear` in from the corner (the X edge is X0 now)
    local clear = cfg.xy_clearance
    if not M.guarded_move("Y", cnc.get_work_pos().y - dir_y * (2.0 * clear + cfg.tip_radius)) then return false end
    if not M.guarded_move("X", dir_x * clear) then return false end

    -- Probe Y edge second: it is at most 2 * clear away
    local ok_y, y_val = M.probe_outside_edge("Y", dir_y, true, math.max(cfg.max_travel, 2.0 * clear + cfg.tip_dia))
    if not ok_y then return false end

    cnc.log("Outside Corner zeroed successfully! (X=0, Y=0)")
    return true
end

-- ----------------------------------------------------------------------------
-- INSIDE EDGE & CORNER ROUTINES (Pockets / Cavities)
-- ----------------------------------------------------------------------------
-- Operator positions probe inside the pocket.
-- travel_dir: +1 (moves toward + wall) or -1 (moves toward - wall)
function M.probe_inside_edge(axis, travel_dir, set_zero)
    axis = string.upper(axis)
    local cfg = M.get_config()
    cnc.log(string.format("Probing Inside Wall %s (%s)...", axis, (travel_dir > 0) and "+" or "-"))

    local hit_pos = M.touch(axis, travel_dir, nil, true)
    if not hit_pos then return false end

    local wall_coord = (travel_dir > 0) and (hit_pos + cfg.tip_radius) or (hit_pos - cfg.tip_radius)

    if set_zero ~= false then
        M.set_zero_at(axis, wall_coord, 0.0)
        cnc.log(string.format("Inside %s Wall set to 0.000 mm", axis))
    end

    return true, wall_coord
end

function M.probe_inside_corner(dir_x, dir_y)
    local cfg = M.get_config()
    cnc.log("Probing Inside Pocket Corner...")

    local start_x = cnc.get_work_pos().x
    local ok_x, x_val = M.probe_inside_edge("X", dir_x, true)
    if not ok_x then return false end

    -- A little further from this wall for the way in Y, but not beyond the start (the wall is X0 now)
    local room = math.abs((start_x - x_val) - cnc.get_work_pos().x)
    M.step("X", (dir_x > 0) and -math.min(cfg.retract, room) or math.min(cfg.retract, room))

    local ok_y, y_val = M.probe_inside_edge("Y", dir_y, true)
    if not ok_y then return false end

    cnc.log("Inside Corner zeroed successfully! (X=0, Y=0)")
    return true
end

-- ----------------------------------------------------------------------------
-- CENTER FINDING ROUTINES
-- ----------------------------------------------------------------------------

-- 1. Inside Bore / Pocket Circular Center (4-point probe: -X, +X, -Y, +Y)
function M.probe_inside_bore_center()
    local cfg = M.get_config()
    local approx_r = cfg.diameter * 0.5
    local search_dist = approx_r + 10.0
    cnc.log(string.format("Probing Inside Bore Center (Approx Diam: %.1f mm)...", cfg.diameter))

    -- Probe X-
    local start = cnc.get_work_pos()
    local x_minus = M.touch("X", -1, search_dist, true)
    if not x_minus then return false end

    -- Back to where it started: this place is free, whatever the real diameter is
    cnc.gcode(string.format("G90 G0 X%.3f", start.x))
    cnc.wait_idle()

    -- Probe X+
    local x_plus = M.touch("X", 1, search_dist, true)
    if not x_plus then return false end

    -- Center X is midpoint
    local center_x = (x_minus + x_plus) * 0.5
    cnc.gcode(string.format("G90 G0 X%.3f", center_x))
    cnc.wait_idle()

    -- Probe Y-
    local y_minus = M.touch("Y", -1, search_dist, true)
    if not y_minus then return false end

    cnc.gcode(string.format("G90 G0 Y%.3f", start.y))
    cnc.wait_idle()

    -- Probe Y+
    local y_plus = M.touch("Y", 1, search_dist, true)
    if not y_plus then return false end

    local center_y = (y_minus + y_plus) * 0.5
    cnc.gcode(string.format("G90 G0 Y%.3f", center_y))
    cnc.wait_idle()

    -- Set Work Coordinates to X=0, Y=0 at Bore Center
    cnc.set_work_pos("X", 0.0)
    cnc.set_work_pos("Y", 0.0)
    cnc.gcode("G90 G92 X0 Y0")
    cnc.wait_idle()

    local measured_diam_x = (x_plus - x_minus) + cfg.tip_dia
    local measured_diam_y = (y_plus - y_minus) + cfg.tip_dia
    cnc.log(string.format("Bore Center found! Diameters: X=%.3f mm, Y=%.3f mm. Zeroed X=0, Y=0.", measured_diam_x, measured_diam_y))
    return true
end

-- 2. Inside Slot Center (Single axis: "X" or "Y")
function M.probe_inside_slot_center(axis)
    axis = string.upper(axis)
    local cfg = M.get_config()
    local approx_w = (axis == "X") and cfg.size_x or cfg.size_y
    local search_dist = (approx_w * 0.5) + 10.0
    cnc.log(string.format("Probing Inside %s Slot Center...", axis))

    local start = cnc.get_work_pos()[string.lower(axis)]
    local p_minus = M.touch(axis, -1, search_dist, true)
    if not p_minus then return false end

    -- Back to where it started: this place is free, whatever the real width is
    cnc.gcode(string.format("G90 G0 %s%.3f", axis, start))
    cnc.wait_idle()

    local p_plus = M.touch(axis, 1, search_dist, true)
    if not p_plus then return false end

    local center = (p_minus + p_plus) * 0.5
    cnc.gcode(string.format("G90 G0 %s%.3f", axis, center))
    cnc.wait_idle()

    cnc.set_work_pos(axis, 0.0)
    cnc.gcode(string.format("G90 G92 %s0", axis))
    cnc.wait_idle()

    local slot_width = (p_plus - p_minus) + cfg.tip_dia
    cnc.log(string.format("Inside %s Slot Center zeroed! Measured Width: %.3f mm.", axis, slot_width))
    return true
end

-- 3. Outside Web Center (Automated 2-point touch across boss / web)
-- Operator positions probe above the approximate center of the web at safe clearance height.
function M.probe_outside_web_center(axis)
    axis = string.upper(axis)
    local cfg = M.get_config()
    local approx_w = (axis == "X") and cfg.size_x or cfg.size_y
    local clearance_dist = (approx_w * 0.5) + cfg.retract + cfg.tip_dia + 4.0
    local plunge_depth = (cfg.probe_depth and cfg.probe_depth > 0) and cfg.probe_depth or 5.0

    cnc.log(string.format("Starting Automated Outside %s Web Probing (Approx width: %.2f mm)...", axis, approx_w))

    -- Step 1: Record safe Z clearance above the boss/web
    local cur_z = cnc.get_work_pos().z

    -- Down beside the part. With a size that is much too small the probe is still above it: it stops at the first contact
    local function plunge()
        if M.guarded_move("Z", cur_z - plunge_depth) then return true end
        cnc.gcode(string.format("G90 G0 Z%.3f", cur_z))
        cnc.wait_idle()
        cnc.log(string.format("The part is wider than the %.1f mm in the probe settings.", approx_w), true)
        return false
    end

    -- Step 2: Traverse to negative side
    M.step(axis, -clearance_dist)

    -- Step 3: Plunge Z down into probe depth
    if not plunge() then return false end

    -- Step 4: Touch side 1 (+ direction toward center)
    local p_minus = M.touch(axis, 1, clearance_dist + 5.0)
    if not p_minus then
        cnc.gcode(string.format("G90 G0 Z%.3f", cur_z))
        cnc.wait_idle()
        return false
    end

    -- Step 5: Retract Z back to safe clearance
    cnc.gcode(string.format("G90 G0 Z%.3f", cur_z))
    cnc.wait_idle()

    -- Step 6: Traverse over web to positive side
    M.step(axis, clearance_dist * 2.0)

    -- Step 7: Plunge Z down into probe depth
    if not plunge() then return false end

    -- Step 8: Touch side 2 (- direction toward center)
    local p_plus = M.touch(axis, -1, clearance_dist + 5.0)
    if not p_plus then
        cnc.gcode(string.format("G90 G0 Z%.3f", cur_z))
        cnc.wait_idle()
        return false
    end

    -- Step 9: Retract Z back to safe clearance
    cnc.gcode(string.format("G90 G0 Z%.3f", cur_z))
    cnc.wait_idle()

    -- Step 10: Calculate center and move there at safe Z
    local center = (p_minus + p_plus) * 0.5
    cnc.gcode(string.format("G90 G0 %s%.3f", axis, center))
    cnc.wait_idle()

    cnc.set_work_pos(axis, 0.0)
    cnc.gcode(string.format("G90 G92 %s0", axis))
    cnc.wait_idle()

    local web_width = (p_plus - p_minus) - cfg.tip_dia
    cnc.log(string.format("Outside %s Web Center zeroed! Measured Width: %.3f mm.", axis, web_width))
    return true
end

-- 4. Outside Circular Boss Center (4-point cross probing: X then Y)
-- Operator positions probe above the approximate boss center at safe clearance height.
function M.probe_outside_boss_center()
    cnc.log("Starting Automated Outside Circular Boss Center Probing...")
    local ok_x = M.probe_outside_web_center("X")
    if not ok_x then return false end

    local ok_y = M.probe_outside_web_center("Y")
    if not ok_y then return false end

    cnc.log("Outside Circular Boss Center successfully zeroed! (X=0, Y=0)")
    return true
end

return M
