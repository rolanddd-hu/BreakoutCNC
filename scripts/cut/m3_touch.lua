-- ============================================================================
-- BreakoutCNC - Plasma Sheet Touch-Off (m3_touch.lua)
-- Finds the sheet, sets work Z 0 to its surface and goes up to the pierce height. The torch stays off.
-- Runs from a macro button, not by M3. For a program use "Touch off before each pierce" in BreakoutCut.
-- ============================================================================

local PIERCE_HEIGHT_MM = 3.8   -- Height above the sheet at the end
local MAX_DIVE_MM      = 60.0  -- Max Z travel down to find sheet surface

local cfg = cnc.get_probe_config()
cnc.set_torch(false)
if cnc.is_probe_tripped() then
    error("The sensor is already active. Move the torch up first")
end

cnc.log("Plasma IHS Touch-Off Started...")

-- 1. Probe downward until Ohmic or Floating Head switch trips (IHS Search Speed)
local res = cnc.probe("Z", -MAX_DIVE_MM, cfg.fast_feed)
if not res.hit then
    cnc.estop("Plasma IHS Failed: Sheet metal surface not detected!")
    return false
end

-- 2. Zero Work Z at the sheet surface: it is the floating head travel above the point where the switch tripped
local surface = res.z + cfg.floating_head_travel
cnc.set_work_pos("Z", cnc.get_work_pos().z - surface)

-- 3. Rapid to Pierce Height
cnc.gcode(string.format("G90 G0 Z%.3f", PIERCE_HEIGHT_MM))
cnc.wait_idle()

cnc.log(string.format("Work Z 0 is the sheet surface. At Pierce Height (%.2f mm).", PIERCE_HEIGHT_MM))
return true
