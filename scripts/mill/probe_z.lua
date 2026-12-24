-- ============================================================================
-- BreakoutCNC - Z Tool Setter Touch-Off Routine (probe_z.lua)
-- The same routine as the PROBE Z button: plate thickness, speeds and distances come from the probe settings
-- ============================================================================

local p = dofile(cnc.resolve_path("scripts/mill/probing/probe_lib.lua"))
return p.probe_z(false)
