-- ============================================================================
-- BreakoutCNC - Custom Macro M101: Release Pneumatic Clamp / Vacuum
-- De-energizes auxiliary output OUT2. Give OUT2 the function "Custom output" first (Inputs & Outputs): as
-- "Spindle direction" a program switches it with M3, M4 and M5, and the clamp would open
-- ============================================================================

cnc.log("Custom Macro M101: Releasing Workpiece Clamp (OUT2 OFF)...")
cnc.set_output(2, false)
cnc.sleep_ms(250)
cnc.log("Workpiece Clamp Released.")
