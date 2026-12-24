-- ============================================================================
-- BreakoutCNC - Custom Macro M100: Engage Pneumatic Clamp / Vacuum
-- Actuates auxiliary output OUT2. Give OUT2 the function "Custom output" first (Inputs & Outputs): as
-- "Spindle direction" a program switches it with M3, M4 and M5, and the clamp would open
-- ============================================================================

cnc.log("Custom Macro M100: Engaging Workpiece Clamp (OUT2 ON)...")
cnc.set_output(2, true)
cnc.sleep_ms(250) -- Dwell for pneumatic pressure to build
cnc.log("Workpiece Clamp Engaged.")
