# Hardware Validation Checklist (after the Step 95 safety rework)

The controller changes from Step 95 pass all simulator tests, but some behaviour depends on how the
RNR Eco Motion 2.0 board actually works. Those assumptions are marked **[ASSUMPTION]** below. Work
through the phases in order and stop at the first failure.

Record results in the "Result" column of the summary table at the end. If something fails, note the
exact `active_fault_message` text shown in the UI (status bar / fault banner): most new checks report
themselves through that message.

---

## Phase 0 - Preparation (machine safe)

- [ ] **Stepper drivers powered OFF, or motor cables unplugged.** Phases 1-6 need only the board: it
      generates step pulses and counts them whether or not motors are connected.
- [ ] Spindle / torch / laser power OFF (outputs are tested via the I/O LEDs only).
- [ ] A **hardwired** E-stop that cuts driver power exists and works. The software E-stop is a second
      layer, never the only one.
- [ ] Back up `breakout_mill_settings.ini` / `breakout_cut_settings.ini` (a `.bak` is now created on
      every save, but keep your own copy too).
- [ ] Release build is current: `cmake --build build --config Release`.
- [ ] Note: `script_engine_test.exe` no longer touches the board, but `rnr_hid_test.exe` **does**: it
      sends the reset/arm handshake. Only run it with drivers off and the app closed.

---

## Automated bench check (RNR Eco Motion 2.0)

`build\Release\rnr_hardware_check.exe --yes-the-board-is-on-the-bench` drives a board on the bench through the
machine controller (motors may turn, OUT1..OUT4 switch; nothing must be connected that can cut, burn or crash). It
runs jogs, MDI moves, a job with arcs and short moves, feed hold and resume, feed override steps, a controlled stop,
an E-stop mid-job, outputs, spindle PWM, a laser job with `S0`, reconnects and position changes, and after each one
compares the board's own step counters with the position the application commanded (103 checks). It uses default
settings and never reads or writes a settings file. `--set-position-experiment` checks whether the board takes
Set Axis Positions.

Measured on the bench (firmware of the board used for development):
- The status byte read as "sequence active" is 1 whenever the board is armed (after RESET E-STOP), also at rest,
  and 0 in E-stop. It does not say whether the board is moving.
- **Set Axis Positions is ignored**: the step counters only count the steps the board runs.
- **RESET E-STOP clears the step counters** to 0 (the E-stop itself keeps them).
- So after homing, a restored position or a reset, the counters do not show machine coordinates: the application
  no longer adopts them then (before, an E-stop after homing could move the machine position by the homing distance).

---

## Automated bench check (GRBL family)

`build\Release\grbl_hardware_check.exe --yes-the-board-is-on-the-bench --port COM3` (also `--baud`, `--board grbl`
/ `grblhal` / `fluidnc`) drives a GRBL-family board on a serial port through the machine controller: connect, reading
its settings, MDI moves and a work offset, step and continuous jog, a job with an arc, spindle and coolant, feed hold,
resume and controlled stop, a G53 job after the work offset changed, outputs by hand, a probe move that touches
nothing, homing, E-stop and reset, the console. After each move it compares the position the board reports with the
commanded one. The board's settings are read, never written; moves stay within 20 mm of the start.

The board must be enabled first: it stops after RESET E-STOP with the application's reason when it cannot be (for
example an ESP32-S3 grblHAL board with nothing wired reported every input active, `Pn:XYZAHSEP`, until `$5`, `$14`
and `$6` inverted the limit, control and probe inputs). Homing is expected to be refused when `$22` is 0.

---

## Phase 1 - Board communication & watchdogs

**[ASSUMPTION] The board sends status reports continuously, at least every 500 ms.**
The new watchdog faults with *"MOTION BOARD STOPPED RESPONDING (no status reports)"* otherwise.

- [ ] With the app closed, run `build\Release\rnr_hid_test.exe`. Note "Total Reports Read ... (xx Hz)".
      Expect a steady rate (the protocol suggests ~200 Hz). **Must be well above 2 Hz.**
      Also note the "Reports: Input=.. Output=.. bytes" line (expected 49 / 27, or larger with a report ID).
- [ ] Start BreakoutMill (or BreakoutCut). Expect: connected, state **E-STOP**, no fault message.
- [ ] Wait 10 s in E-stop, press **RESET E-STOP**, wait 30 s idle.
      Expect: stays **Idle**, no "STOPPED RESPONDING" fault.
      - If it faults: the board does not report continuously while idle. Stop here and report the
        rate seen in `rnr_hid_test`.
- [ ] Unplug the USB cable while Idle. Expect: state **Disconnected**, message
      *"USB CONNECTION TO MOTION BOARD LOST"*. **RESET E-STOP** must be refused
      (*"Cannot reset: motion board is not connected"*).
- [ ] Plug back in, press **Connect USB**. Expect: E-STOP state, then reset works.

## Phase 2 - E-stop paths

- [ ] **ESC key** while Idle -> E-STOP. Also while typing in the MDI field (focus in a text box).
- [ ] UI **EMERGENCY STOP** button -> E-STOP.
- [ ] If an E-stop input pin is configured: press the physical E-stop -> E-STOP with
      *"E-STOP INPUT PIN TRIGGERED"*. With the button still pressed, **RESET E-STOP** must be refused
      (*"E-Stop input is still active"*). Release -> reset works.
- [ ] Same test with **Limit Override ON**: the E-stop input must still trigger (this was the bypass bug).
- [ ] **[ASSUMPTION] board fault flag 0x20 = hardware E-stop.** If the board has its own E-stop
      terminal, trigger it -> expect *"HARDWARE E-STOP REPORTED BY MOTION BOARD"* and reset refused
      while active. (If nothing happens, run `rnr_hid_test.exe` while holding it and note `Fault=0x..`.)
- [ ] Remote server (if enabled): `POST /api/estop` from the dashboard button -> E-STOP.
      Opening `http://<pc>:<port>/api/estop` in a browser (GET) must **not** E-stop (405).

## Phase 3 - Limit switches

For each configured limit input (press the switch by hand):

- [ ] Idle: press switch -> E-STOP with *"END-STOP HIT: X+ Limit (INn)"* (axis/side correct).
- [ ] While held: **RESET E-STOP** refused (*"... enable Limit Override to jog off"*).
- [ ] Turn on **Limit Override** -> reset works; jog works; release switch; turn override off.
- [ ] Restart the app with override left ON: it must come back **OFF** (no longer persisted).
- [ ] **[ASSUMPTION] board fault flag 0x10 = hardware limit.** Note whether pressing a limit also
      produces *"board hardware limit fault"* (fine either way, just record it).

## Phase 4 - Position feedback (drivers still off)

**[ASSUMPTION] `live_steps` in the status report = board step counters in the same units and sign as
`SetAxisPositions`.** The controller compares them with its own position whenever the board is idle.
It only trusts them after the first exact match. After that, any difference is "corrected" with the
message *"Position corrected from motion board feedback (x.xx mm)"*.

- [ ] After reset, jog X +10 mm (step mode), wait 1 s. Expect **no** "Position corrected" message.
- [ ] Repeat for Y, Z, A and both directions, and a diagonal MDI move `G91 G0 X5 Y5` / `G90`.
- [ ] Close the app, run `rnr_hid_test.exe`: the printed `Steps X=..` must equal
      DRO machine position x steps/mm from the last session (sign included).
      - If the sign is inverted or the scale differs, the correction logic would move the DRO
        wrongly: **stop and report** (the fix is in `processBoardReportLocked`).
- [ ] Change steps/mm for X in settings (Idle), apply, jog 10 mm, check no correction message, then
      restore the original value.

## Phase 5 - Streaming, flow control, feed hold, stop

**[ASSUMPTION] up to 3 slices (75 ms) may be sent ahead of the acknowledgement.**
Faults to watch for: *"MOTION BOARD STOPPED ACKNOWLEDGING MOTION DATA"* (acks lag > 1.5 s) and
*"USB WRITE FAILED WHILE STREAMING MOTION"*.

- [ ] Load a long air-cut program (several minutes, arcs + short segments, Z above stock), start it.
      Expect: runs to the end, no ack / write faults, progress highlight follows the program.
- [ ] During the run press **FEED HOLD**: DRO keeps moving briefly (deceleration) then stops.
      Press Cycle Start: resumes from where it stopped, no jump of the DRO.
- [ ] During the run press **STOP / REWIND**: decelerates, then Idle; no "Position corrected"
      message after it stops.
- [ ] Change the feed override slider during the run (50% -> 150% -> 100%): speed change within
      ~0.5 s, DRO never jumps.
- [ ] Program with `M0` in the middle: pauses with *"Program stop (M0/M1)"*, Cycle Start continues.
- [ ] The same with the spindle on (no tool), on every board type, with and without `M5` before `M0`: the spindle really stops at
      `M0`, and starts again only when the program needs it.
- [ ] **[ASSUMPTION] behaviour after `CancelSequence`.** Press **EMERGENCY STOP** mid-move, reset.
      Expect either no correction message, or one correction; DRO must then match `rnr_hid_test`
      steps. Note which happened. (If feedback was never validated in Phase 4, the axes are marked
      not homed with *"position uncertain, re-home the machine"* - that is intended.)

## Phase 6 - Homing & probing inputs (drivers still off, switches pressed by hand)

Tip: temporarily set `homing_max_travel_mm = 50` under `[Axis_0]` .. `[Axis_2]` in the settings
file so a failed search ends quickly (restore afterwards).

- [ ] **End Stop Check** (*Limits & Homing*), before the first homing: HOME ALL and the H buttons are greyed out. Start the
      check, press a wrong switch first (it names the input that reacted), then each switch as asked. Disconnect one
      normally closed switch: it stays *"reads as pressed"*. After the last switch homing is unlocked, also after a
      restart. Change one home pin: homing is locked again.
- [ ] GRBL-family board with hard limits on (`$21=1`): the same check; the first press raises alarm 1, the check goes on.
- [ ] **HOME** X: while "seeking", press the X home switch by hand -> pull-off move, axis shows
      homed, machine X = +pulloff (homing toward -).
- [ ] Home X again without pressing anything -> *"Homing X failed: home switch not found within 50 mm"*.
- [ ] Hold the home switch pressed, start homing -> it backs off first; release the switch ->
      continues with the seek.
- [ ] Axis without a home input configured -> *"Homing is locked: no home switch input is configured for X"*.
- [ ] *Square the gantry when homing* on, home pins set for the axis and for A. Home the axis and press the switches by
      hand in the order below (drivers still off, watch the messages; Max Correction 5 mm at 1.5 mm/s gives about 3 s for
      the second switch):
  - [ ] Axis switch (press, release when it backs off, press again and hold), then the A switch: pull-off, axis homed,
        *Limits & Homing* shows that the A motor moved further.
  - [ ] The same with the A switch first: the axis motor moved further.
  - [ ] Second switch never pressed: *"Squaring X failed: ..."*, axis not homed.
- [ ] **PROBE Z**: during the probe move touch the probe/plate input -> stops, retracts, Z offset set.
- [ ] **PROBE Z**, *on top of workpiece*, with a quick, light touch of the clip on the tool: the axis stops, lifts and touches
      again, and Z does not count on. If the message *"the motion board stopped, but the probe input was not seen"*
      appears instead, note it: then `latched_steps` does not hold the trip position.
- [ ] With motors: after **Floating-Head Z Touch-Off** and after each point of **SURFACE** probing the head really lifts, and the
      Z readout stands still as soon as the head does. Mark the spindle position or use a dial gauge: go to Z0 afterwards.
- [ ] With motors: after homing, the axis really moves off the switch by the pull-off distance.
- [ ] Outside corner (all four, first in the air with the clip as the contact): around the corner, Z stays, X0 Y0 at the corner.
- [ ] Laser on the RNR board, beam off at the source: OUT3 comes on for the pre-flow time before OUT1, and stays on for the
      post-flow time after it: between cuts, at the end of a program, at `M0` and after **STOP**.
- [ ] The same with a long way between two cuts: when the air goes off on the way, the axes run on evenly (the output command is
      sent during the move) and the relay switches once, without a flicker.
- [ ] Laser on a GRBL-family board, beam off at the source: the coolant output stays on for the post-flow time after the last cut
      of a program, and between two cuts that are close to each other.
- [ ] Laser, beam off at the source, every board type: **Set Next Line** on a cut in the middle, **CYCLE START**: OUT1 (or the spindle
      output) comes on only when the head has reached the start of that cut. The same after a feed hold in a cut and after `M0`.
- [ ] Mill spindle on the RNR board with a ramp-down time (no tool), `M0` without `M5`: the speed falls evenly after the last move, then
      OUT1 goes off. After Cycle Start the axes wait for the ramp-up time.
- [ ] BreakoutCut with a floating head: enter the measured **Floating Head Switch Offset**, run **Floating-Head Z
      Touch-Off** (with motors, torch power off), then `G0 Z5`: the gap under the tip is 5 mm.
- [ ] BreakoutCut, **Touch off before each pierce**, plasma source switched off: run a program with several holes. At each one
      the head touches off, goes up to the pierce height (measure the gap at the first and the last hole) and only then
      OUT1 goes on. The machine Z of the last contact agrees with the first on a flat sheet.
- [ ] The same with the sensor unplugged: the head stops at most *Search Below Sheet* too low, the job pauses, OUT1 stays off.
- [ ] Feed hold in a cut: OUT1 goes off at once and stays off, the axes slow down without a jerk.
- [ ] Probe without touching -> *"Probing failed: no probe contact ..."*.
- [ ] Hold the probe input active, start probing -> refused (*"probe is already in contact"*).
- [ ] **[ASSUMPTION] `latched_steps` = position at probe trigger.** Compare the Z offset from two
      probes at different feeds; they should agree within ~0.02 mm at the same physical trigger.
- [ ] Program containing `G53 Z0` or `G28 G91 Z0` with Z not homed -> Cycle Start refused
      (*"... not homed. Home the machine first."*).

## Phase 7 - Outputs, spindle, VFD

- [ ] In E-STOP, try spindle / air assist / red pointer buttons: outputs must stay OFF.
- [ ] Mill: MDI `M3 S12000` -> OUT1 on; `M4` -> OUT1 + OUT2 (direction); `M5` -> off.
- [ ] Huanyang VFD (if used), spindle load disconnected or spindle free to turn:
  - [ ] VFD powered off but RS485 adapter plugged: Cycle Start must be refused
        (*"Huanyang VFD is not responding"*).
  - [ ] Run M3 -> spindle starts; M5 -> stops; M4 -> runs in reverse.
  - [ ] Pull the RS485 cable while running -> comm-loss alarm -> E-STOP. Reconnect, clear VFD alarm,
        then reset.
- [ ] Laser (BreakoutCut): test pulse refused while door open / chiller no-flow inputs are inactive;
      opening the lid during a laser job pauses it and switches the beam off immediately.

## Phase 8 - With motors (low speed, hand on the hardwired E-stop)

Set all axis max velocities to ~25 % and accelerations to ~50 % for this phase.

- [ ] Jog each axis (continuous + step); releasing the key/button stops smoothly. Alt-Tab away while
      jogging: the axis must stop within ~0.5 s (jog dead-man).
- [ ] **Steps/mm Calibration** (*Motors*) on X with 100 mm: the measured move ends exactly 100 mm further on the readout,
      STOP stops it, and after saving, TEST AGAIN gives the distance on the ruler. With a slaved A, both motors move.
      Save a wrong value on purpose and UNDO it. The axis is no longer homed after saving.
- [ ] Hold a jog key and press, then release Shift: the axis speeds up to its maximum and slows down again
      without stopping; releasing the jog key with Shift still held stops it at once. Alt-Tab with both keys held.
- [ ] MDI: Enter, type a move, Enter: it runs, and an arrow key jogs afterwards without a click. Enter, then Up / Down:
      the commands come back and no axis moves. Holding Enter down sends the command only once.
- [ ] Dual-Motor Gantry: jog the master axis (hold and step), zero it and home it; both motors move together, no
      "Position corrected" message, and the A row is hidden.
- [ ] Gantry squaring with motors, slow homing speed, hand on the E-stop. First check that each home pin belongs to the
      switch at *that* motor (press them by hand): swapped, squaring skews the gantry up to Max Correction. Then home
      three times and measure the squareness; the correction shown must be nearly 0 from the second time on.
- [ ] With soft limits enabled and the machine homed: continuous jog toward a limit decelerates and
      stops at the limit (no E-stop); a program exceeding the limits is refused at Cycle Start.
- [ ] Real homing on switches (all axes).
- [ ] Air-cut a real job; feed hold / resume / stop mid-job; listen for stutter (it would point at
      the 3-slice flow control or Windows timer jitter).
- [ ] Mark a reference point, run a long program, return with `G53` / go-to-zero: position error
      should be at the step resolution (no lost steps).
- [ ] Restore normal speeds/accelerations, repeat one job.

---

## Results

| Phase | Assumption / area | Result | Notes |
|-------|-------------------|--------|-------|
| 1 | Report rate >= 2 Hz, continuous when idle | | Hz: |
| 2 | Fault flag 0x20 = HW E-stop | | |
| 3 | Fault flag 0x10 = HW limit | | |
| 4 | `live_steps` units & sign | | |
| 5 | 3 slices in flight OK | | |
| 5 | State after `CancelSequence` | | |
| 6 | `latched_steps` = probe trigger | | |
| 7 | VFD retry / comm loss | | |
| 8 | Motion quality with motors | | |

---

## GRBL-family boards (GRBL 1.1, grblHAL, FluidNC)

Run once per flavour that is available. Facts the code assumes but could not be confirmed without hardware are listed
in [GRBL_FAMILY_PLAN.md](architecture/GRBL_FAMILY_PLAN.md) section 18; note the results in the table at the end.

**Connect (drivers off)**
- [ ] Select the board, choose the port, **Connect**: *Firmware: ...* shows the right flavour and version.
- [ ] Unplug the USB cable while idle: the app reports the lost connection within 3 s; plug in, **Connect** again.
- [ ] An ESP32 (FluidNC) board connects with *Reset the board when connecting (DTR)* off and does not restart.
- [ ] Board Console: `$$`, `$#`, `$G` answer; status reports appear with *Show status reports*.
- [ ] **Save board report** on each board right after the first connection and keep the file: it answers most of
  the open questions in GRBL_FAMILY_PLAN.md section 18 (`$I` vs `$I+`, buffer sizes, option letters, code texts).
- [ ] grblHAL / FluidNC: trigger an alarm above 9 (E-stop on grblHAL): the message is the board's own text.
- [ ] Board Settings: values match `$$`; change `$110` and back; a refused value shows its reason.

**E-stop and alarms**
- [ ] EMERGENCY STOP while idle: the board resets, the app is in E-stop; RESET E-STOP returns to Idle.
- [ ] Trip a limit switch by hand (hard limits on): the app shows the alarm text and marks the axes not homed.
- [ ] After that limit alarm wait 5 s: the app stays connected. Release the switch, RESET E-STOP: a jog works again.
- [ ] grblHAL with an E-stop input: pressing it puts the app in E-stop; reset refused while held; after the release
  RESET E-STOP enables the machine. Connecting with the E-stop pressed asks to release it, then connects.
- [ ] **Stop** during HOME ALL (low `$25`, hand on the hardwired E-stop): the axis stops at once, the axes show not homed,
  RESET E-STOP and HOME ALL work afterwards. The same with EMERGENCY STOP.
- [ ] Homing that does not find its switch: the message names the reason and stays on screen.

**Motion (low speed, hand on the hardwired E-stop)**
- [ ] Step jog 1 mm and 0.1 mm on every axis; the DRO matches the movement.
- [ ] Continuous jog at 10 %, 50 % and 100 %: smooth, and stops within a few mm on release.
- [ ] Pull the USB cable while jogging: the machine stops by itself within the lead distance (0.2 s of travel
  plus braking: about 10 mm at 3000 mm/min).
- [ ] HOME ALL: the board homes; axes show homed; machine position 0 at the switches (or as the board defines it).
- [ ] MDI `G0 X10 Y10` with a work offset set: the tool goes to the work position, not the board's G54.
- [ ] Probe a plate (G38.3): contact position correct; probe miss reports "no contact" without an alarm.
- [ ] Run a demo program with arcs, a tool change and M30: arcs smooth, M6 stops for the tool, outputs off at the end.
- [ ] Feed hold mid-job, resume; Stop mid-job: the position is kept (no homing needed).
- [ ] Feed override 50 % / 150 %, rapids 25 %: the board follows. Rapids still 25 % after Stop.
- [ ] Hold a jog key at 5 % for 20 s: the speed stays the same. Tap jog keys quickly for a while: no command hangs.
- [ ] Laser (BreakoutCut, `$32 = 1`): test pulse at low power; framing; a short engraving with `M4`; a
  line of short G1 moves with a different `S` each runs without stops or dark spots.
- [ ] 4th axis (grblHAL / FluidNC with A wired): the A row appears; jog A both ways at low speed (direction and
  distance match); **H** on A and HOME ALL home it; `G0 A90` in MDI turns 90; a short job with A moves.
- [ ] Program check after homing: a program beyond the travel shows the travel warning with the board's limits; one
  inside it does not (confirms the envelope rule for this board).
- [ ] grblHAL with the plasma plugin (BreakoutCut): *Torch Height Control* shows "THC on the board" and the mode;
  Arc OK and the arc voltage follow the torch; a cut with THC on runs and the highlighted line follows the torch;
  with the torch air off, the board pauses with "no Arc OK" and CYCLE START retries. Confirm the plugin's
  `[PLUGIN:...]` line and `|THC:` status field match what the app expects.

| Item | GRBL 1.1 | grblHAL | FluidNC | Notes |
|------|----------|---------|---------|-------|
| Connect / identify | OK, 1.1h.20190825 on an Arduino Nano (CH340), DTR on | OK, 1.1f.20261117 on an ESP32-S3 (CH343), DTR on and off | OK, 4.1.1 on an ESP32-S3 (CH343) | Bare board, 2026-12-22 |
| `G4P0` answered only after motion ends | Yes | Yes | | Idle follows about 60 ms later |
| Jog stop distance at 100 % | | 14.6 mm at 5000 mm/min, 500 mm/s² (from the reported position) | not measured | No motors attached |
| Homing and machine position | Missing switch (ALARM:9), Stop and E-stop while homing OK; no successful cycle yet | `$HZ` with a wire as the switch: OK, only Z homed | Missing switch (ALARM:9), Stop and E-stop while homing OK; no successful cycle yet | No real switches or motors |
| Probe contact position | Miss reported; contact at the start gives ALARM:4; no contact during a move yet | The contact stops the move and is reported (wire to GND) | Contact at the start is refused; probing not tested | Accuracy not measured |
| Laser test pulse at standstill | | | | |
| Board report saved | Content OK | | Content OK | |
| 4th axis (A) | n/a | DRO, jog and MDI OK | DRO, jog and MDI OK | No motors attached |
| Travel warning matches the real travel | | | | |
