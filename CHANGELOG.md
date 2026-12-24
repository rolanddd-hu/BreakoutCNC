# Changelog

All notable changes to BreakoutCNC are listed here. The version number is set once, in `project(VERSION ...)` in
[CMakeLists.txt](CMakeLists.txt); the window titles and the `.exe` file properties pick it up from there.

## 0.5.1

### After updating
- **Make the first run without a workpiece.** Tool changes, Stop, Feed Hold and probing work differently now. All of it was
  tested with the simulator and emulated boards, not yet on a real machine.
- **A program without `G54` ... `G59` now runs in the active work offset**, no longer always in G54. Check which one is active before
  **CYCLE START**.
- **With *Auto Toolchanger* on the RNR board**, the M6 script now runs at a tool change. If your changer needs only the **ATC Change
  Time**, switch **M6 script** off (*Scripts & Macros*).
- Your own scripts can now stop with an error where a refused command or an impossible value was ignored before (details under
  *Scripts*).

### Fixed
- **A tool change typed in the MDI field started the loaded program** (RNR board and simulator). After `T2 M6` in the MDI
  field, **Tool Ready** in the dialog of the M6 script, and without the script the button in the bar or **CYCLE START**, started
  the program, and from its second move instead of the line that was set. A typed tool change now only takes over the new
  tool: nothing starts, and the program stays on its line. **CYCLE START** is locked until the change is confirmed. Without a
  loaded program it can be confirmed too.
- A second tool change typed while a program waited at its own M6 took its place, and the program went on from its second move.
  It is now refused with a message.
- On GRBL, grblHAL and FluidNC boards a tool change typed in the MDI field did nothing, without a message. It now works as on
  the RNR board: spindle off, retract, the M6 script or the button in the bar, and then the new tool is active.

#### Tool changes
- **M6 Mode was ignored for programs on GRBL, grblHAL and FluidNC boards**: they stopped at every M6 also with *Ignore M6* and
  *Auto Toolchanger*. They now follow the setting.
- *Auto Toolchanger* on the RNR board runs the M6 script. It only waited for the **ATC Change Time**; that time now counts when
  the script is off.
- **A program could make its last move again after a tool change and ask for the same tool again** (RNR board). It happened when the
  spindle was already off at the M6 and the computer was busy at that moment. The M6 now waits until the board has finished.
- A program without an M6 leaves the number of the tool in the spindle as it is (it became T1).
- After an ignored M6, a start in the middle of the program waits for the spindle to reach its speed.
- With a tool change as the last thing in a program, confirming the tool ran the program again, and again. It now ends there.
- **STOP JOG**, a cancelled height map or **ABORT SCRIPT** during a tool change stopped the tool change and the program with it
  (RNR board and simulator). The tool change now goes on waiting.

#### Starting a program
- **An axis a program does not name stays where it is.** A program that began with `G0 X8 Y9` took Z to work zero as well. A first
  move to `X0 Y0` was left out, and the first plunge then went across the workpiece. `G91` counted from zero instead of from the
  tool. The same after a change of the work offset (`G54` ... `G59`).
- Drilling cycles with `G98` go back to the height the tool really had, also after `G53`, `G28` or a new Z zero, and go up to R
  before they move across.
- A program without `G54` ... `G59` runs in the active work offset and leaves it active. The position shown on GRBL-family boards
  follows the work offset and the tool length of the program.
- The A axis is not scaled in inch programs: it is in degrees.
- After a tool change, **Run From Line** or a restart, the first G0 came down at a slant. It now goes across first, then down.
- New warnings: when a program counts from where the tool stands, and when it does not say where an arc starts.

#### Feed Hold, Stop and restart
- **Stop during a program, a jog or a probe move made the position wrong** by up to 1 mm on the RNR board. The axes now slow down and
  the position stays right.
- Stop during homing left the limit switches that share an input with a home switch switched off (RNR board).
- Feed Hold and Stop went through corners and short cuts at rapid speed while slowing down. A hold that ended just before a
  corner cut the corner off.
- `M0` or `M1` as the last thing in a program, a feed override change during `M0`, and a second Feed Hold while the spindle spins
  up now work.
- GRBL-family boards: a Feed Hold in the moment a program ended or reached a tool change hung. The start button of the machine
  after a Feed Hold from the application sent no more lines.

#### Probing and height map
- **The probing routines set the zero from the measured contact**, not from where the probe came to rest.
- In holes and slots much narrower than entered, the probe no longer runs into the opposite wall. Beside bars and round parts it
  goes down carefully and stops at a contact. A part wider than the size in the probe settings is reported.
- **Tool Touch** used a fixed plate of 15 mm. It now uses the plate and the speeds of the probe settings.
- **Sheet Touch** (BreakoutCut) lit the torch at the end and counted with a fixed head travel of 3.2 mm. The torch stays off, and
  work zero is the surface of the sheet, with the travel of the probe settings.
- The height map moves across at the present height first and then down. It went down at a slant, through clamps in the way.
- A tilted workpiece came out bent at the edges of the height map.
- A height map that cannot be used, because the machine moves, says so. It did nothing.
- Homing in the simulator failed when an axis stood far from its switch.

#### Scripts
- `cnc.set_spindle(0)` and the like switched the output **on**. 0 now means off. Text, impossible numbers, and inputs, outputs and
  tools that do not exist are errors (tool 65537 was tool 1).
- `cnc.zero_axis`, `cnc.zero_all` and `cnc.set_work_pos` report an error when they are refused, for example while the machine moves.
- `cnc.wait_idle` ends with an error when the connection is lost. `cnc.is_moving` includes the pierce delay.
- New: `cnc.machine_type()`, and `floating_head_travel` in `cnc.get_probe_config()`.
- The macro buttons of a new BreakoutCut installation are **Sheet Touch**, **Park** and **Laser Offset**. Those of BreakoutMill no
  longer include **Laser Offset**. That script asks before it moves and does not run on a mill, the spindle warm-up runs only on a mill.

#### Display
- In a small window the three columns did not fit and half of the settings could not be reached. The toolpath, program and settings
  columns now scroll sideways, the position and **EMERGENCY STOP** stay in view. The buttons over the toolpath and above the
  program take more rows instead of being cut off, and the value boxes no longer lie on top of each other.
- Inputs of GRBL-family boards that do not fit in the bottom strip are behind a button such as **+2**. They lay under *Diagnostics*.
- The hint for drawing the probing area lay over the zoom box.
- The message that **CYCLE START** is blocked could fill the program panel with an empty red area.
- The text of the tool change bar was cut off in a narrow program panel, and **Resume M6** lay over the text of the tool change
  settings.
- Long lines in the log of **Scripts & Macros** wrap. The end of an error message, with the reason, was out of view.
- A macro button is wide enough for its name, and a running script shows its file name instead of the whole path.
- *Tool Change* says when the **ATC Change Time** is not used because the M6 script is on.

#### Damaged files and typing mistakes
- A number that cannot be, such as a lost decimal point, could fill the memory or freeze the application: a drilling cycle with
  millions of pecks in a program, or `G1 X100000 F1` in the MDI field. Such lines are now refused with a message, as are typed moves
  that would take more than 4 hours.
- A work offset of more than 1,000,000 mm is refused in the offset dialog, with `G10`, `G92` and in scripts. After a restart it was a
  different one.
- Impossible numbers in a damaged settings file or Mach3 profile are left out. They could reach the motion code, and a damaged window
  size kept the application from starting.
- A file name with damaged characters in the settings closed the application.

## 0.5

### After updating
- **Run the End Stop Check once** (*Limits & Homing*). Homing is locked until then.
- **With a floating head** (BreakoutCut), measure the travel of the head until its switch trips and enter it as **Floating Head
  Switch Offset** (*Initial Height Sensing*). It is 0 by default, and the torch then cuts too low by that travel.

### Added
- **User manual in the application** (**F1**, or the **?** button in the title bar): searchable, with a tree of pages and
  labelled screenshots. Point at a label to light up its part of the picture. Its 95 pages cover both applications: first
  steps, every panel, every settings section, G-codes, scripts, plasma, laser, the Mach3 import and a list of problems and
  solutions. While the manual has the keyboard, the jog keys do not move the machine; Esc is still the E-stop while the
  machine moves.
- **Board selector** (*Connection* > **Board**): besides the RNR Eco Motion 2.0, BreakoutMill and BreakoutCut drive
  **GRBL 1.1**, **grblHAL** and **FluidNC** boards over USB serial or the network (telnet port). The app identifies
  the firmware when connecting and says so when a different flavour answers.
- On these boards the app converts Mach3-style programs into G-code the firmware accepts: arcs are sent as G2 / G3,
  drilling cycles, G68 rotation, tool lengths and G53 moves as plain moves, and tool changes (M6), program stops
  (M0 / M1) and Huanyang VFD spindle changes stop the board and are handled by the app. Work offsets stay in the app.
- Jogging (continuous and step), homing (the board's own cycle), probing (G38.3), MDI, feed hold, resume, stop,
  E-stop, feed / rapid / spindle overrides, spindle and coolant, laser jobs (`M4`), framing and the laser test pulse
  work on these boards. All probing routines, tool measuring and surface maps run on them as on the RNR board.
- **Board Settings**: the firmware's settings with descriptions (GRBL 1.1 `$$`, the grblHAL settings it describes
  itself, FluidNC's configuration), with write, backup and restore.
- **Board Console**: the data exchanged with the board, and a command line.
- **Plasma THC on grblHAL**: a grblHAL board with the plasma plugin runs torch height control itself. BreakoutCut
  detects the plugin, allows plasma jobs with THC on that board, shows its Arc OK, torch, THC and anti-dive state and
  the arc voltage under *Torch Height Control*, and lists the plugin's settings (`$350`-`$369`) in a *Plasma* group
  of *Board Settings*. When the torch does not start, the board pauses the job and the app says why.
- **4th axis (A)** on grblHAL and FluidNC boards that have one: DRO, jogging, homing, MDI and jobs. BreakoutMill shows A
  only when the board reports four axes; a program that moves A cannot start on a 3-axis board. A Dual-Motor Gantry
  setting from the RNR board does not apply to these boards (they gang motors in their firmware).
- **Save board report** (*Board Console*): asks the board for its build info, settings, offsets and modes (`$I`,
  `$$`, `$#`, `$G` and the like; nothing is changed) and saves them with the recent exchange to a text file next to
  the application, to diagnose a new board.
- Alarm and error texts from the board itself on grblHAL (`$EA` / `$EE`) and FluidNC (`$A` / `$E`) for codes beyond
  GRBL 1.1's, read when connecting.
- Program check on GRBL-family boards: moves beyond the board's travel (`$130`-`$133` and the homing direction, homed
  axes only), feeds above the board's maximum rates (`$110`-`$113`) and custom outputs the board does not have are
  warned about.
- Lua: `cnc.board()` returns the selected board and what it can do.
- Remote monitoring: an optional **access code** (the page asks for it once per browser session) and a **Listen on**
  choice (all networks, one network address, or this PC only).
- **Test mode without a board:** start BreakoutMill or BreakoutCut with `--fake-board` to drive a built-in GRBL 1.1,
  grblHAL and FluidNC emulator. Hardware access and the VFD link are off in this mode, and it uses its own settings
  file (`*_settings_fakeboard.ini`).
- Test mode (`--fake-board`): an **Emulated Board** window with the limit switches, E-stop, motor fault, door and probe
  inputs, the feed hold and cycle start buttons, and faults (failed homing, any alarm, a refused line, unread lines, no
  answers, a restart, a failed arc). The End Stop Check and homing can be tried in this mode too.
- Program check: warns when a mill or plasma program runs on a GRBL-family board in laser mode (`$32` = 1), which
  switches the spindle or torch off during rapids.
- Program check: warnings for G61 / G64 (no effect on these boards) and for THC programs on a board that cannot run
  THC.
- BreakoutCut laser: **S for 100% Power** (*Laser Power*), 1000 by default or 255 for CAM that writes `S0`-`S255`; the
  program check warns about S values above it.
- **Hooks** in *Scripts & Macros*: tick **M6 script** (BreakoutMill) and **Home script**. With the home script ticked,
  HOME ALL runs `home_all.lua`; the H buttons of single axes always use the built-in cycle. Lua: `cnc.home("Z")` and
  `cnc.home()` start the built-in homing cycle from a script.
- **Search settings**: a search field on top of the settings column. It shows only the sections with a matching setting
  (also by related words, such as *baud* or *steps*), and on GRBL-family boards the matching board settings (`$110`, *max
  rate*). Clearing it brings back every section, open or closed as before.
- **End Stop Check** (*Limits & Homing*): homing is locked until every home and limit switch was pressed by hand once, on
  request, and seen to work. A broken wire, a wrong polarity, swapped or missing switches are found before the machine
  moves. The result is saved; changing a pin or polarity locks homing again. It covers the HOME buttons, scripts and
  `$H` in the board console, on the RNR board and on GRBL-family boards. **After updating, run the check once before
  homing.** HOME ALL is refused before anything moves when an axis has no home switch.
- **Square the gantry when homing** (*Limits & Homing*, RNR board with a Dual-Motor Gantry, off by default): with a home
  switch for each motor, homing stops each side of the gantry at its own switch. One motor moves alone by at most **Max
  Correction**; when the second switch is not found within it, the motor goes back and homing stops with a message.
- **2D toolpath view**: a dashed horizontal and a vertical line through the tool position run from edge to edge of the view.
- **MDI from the keyboard**: Enter puts the cursor in the MDI field when no other field is in use; Enter again sends the
  command and leaves the field, so the machine can be jogged right away. A refused command stays there to be corrected.
- **MDI history**: Up / Down in the MDI field bring back the commands sent before.
- **Steps/mm Calibration** (*Motors*): a five-step wizard. Choose the axis, direction and distance; the axis takes up its
  play and makes a measured move; enter how far it really went, and the new Steps/mm is worked out and saved. It warns
  when the correction looks like wrong microstepping or mixed-up units, can test again, move back and undo. On
  GRBL-family boards it changes the board's own setting (`$100`-`$103`, or FluidNC's `steps_per_mm`).
- **Shift + jog key** jogs at the maximum speed of the axis (rapid), also pressed or released during a jog. Without Shift
  the keys use the **Jog Speed** setting as before; its tooltip shows the resulting speeds.
- A settings file that cannot be saved (read-only folder) is reported in the window instead of being lost silently.
- The window draws about 15 frames per second instead of 60 while nothing changes (machine at rest, no camera, no
  input for a second), and wakes at once on any input.
- BreakoutCut: **Touch off before each pierce** (*Initial Height Sensing*). With a floating head or ohmic sensing, a program finds
  the sheet again before every torch start, sets work Z 0 there and pierces at the program's height. Without contact the
  job pauses and the torch does not fire. Off by default; works with and without THC, on RNR and GRBL-family boards.

### Fixed
- **RNR board, Z readout after a probe contact:** after **Floating-Head Z Touch-Off** in BreakoutCut, and between the points of
  *SURFACE* probing in BreakoutMill, the head stood still while the Z readout went on counting. The board ends its motion at a
  contact and drops every move until a new one is announced to it, and the application did not do that for its own moves
  after a contact. The same moves were missing after the walls of the built-in hole center probing, after measuring a
  tool, and after homing on a switch (the pull-off, and the search after backing off a pressed switch).
- **RNR board, light touches:** a contact too short to show up in a status report stopped the board, but not the
  application: the readout ran on to the end of the search. Most likely on bare metal, with **PROBE ON TOP OF WORKPIECE**.
  The application now sees that the board has stopped and takes over its position. When the board stops without any sign of
  a contact, no zero is set and a message says so.
- **RNR board, probing on a busy computer:** when Windows held the application up for about 0.1 s just before a probe move
  started, the move began from an outdated position report. The machine position, and with it the measured point, could be off
  by the way the head covers in that time (up to about 0.5 mm in the tests).
- RNR board: a probe move that touched nothing left the probe armed, and a contact at the very end of the search was missed.
- **Outside corners** (*Probing*): the routine now drives around the corner. Before, it searched for the second edge from the
  same side of the workpiece and could not find it. Start beside the workpiece, at most **XY Clearance** from the corner.
- **Center of a bar or round part from outside** (*Probing*): the routine stopped with a script error after the first touch.
- BreakoutCut laser: **Zero Work Coordinates to Red Dot** sets X0 Y0 where the red dot is. Before, it only moved the present
  zero by the offset, again at every click.
- BreakoutCut laser: **Air Pre-Flow Delay** works. With auto air assist a program switches the air on and waits this long before
  the laser fires, unless the air is still on. Before, the setting was saved but not used.
- **GRBL-family boards, laser: Air Post-Flow Delay** works. With auto air assist the air stays on at least this long after a cut,
  while the machine already moves on; only at the end of a program and at `M0` the rest of the time is waited for. On short
  ways the air stays on for the next cut. Before, it went off together with the beam. After a program without `M30` the
  air of auto air assist goes off as well.
- **RNR board, laser: Air Post-Flow Delay** works. The air stays on for this time after the beam: on the way to the next cut, at the
  end of a program, at `M0` and after **STOP**. Before, it went off together with the beam, came on again at `M0` and
  stayed on there, and stayed on after Stop and after a program without `M30`.
- **RNR board, `M0` / `M1` without `M5`:** spindle, torch and laser stay on until the last move is finished. Before, they went off up
  to 75 ms early, and a laser came on for a moment before the air when the program went on.
- **GRBL-family boards, program stop (`M0` / `M1`):** spindle, torch and laser are switched off at the stop. Before, the board
  kept them on, also with `M5` before `M0`, while the application showed them as off.
- Continuing after `M5` `M0`, or after a hold on the way between two cuts, no longer switches the spindle or laser on for a
  moment before the program does.
- **BreakoutCut laser, burn marks when starting in the middle:** with **Set Next Line** the beam came on where the head stood, for
  0.1 s and more, before it travelled to the line; on GRBL-family boards also when continuing after `M0`. It now
  comes on only at the place where the program has it on. A `G4` with the beam on is made at its own place as well.
- BreakoutCut: the gaps between the settings groups are even, the same as in BreakoutMill.
- *Tool Table* and the table of the Mach3 machine test were cut off at the right at 1920 x 1080: every button and column
  is visible now.
- Texts: the tooltip of the inside right wall in *Probing* named the wrong direction, and the button for the simulated lid
  in *Laser Interlocks* said the opposite of what it did.
- **Color themes:** switching between a dark and a light theme left the old background color in some windows until the
  next start.
- **GRBL-family boards, limit alarms:** after a hard or soft limit alarm, and after grblHAL's E-stop or motor fault input,
  the board only accepts a reset. **RESET E-STOP** now makes it; before, the machine stayed locked, and a GRBL 1.1 board
  was reported as disconnected. A grblHAL board switched on with its E-stop pressed connects once it is released.
- **GRBL-family boards, Stop while homing:** Stop now ends the homing cycle at once. Before, the axis kept moving: the
  boards ignore a feed hold while homing. The machine must be homed again afterwards.
- **GRBL-family boards, tiny arcs:** an arc shorter than about 0.001 mm could be cut as a full circle.
- **GRBL-family boards, laser:** changing the power between moves no longer stops the motion for a moment, which left
  marks.
- **GRBL-family boards, jogging:** on grblHAL, commands could hang after a jog was released; a slow continuous jog lost
  speed until it stood still.
- GRBL-family boards: Stop pressed right after Resume could reset the board while it was moving and lose the position.
  Cycle Start right after Stop is no longer refused.
- **grblHAL, homed axes:** the board forgets its homing at every reset, also after a normal Stop, without saying so. The app
  went on showing the axes as homed although the board no longer checked its travel limits. It now asks the board.
- **grblHAL, homing required:** a board set to need homing after switching on (`$22`), or with a limit switch held, refuses
  to be unlocked, and the app never left E-stop, so it could not be homed. RESET E-STOP now enables the machine for HOME ALL.
- **grblHAL, hanging stops:** with a very low acceleration a board can hang while it stops a jog or a feed hold, which
  blocked every further command. The app now notices it within a second and resets the board.
- GRBL-family boards: continuous jogs kept too little motion queued and ran slower than set, slow ones at about half the
  speed on a grblHAL board. A jog key held at the end of the travel no longer repeats jogs the board refuses.
- GRBL-family boards: RESET E-STOP with a limit switch still pressed now says so. The board stops only at the moment a
  switch is pressed: until it is released, the axis can also be moved further into it.
- GRBL-family boards: right after connecting, the board's own position showed for a moment instead of the saved one.
- GRBL-family boards: the rapid override is set again after Stop, and follows the board's own buttons.
- GRBL-family boards: the reason of a failed homing cycle stays on screen instead of "Connected to...".
- grblHAL: after homing a single axis it is shown as homed; input `T` is named *Optional stop*; boards built without the
  legacy real-time commands work.
- GRBL 1.1: lines are kept to the 79 characters the firmware accepts.
- **GRBL 1.1, Steps/mm:** after a change of `$100`-`$102` the next move had the wrong length (a 1 mm jog moved 4.3 mm),
  because the board went on calculating with its old position. The app now resets the board after such a change, and an
  axis with new Steps/mm has to be homed again.
- **GRBL-family boards, jobs that never ended:** when a single "ok" of the board got lost on the USB connection, the job stood
  still or never finished. The app now asks the board, sees that the lines were carried out and goes on; the Board Console
  notes it.
- GRBL-family boards: the reason why the board refused a setting disappeared after a moment. It stays now.
- GRBL 1.1: an Arduino that started slowly was reported as "The board restarted: position lost" right after connecting. The
  message that another firmware than the selected board has answered was overwritten at once; it stays now.
- **FluidNC, settings:** *Board Settings* and the Steps/mm wizard first showed FluidNC's `$` numbers, which the board does not
  let anyone change. The configuration is now read when connecting, and FluidNC 4's spelling of the axes is understood.
  The panel says that changes are lost at a restart unless they are in the configuration file.
- **FluidNC, locked when connecting:** a board already locked by a limit switch or its E-stop answered the unlock with "ok" but
  stayed locked, so RESET E-STOP had no effect on it. The app now resets the board first.
- FluidNC: the board's E-stop input is recognised and shown. The *End Stop Check* must be made again when the pin or
  polarity of a limit switch changes in the configuration. The program check knows the board's maximum rates.
- FluidNC: `$S` in the Board Console no longer empties the *Board Settings* list.
- **Dual-Motor Gantry (RNR):** the position of the slaved A motor was wrong. The motor made every step of its master axis,
  but continuous jogs did not count them in the A position, a different Steps/mm of A scaled it, and zeroing or homing
  the master left A as it was. A now always has the position, zero and homed state of its master axis, and it is no
  longer shown in the position readout and the work offsets. It cannot be zeroed or homed on its own.
- Dual-Motor Gantry: the first move of a program could be slowed down by an A distance that is not travelled. Soft limits
  set for A no longer apply while it is slaved. Continuous jogs keep within the maximum speed of both motors, as
  programs already did. With A following Z, torch height control moved only the Z motor, not the second one.
- Changing Steps/mm of a homed axis kept it marked as homed, although machine zero had moved: soft limits and G53 / G28
  moves were then off. The axis now has to be homed again (RNR board).
- **Jog keys:** a jog key that is held while a text field loses the keyboard, while an
  E-stop is reset, or after a single step (Ctrl) does nothing until it is pressed again.
- **Board Settings** (GRBL-family boards): long setting names ran under the value fields, and it was hard to see
  which value belonged to which name. Each group is now a card: a header with the number of settings, then one row per
  setting with its number in a column of its own, the name, and the value field with the unit inside it on the right,
  and the row under the mouse highlighted. A changed value that is not written yet shows
  in the warning colour. Long names wrap. A grblHAL board's "Probing" group no longer clashes with the app's own
  Probing section (Dear ImGui showed "2 visible items with conflicting ID", and opening one opened the other).
- Text that was cut off or covered: the E-stop message over the toolpath view ran under its RESET button (it now wraps
  beside it); the toolpath toolbar lost "Follow ..." and the Detail button in a narrow view (two rows when needed); the
  Elapsed box at the bottom of the view was cut off (it moves to a row above); the X Max / Y Max labels of the surface
  probing grid were cut off; "Active Low" next to long pin labels (THC, initial height sensing, laser interlocks,
  limits and homing) was cut off (it moves to the next line when it does not fit); the program line next to the
  cycle buttons shows its full text in a tooltip when the panel is too narrow.
- Laser settings: the Min Striking Duty and Max Duty tooltips showed "8-12 0.000000or" instead of "8-12% for".
- **Hole centre probing on GRBL-family boards** failed at the first move back to the start: the next probe started
  while the board still moved (refused), and once that was fixed it was planned from a position read during the move,
  so it stopped short of the far wall. It now waits for the board to finish and starts from where it stopped.
- **Cancelling surface probing on GRBL-family boards** left the board running its probe move; it now stops it.
- **G53 / G28 / G30 in a program**: the moves after a machine-coordinate move kept the height (and any other axis)
  the program reached at load time, in work coordinates. When a work offset or the tool length changed after loading
  (touching off Z, a new tool), an XY move after `G28 G91 Z0` moved Z away from the top as well. An axis a machine
  move left at a machine coordinate now stays there until the program names it again; a drilling cycle after it
  travels at that height and then goes to its R plane.
- **RNR Eco Motion 2.0** (found with a board on the bench):
  - After homing or a restored position, an E-stop could move the machine position (and every work offset) by the
    homing distance: the board's step counters do not follow a new machine zero, and the app adopted them.
  - An MDI move or jog started right after the previous one ended could be lost (the board was still running it);
    a move now ends when the board has run it.
  - Right after connecting, the board could be reported as lost although it worked.
  - A controlled stop could leave the board a few hundredths of a millimetre off.
- **Laser `S0` cut at full power** on the RNR board and kept the previous power on GRBL-family boards. `S0` is now 0 %
  (beam off).
- **Huanyang VFD:** the connection dropped about 3 seconds after connecting, and starting a program then ended in an
  E-stop (*"Huanyang VFD is not responding"*). The VFD's status replies were read with the wrong length and rejected,
  so the live speed, current, voltage and temperature never arrived either.
- **Huanyang VFD:** switching the VFD off in the settings (or closing the application) while the spindle ran could
  leave the spindle running. A stop command is now sent and acknowledged first.
- The shipped `home_all.lua` scripts called a Lua function that did not exist (`cnc.home`).
- Lua: an unknown axis name (`cnc.zero_axis("B")`, a `nil` variable) acted on X; it is now an error. A negative
  spindle speed is refused.
- Lua scripts can no longer catch the E-stop cancellation (`pcall`, `coroutine`) or remove it (`debug.sethook`), and
  every script starts from a fresh Lua state (globals left by one script no longer change the next one).
- Many small feed override steps added up to nothing on the RNR board; every change now reaches the planner.
- A probe cancelled or failed during a tool change wait returned to Idle instead of the tool change.
- A refused MDI line (soft limit, bad word) could still switch the work offset (G54..G59) or the tool length offset.
- A G2 / G3 line with only I / J (a modal full circle) was ignored.
- File names with characters outside the Windows code page (for example `ő` on a Western system, Cyrillic) could not
  be opened from the file dialog, the command line, by drag and drop or from Lua scripts, and showed garbled.
- Connecting to an unreachable network board froze the window for several seconds.
- A file without moves replaced the loaded program; it is now refused with a message, and a remote upload refused
  during a job says why.
- Esc pressed to close a dropdown while the machine was at rest triggered the E-stop (it still stops a moving
  machine, whatever has the focus).
- Program file names in the remote upload folder are no longer kept forever (cleaned at startup).
- COM ports above COM128 are listed, in numeric order.
- A settings backup that had become read-only was never updated again.
- Long explanations in the camera, probing, Mach3 import and VFD panels wrap instead of being cut off.
- Remote monitoring web server security:
  - Another web page opened on the shop network can no longer upload G-code or press the remote E-stop through the
    browser, and a web site cannot read the camera or the job state by pointing its own name at the PC (DNS
    rebinding). Actions need the dashboard's own header and origin, and the server only answers to the PC's address
    or name. The page cannot be shown inside another site.
  - An uploaded file named after a Windows device (`COM3.nc`, `CON`, `NUL`) is saved under a safe name instead of
    being written to that device.
  - Slow or idle connections can no longer block the server (and the remote E-stop): requests have a deadline,
    connections per device and camera viewers are limited, and a camera viewer that leaves frees its place even when
    no camera is selected. A request body is only read for an allowed upload, one upload at a time.
  - Changing the port or switching the server off and on can no longer hang or leak the port, and closing the app
    waits for an upload still being loaded instead of crashing. No other program can take over the server's port; a
    port already in use is shown in the panel.
- GRBL-family boards: coolant is switched with one M7 / M8 / M9 per line. GRBL refuses two words of that modal group
  in one line (error 21), which stopped jobs at their first coolant change and the manual Flood / Mist buttons.
- GRBL-family boards, BreakoutCut plasma: the torch is switched on with `M3 S<$30>` instead of a bare `M3`; with S0 a
  variable-spindle board (GRBL 1.1 on an Arduino) keeps its spindle output off, so the torch did not fire.
- GRBL-family boards: EMERGENCY STOP also resets the board while it is being identified after connecting; the app then
  identifies it again. A network connection that stalls is reported lost after 1 s instead of freezing the app (and
  the E-stop behind it). A line longer than the board accepts stops the job with a message before it is sent; a long
  line is first sent without its line number. FluidNC alarms 10 and above no longer clear the homed state when the
  position is kept (FluidNC numbers them differently from grblHAL).
- GRBL-family boards: during G2 / G3 arcs the highlighted line and the cut progress follow the torch around the arc.
  Before, a whole arc was marked as cut as soon as it started, and a full circle could be shown as active again after
  it was finished. A new job no longer briefly shows where the previous one ended.
- Test mode (`--fake-board`): the emulated boards move along G2 / G3 arcs instead of straight to their end point.
  BreakoutMill's emulated grblHAL and FluidNC boards have an A axis; the plasma plugin is only on BreakoutCut's
  grblHAL board (BreakoutMill had it too).
- GRBL-family boards reporting in inches (`$13 = 1`): the A position is no longer scaled as if it were inches.
- BreakoutCut: Cycle Start in the middle of a program no longer asks "Spindle Not Running ... start it again with
  12000 RPM?". That BreakoutMill question switched the torch or the laser on before the job moved; Cut now starts
  the job and the program's own M3 / M4 switches the output on.
- The MDI row no longer makes the program panel scroll sideways when the panel is narrow (shorter labels, input sized
  to fit, status moved to the tooltip).
- In step jog mode the status box under the jog pad is no longer cut off: the key hint is hidden when there is no room
  (its text moves to the STOP JOG tooltip).
- BreakoutCut: **Floating-Head Z Touch-Off** uses the **Floating Head Switch Offset**. It was ignored, so work Z 0 was at the
  point where the switch trips, below the sheet surface, and the torch cut too low by the travel of the head. The offset
  is now a setting of its own, 0 by default: before, the field changed the plate thickness of **PROBE Z**. **With a
  floating head, measure the travel and enter it.**
- BreakoutCut: the **Floating-Head Z Touch-Off** button moves at **IHS Search Speed** (300 mm/min by default) instead of always
  400 mm/min.
- BreakoutCut: continuing after a feed hold between two cuts, or starting in the middle of a plasma program, fired the torch
  where it stood and travelled to the cut with it on. It now fires only at the point where the program has it on.
- RNR board: a feed hold with the torch or spindle on stopped the axes at once, switched the torch on again for a moment
  and only then made the slow-down. It now slows down along the path with the torch off.
- RNR board: each probe contact left the machine position off by the motion that was still buffered (up to a few tenths of
  a mm). The board's own step counters are now used.

### Changed
- Large programs need less memory: a parsed move takes 136 bytes instead of 192 (G53 / G28 / G30 end points are kept
  apart from the moves).
- Settings that the selected board keeps itself (motor tuning, switch inputs, homing speeds, pin assignment, THC,
  corner tolerance) are replaced by a short note pointing to *Board Settings*.
- The applications connect to the board after loading their settings, so the saved board is the one that is opened.
- The settings file has a `board = ...` key and one `[Board.<id>]` section per board. Files from 0.4 load unchanged and
  select the RNR board.
- The Huanyang VFD uses the new shared serial port code (same behaviour).
- The README and the user guide show the 0.5 user interface.

## 0.4

### Added
- Program panel: **Go to line** selects and shows a line by its line number or N number.
- The title bar shows **New version: x.y** when GitHub has a newer release. The apps check once at startup, and skip
  the label if there is no internet connection.
- G-code **G68 A\<x\> B\<y\> R\<degrees\> [I]** rotates the program about (A, B), as in Mach3, until **G69**. Before,
  G68 was an "Unsupported G-code" error.
- Program check: after loading, the program panel lists every problem with its line, in a list that scrolls, instead
  of the first three errors (warnings were hidden while there were errors). Click a message to show its line; problem
  lines also get a dot with the message as a tooltip. When there are only warnings, the × in the corner of the card
  clears them until the program is loaded again.
- The checks Cycle Start makes (soft limits with the current work offset, homing for G53 / G28, tool lengths in tool
  table mode) now show right after loading and update when you home, set a work zero or measure a tool. Cycle Start
  used to report only the first problem.
- New warnings: a feed above what the motor settings allow (the move runs slower), a spindle speed outside the VFD's
  range, a cut below work Z0 while the spindle is off (BreakoutMill), A moves while A follows another axis, and an
  M3 / M4 with no M5, M2 or M30 after it.
- Diagnostics report (Windows): the window's position and size as Windows sees it, and the mouse position as each
  layer reports it, to help with display problems.

### Changed
- Jog pad joysticks: a held knob can now travel over its whole pad instead of only its small socket, so the jog speed
  is easier to set. The X/Y cross turns into a circle in 0.1 s while its knob is held (and back on release), and the
  knob reaches full speed at the circle's edge. The Z and A knobs move along the full length of their pads.

### Fixed
- M2 / M30 now switch the coolant off as well, as in Mach3. The spindle already stopped at the end of every program,
  but coolant switched on with M7 / M8 stayed on without an M9.
- Programs ran 3-4 s behind the app on the RNR board: the motors started that much after the toolpath view, kept
  moving after the app showed the end, and Feed Hold and the feed override acted that late. The board confirms motion
  as soon as it has stored it, so the app sent motion up to three times faster than it ran until the board's
  buffer was full. Motion is now sent in real time, never more than 75 ms ahead of the board, and programs are sent
  the way MDI moves are. Spindle, torch and coolant outputs are
  switched with their own command where the program changes them (the machine is stopped there), and the spindle
  output now comes on while the app waits for it to spin up.
- RNR board: motion was jerky after Reset E-Stop until any setting, such as the pulse rate, was changed. The reset
  put the board back on its default timing; the board configuration is now sent again after every reset.
- Windows: a maximized window had an empty 8 px band around it. It now fills the screen's work area exactly.
- Program panel: the scrollbar can be dragged on long programs. Its grab was so small that a press next to it paged
  through the program instead of dragging. It is larger now, and a press anywhere on the bar follows the mouse.
- Program panel: while a job runs, the listing no longer jumps back to the active line during a scrollbar drag.

## 0.3.1

### Fixed
- G15, G40 and G50 no longer switch on exact stop. In 0.3, a program with one of these codes (G40 is common in CAM
  program headers) stopped at the end of every move until the next G64, which made 3D programs jerky and much slower,
  and the *Corners & curves* settings had no effect on it.
- A USB write to the board may now take up to 250 ms instead of 50 ms before it counts as failed, so a short pause on
  the PC is less likely to stop a job with *USB WRITE FAILED WHILE STREAMING MOTION*. A software E-stop still only waits
  up to 50 ms behind a stalled write.

## 0.3

### Added
- More color themes, inspired by editor color schemes: Monokai, Mariana and Solarized Dark next to Dark, and Ayu Light
  and Solarized Light next to Light. The title bar has a sun button (light themes) and a moon button (dark themes);
  clicking the active one goes to the next theme of that group. Both choices are saved.
- G-code **G61** (full stop at the end of every move) and **G64** / **G64 P<tolerance>** (constant velocity, with its
  own corner tolerance for the moves that follow) now take effect. Before, they were accepted and ignored.
- *Limits & Homing* > **Corners & curves**: **Corner tolerance** (was fixed at 0.02 mm), **Limit speed on curves**
  and **Curve acceleration** (25-200% of the axis acceleration).
- *Connection* > **Step pulse rate** (25 / 50 / 100 kHz, like the RNR Mach3 plugin), shown while the board is
  connected. Before, the rate could only be changed in the settings file and
  was always 100 kHz unless a Mach3 profile set it.

### Changed
- BreakoutMill: curves made of many short moves are no longer run at full feed: the speed is limited to keep the
  sideways acceleration near the axis limits and the tool close to the path. Curvy programs take longer and are more
  accurate; untick **Limit speed on curves** for the previous behaviour. In BreakoutCut this setting is off by default.
- The A jog pad sits to the left of the X/Y pad (Z stays on the right), so the jog pad is symmetrical.
- Pulse rates are limited to 25, 50 and 100 kHz: other values in old settings or Mach3 profiles (such as 35 or 75 kHz)
  are rounded up to the next of these.

### Fixed
- G82: a P word now applies to all following holes of the cycle. Before, only holes with their own P dwelled.
- G73 and G83 without a Q word now give a warning. They still peck with the last Q (2 mm if there was none).
- The *Dual-Motor Gantry* setting left the text wrap width pushed when A followed another axis, which could make
  ImGui assert or wrap later text wrongly.

## 0.2

### Added
- Jogging the A axis when it is a rotary / independent axis (BreakoutMill): an A pad next to Z, and Home / End as
  A+ / A- like in Mach3 (Ctrl + Home / End for one step). A slaved to another axis has no jog controls and refuses
  A jogs.
- The A motor can now also follow Z (dual-motor Z axis), not only X or Y; a Mach3 profile with A slaved to Z is
  imported as such instead of leaving A independent.
- *Limits & Homing* > **Program start**: the automatic Z lift before a program's first rapid can be turned off, so the
  first G0 runs as written with all axes moving together, and it has its own **Safe Z** height (before, the M6 safe Z
  was used; existing settings keep that value). Run From Line lifts to the same height.

### Fixed
- A script cancel or E-stop that arrived in the moment a Lua script was starting (a macro, M6 or homing script) could
  be lost, so the script kept running. The cancel now always reaches the script.
- G-code written without spaces between words (`G0X1Y2`, `g1x10f500`) is read correctly. Before, `G0X1` was read as
  `G1` with no X word, so the move did not run.

### Project
- Unit tests no longer depend on fixed waits: the multi-axis jog, camera and script cancel tests wait for the actual
  state (and keep continuous jogs refreshed), so they pass on slow or busy CI runners.

## 0.1 - first public release (GPL-3.0-or-later)

First public release. Experimental: BreakoutMill has been tested against the RNR board on the bench, BreakoutCut's
plasma and laser features only in the simulator. Test carefully on your own machine before trusting it with real
work.

### Applications
- **BreakoutMill**: 4-axis mill / router controller (X, Y, Z, A with optional gantry slaving of A to X or Y).
- **BreakoutCut**: plasma and laser cutter controller, switched with PLASMA / LASER in the title bar.
- Built-in simulator: everything works without a board, including the demo programs (a two-tool mill job, a plasma
  gusset bracket and a laser-engraved coaster).

### Motion and machine control
- RNR Eco Motion 2.0 USB motion board support (host-planned 25 ms step slices, sent from a separate writer thread so
  slow USB acknowledgements never stall the UI), behind a board driver layer (`IBoardDriver`) prepared for other
  boards.
- G-code parser and look-ahead trajectory planner, feed hold / resume, feed and spindle overrides, MDI, set next line.
- Work offsets G54-G59, G92, G53, G28 / G30, tool table with tool length offsets (G43) and a per-machine tool length
  mode.
- Homing (optional "Require homing for G53 / G28 / G30" for machines without home switches), soft limits, limit and
  E-stop handling with a limit override for jogging off a switch.
- A software E-stop goes out immediately, ahead of any queued motion.
- Probing: Z touch-off, edge / corner / bore / boss / slot / web routines, and height-map surface probing that warps
  the toolpath to the measured surface.
- Huanyang VFD spindle control over RS-485 Modbus (Windows, Linux and macOS), with speed monitoring and reading the
  VFD's limits.
- Plasma: torch height control (THC) with arc OK, anti-dive and Z limits, initial height sensing, dry run.
- Laser: PWM power set only by the laser power logic, M4 dynamic (speed-proportional) power, framing with a low-power
  beam or red-dot pointer, test pulse, air assist and exhaust, and chiller / door / PSU interlocks on any input.
- Pin assignment ("Inputs & Outputs"): choose the function of each output OUT1-OUT4, use unused outputs and inputs as
  named custom I/O, test outputs while idle.

### Interface
- Position readout with work and machine coordinates, 3D jog pad with continuous and step modes, keyboard jogging
  (several axes at once; hold Ctrl, Cmd on macOS, for single steps in continuous mode) and Esc as E-stop.
- 2D / 3D toolpath view: completed, active and remaining moves, rapids, pierce points, follow tool, per-tool filter,
  adjustable drawing detail; stays smooth with programs of hundreds of thousands of segments.
- Large programs load in the background; open them with Load File, by dropping them onto the window or from the
  command line ("Open with"), with a check for programs made for the other machine type.
- Bottom strip with every output and input and its function; inputs can be clicked to simulate them.
- Dark and light theme (sun / moon button in the title bar), FULL and MINIMAL layouts, full screen.
- Mach3 profile import (motor tuning, homing, limits, slaving, spindle, RNR and Huanyang VFD plugin settings) with a
  5-stage machine test afterwards.
- Camera view with toolpath overlay and an optional MJPEG stream / remote monitoring page.
- Diagnostics report for bug reports (no file paths or serial numbers) and an F12 performance overlay
  (`BREAKOUTCNC_PERF_LOG=<file>` writes it to a file).

### Scripting
- Lua 5.4 (`cnc.*` API) for the M6 tool change, homing, probing, macro buttons (with their own colors, pinnable to
  the control panel) and custom M-codes; common Mach3 script calls are accepted. Built-in guide in the app.

### Platforms and project
- Windows 10 / 11 (x64), the main platform; Linux (x86_64) and macOS 11+ (universal) builds, not yet tried on real
  hardware.
- Settings are saved next to the applications with a backup copy; the apps find their files also when started from
  another folder.
- User guide with screenshots ([docs/USER_GUIDE.md](docs/USER_GUIDE.md)), hardware validation checklist, protocol and
  architecture notes.
- Release packages for all three platforms (`cmake --build build --config Release --target package`); the Windows zip
  runs without the Visual C++ Redistributable.
- GitHub Actions: build and unit tests on Windows, Linux and macOS for every push, startup smoke test on Linux, and a
  release workflow that publishes the packages when a version tag is pushed.
