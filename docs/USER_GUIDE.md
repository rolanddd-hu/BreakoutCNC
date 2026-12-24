# BreakoutCNC User Guide

This guide takes you from download to running a job: installing the apps, trying them in the simulator, setting up a
new machine (or importing it from Mach3), and day-to-day use of BreakoutMill and BreakoutCut.

> **Safety first.** BreakoutCNC is experimental software. Always have a **hardwired E-stop** that cuts power to the
> stepper drivers and the spindle / torch / laser; the software E-stop is only a second layer. Test every new setup
> with the drivers powered off first ([hardware validation checklist](HARDWARE_VALIDATION_CHECKLIST.md)), then at low
> speed with a hand on the E-stop, and run new jobs in the air before cutting material.

## Contents

1. [What you need](#1-what-you-need)
2. [Install and first start](#2-install-and-first-start)
3. [The main window](#3-the-main-window)
4. [Try it in the simulator](#4-try-it-in-the-simulator)
5. [Set up a new machine](#5-set-up-a-new-machine)
6. [Migrate from Mach3](#6-migrate-from-mach3)
7. [Run a job](#7-run-a-job)
8. [Probing](#8-probing)
9. [BreakoutCut: plasma and laser](#9-breakoutcut-plasma-and-laser)
10. [Scripts and macros](#10-scripts-and-macros)
11. [Remote monitoring](#11-remote-monitoring)
12. [Troubleshooting and getting help](#12-troubleshooting-and-getting-help)

---

## 1. What you need

- A **RNR Eco Motion 2.0** USB motion board (the red / blue STM32 "Mach3 USB" board, USB ID `A720:F803`). No other
  motion boards are supported yet. Without a board, everything runs in the built-in simulator.
- A PC with Windows 10 / 11 (main platform), Linux or macOS. OpenGL 3.3 graphics is required; any GPU from the
  last ten years, including integrated graphics, is enough.
- Optional: a Huanyang VFD on a USB RS-485 adapter, a touch plate / tool setter, a camera.

Pick the app for your machine:

| App | Machine |
|---|---|
| **BreakoutMill** | Mill / router with X, Y, Z and an optional A axis (rotary, or a second gantry motor) |
| **BreakoutCut** | Plasma cutter with torch height control, or laser cutter / engraver (switch with PLASMA / LASER in the title bar) |

## 2. Install and first start

Download the package for your system from the [Releases](https://github.com/rolanddd-hu/BreakoutCNC/releases) page
and unpack it into a folder you can write to (the settings are saved there):

- **Windows:** unzip and run `BreakoutMill.exe` or `BreakoutCut.exe`. Windows may show a SmartScreen warning because
  the apps are not signed: choose "More info" → "Run anyway".
- **Linux:** unpack and run `./BreakoutMill` or `./BreakoutCut`. To use the board without root, add the udev rule
  from the [README](../README.md#linux-untested); for the VFD, add yourself to the `dialout` group.
- **macOS:** unpack, then run `xattr -dr com.apple.quarantine <folder>` once (or right-click an app and choose Open).

On every start:

- The app looks for the board. If it finds one, it connects and configures it; otherwise it runs in the **simulator**.
- The machine starts in **E-stop**. Nothing moves until you press **RESET E-STOP**.
- The last loaded program is opened again (in the background, so the window appears immediately).
- The machine position is restored from the last session, but the axes count as **not homed**.

Settings are saved automatically, next to the app: `breakout_mill_settings.ini` / `breakout_cut_settings.ini`. To
move your setup to another PC, copy that file. A backup (`.ini.bak`) is kept and used if the file was damaged, for
example by a power cut while saving.

## 3. The main window

![BreakoutMill main window during a job](images/breakoutmill_job.png)

| Area | What it does |
|---|---|
| **Left: position readout and jog** | Work and machine position (MPos) for each axis, Zero / Home buttons, jog pad, cycle buttons |
| **Middle top: toolpath view** | 2D / 3D preview of the program; completed, active and remaining moves in different colors |
| **Middle bottom: program** | G-code listing, Load File, MDI (type single G-code commands), Lua scripts and macros |
| **Right: settings** | Collapsible sections for spindle, connection, tools, probing, work offsets, camera, inputs and outputs, limits and motors, with a search field on top |
| **Bottom strip** | Every output and input with its function (click inputs to simulate them in the simulator), Diagnostics |

When GitHub has a newer release, the title bar shows **New version: x.y** next to the app name. The app checks once at
startup; without an internet connection it shows nothing and works as usual. Nothing is downloaded or installed
automatically: get the new version from the [releases page](https://github.com/rolanddd-hu/BreakoutCNC/releases).

Title bar: **FULL / MINIMAL** switches to a simplified layout for running jobs; the icons on the right open the user
manual (**?**, also F1), choose the color theme (sun: light themes, moon: dark themes), toggle full
screen (also F11), minimize, maximize and close. Clicking the sun or moon switches to the last theme used in that group; clicking it again goes to the group's next theme. The active
group's icon is underlined and its tooltip names the current theme:

| Dark themes (moon) | Light themes (sun) |
|---|---|
| Dark, Monokai, Mariana, Solarized Dark | Light, Ayu Light, Solarized Light |

The app starts in the Dark theme (all screenshots in this guide use it); the choice is saved. Status colors (OK, warning,
alarm) are the same in every theme of a group, and the toolpath view stays dark in the light themes.

Keyboard:

| Key | Action |
|---|---|
| **Esc** | E-stop while the machine moves or a job is paused, whatever has keyboard focus. At rest, Esc first closes an open dropdown or leaves a text field |
| Arrow keys | Jog X / Y |
| Page Up / Page Down | Jog Z |
| **Shift** + a jog key | Jog at the maximum speed of the axis (rapid) instead of the *Jog Speed* setting |
| Home / End | Jog A+ / A- (BreakoutMill, when A is not slaved to another axis) |
| Ctrl (Cmd on macOS) + arrow / Page / Home / End key | One step of the *Step Increment* size, also in continuous mode |
| **Enter** | Puts the cursor in the MDI field, when no other field or dialog is in use. Enter again sends the command and leaves the field |
| Up / Down in the MDI field | Previous / next MDI command |
| F1 | Opens and closes the user manual in the application (not while a dialog is open). It describes every panel and setting with labelled screenshots and has a search field |
| F11 | Full screen |
| F12 | Performance overlay (frame times, USB timing) |

The jog keys do nothing while a text or number field or the user manual has the keyboard. A key that was already down when the field lost
it must be released and pressed again before it jogs.

**Searching the settings.** Type a few letters into **Search settings** on top of the settings column: only the sections
with a matching setting stay, also when the word is not in the title (`baud` finds *Connection*, `steps` finds *Motors*).
With several words, all of them must match. Up to three sections open by themselves; more stay a list of titles to click.
On GRBL-family boards the board's own settings are searched too, by name or number (`$110`), and only the ones found are
listed. **Clear** brings back every section as it was.

### Position readout and jog

![Position readout and jog panel](images/guide/dro_jog.png)

- Each axis shows the **work position** (large, relative to the active work offset), the **machine position** (MPos)
  and the current speed.
- **Zero X / Y / Z / A** sets the work zero of that axis at the current position (in the active work offset, G54 by
  default). **ZERO ALL** does all axes. The second motor of a gantry is zeroed with its axis.
- **H** homes one axis, **HOME ALL** homes Z, then Y, then X with the built-in homing cycle. With **Home script**
  ticked (Scripts & Macros, Hooks), HOME ALL runs `scripts/mill/home_all.lua` (BreakoutCut:
  `scripts/cut/home_all.lua`) instead; the H buttons always use the built-in cycle.
- **GO TO ZERO** moves to the work zero, **PROBE Z** opens the Z touch-off dialog.
- **Jog:** *Continuous Hold* moves while a button or key is held, *Step Increment* moves a fixed distance per press.
  **Jog Speed** sets the speed of continuous jogs in % of the maximum speed of each axis (*Motors*, or `$110`-`$113` on
  GRBL-family boards); it is saved. Hold **Shift** with a jog key to move at the maximum speed. Shift can be pressed or
  released during the jog: the axis speeds up or slows down with its normal acceleration and stops when the jog key is
  released. Several axes can be jogged at once from the keyboard. In continuous mode, hold
  **Ctrl** (**Cmd** on macOS) and each arrow / Page Up / Page Down press moves one step of the step increment size
  instead, like in Mach3.
- **A axis (rotary):** in BreakoutMill, when A is an independent axis (*Dual-Motor Gantry* set to *None*), an **A**
  pad appears to the left of the X/Y pad and **Home / End** jog A+ / A-. A moves in degrees: the step buttons give 0.01 / 0.1 / 1 /
  10 degrees (0.001 to 1 degree in inch mode). When A follows another axis it has no
  readout and no jog controls of its own: its position and zero are always those of that axis.
- **Limit Override** (only shown during a limit alarm) lets you jog off a triggered limit switch.
- **CYCLE START / EMERGENCY STOP** (or **RESET E-STOP** while in E-stop) at the bottom.

### Toolpath view

![Toolpath view](images/guide/toolpath_view.png)

- **Mouse:** wheel = zoom, left or middle drag = pan, right drag = rotate (3D view).
- **Fit View** fits the program, **View: 2D / 3D** switches the projection, **Reset View** returns to the default angle.
- In the 2D view, a dashed horizontal and a vertical line through the tool position run from edge to edge, to line the tool up
  with the program and the grid.
- **Rapids (G0)** and **Pierce Points** show or hide rapid moves and pierce / plunge points.
- **Follow Endmill / Torch / Laser** keeps the tool in the middle of the view.
- **Detail** sets the drawing tolerance (0.5–4 px). Lower values are more exact, higher values faster on slow PCs.
  It only changes the drawing, never the machine motion.
- **Tool** shows only the moves of one tool in multi-tool programs.
- Colors: green = cut, orange = active, blue = still to cut, dashed = rapid.

### Program panel

![Program panel with G-code listing and MDI](images/guide/program_panel.png)

- **Load File** opens a program. You can also **drop a file onto the window** or open it with the app ("Open with" /
  double-click once the file type is associated). Large files load in the background ("Loading …" is shown).
- When a file looks like it was made for a different machine type (for example a mill program in BreakoutCut), you
  are asked before it is loaded.
- **Program check:** right after loading, a card above the listing shows every problem of the program, with its line.
  The lines also get a dot at the right end of the row: hover it to read the message. Click a message to show its line.
  The list scrolls when there are more than four messages. There are three kinds:
  - **Errors** (red): codes the app does not support, broken arcs, feed moves without F. The program cannot run until
    the file is fixed.
  - **Cycle Start problems** (red): checks against your machine as it is now, the same ones Cycle Start makes: a move
    outside the soft limits with the current work offset, machine coordinates (G53 / G28) on an axis that is not homed,
    a tool without a length in tool table mode. They update by themselves: after homing, a new work zero or measuring
    the tool, the message goes away.
  - **Warnings** (yellow): the program runs, but not exactly as written, for example a feed above what the motors are
    set to (the move runs slower), a spindle speed outside the VFD's range, a cut below Z0 while the spindle is off, A moves
    while A follows another axis, or an M3 / M4 that no M5, M2 or M30 switches off later.

  When there are only warnings, the **×** in the top-right corner of the card clears them (the card and the dots go
  away) until the program is loaded again. Errors and Cycle Start problems cannot be cleared.
- **Edit File** opens it in your text editor. When the file changes on disk, it is reloaded automatically (not while
  cutting).
- **Set Next Line**: select a line (double-click) to start or resume from there.
- **Go to line**: type a line number or N number and press Enter to select that line and show it. `N64000` looks for
  that N number; a plain `64000` looks for it as an N number first, then as a line number in the file. It does not
  change the next line: press **Set Next Line** for that. Not available while a job is running.
- **MDI G-Code**: type a command (for example `G0 X0 Y0` or `G91 G1 Z-1 F100`) and press **Send MDI**. The
  [G-code reference](GCODE_REFERENCE.md) lists the supported codes. Without the mouse: **Enter**, type the command,
  **Enter**. The field is then left, so the jog keys work right away; a refused command stays in the field to be
  corrected, and Enter in an empty field just leaves it. **Up** / **Down** in the field bring back the
  commands sent since the application was started.
- **STOP / REWIND** stops the job and stays on the line it reached; pressed again it goes back to line 1. **FEED HOLD**
  pauses with a controlled stop.

## 4. Try it in the simulator

Without a board (or with **Simulator Mode** ticked in *Connection*), everything works except
real motion. A demo program is loaded the first time.

1. Press **RESET E-STOP**.
2. Press **CYCLE START**. The toolpath view shows the progress, the program listing follows the active line.
3. BreakoutMill's demo stops at the first tool change (M6) and asks you to insert tool T1:

   ![Tool change prompt](images/breakoutmill_tool_change.png)

   Choose **T1 already probed** to continue without probing (in the simulator there is nothing to probe).
4. Try **FEED HOLD**, the feed override buttons, jogging and MDI commands while it runs.

The inputs in the bottom strip (IN1–IN12) can be clicked to simulate switches: for example a limit switch, the
probe, or the laser interlocks in BreakoutCut. Each one shows what it is used for (for example *IN5 Probe*); hover it
for the details. In a narrow window the strip shows only the pin numbers, with used pins in blue.

## 5. Set up a new machine

> Coming from Mach3? Skip to [6. Migrate from Mach3](#6-migrate-from-mach3): the import fills in most of this section
> for you, then come back to check the parts it does not cover.

All machine settings are in the right column. Each section opens with a click on its header:

![Settings sections](images/guide/settings_column.png)

Work through them in this order, with the stepper drivers **powered off** until step 5.3 is done.

### 5.1 Connect the board

*Connection* > **Board** selects the motion board: **RNR Eco Motion 2.0**, **GRBL 1.1**, **grblHAL** or **FluidNC**.
The choice and each board's connection settings are saved. For a GRBL-family board, see
[GRBL, grblHAL and FluidNC boards](#51a-grbl-grblhal-and-fluidnc-boards) below.

RNR Eco Motion 2.0: with the board plugged in, untick **Simulator Mode** (or press **Connect
USB**). The yellow line *Simulator (no board)* changes to the board's name. If the board is not found on Linux, check
the udev rule; on Windows no driver is needed.

While the board is connected, **Step pulse rate** appears under the buttons: 25, 50 or 100 kHz, the same choice as the
RNR Mach3 plugin. Each axis is limited to 0.95 × rate ÷ Steps/mm (at 25 kHz and 200 steps/mm: about 7100 mm/min).
If an axis loses steps at high speed, try 50 or 25 kHz, as long as that limit still covers your rapids. It can be
changed while the machine is idle.

### 5.1a GRBL, grblHAL and FluidNC boards

These boards plan the motion themselves: BreakoutCNC sends them G-code lines. Mach3-style programs load unchanged;
the app converts them for the board.

**Connecting**
1. *Connection* > **Board**: choose GRBL 1.1, grblHAL or FluidNC.
2. **Connect by**: *USB / serial* (choose the **Port**, normally 115200 baud) or *Network* (the board's address,
   port 23).
3. **Reset the board when connecting (DTR)**: leave it on for Arduino-based GRBL boards (they restart when the port
   opens, which is normal) and off for ESP32 boards (FluidNC), so they do not start their bootloader.
4. Press **Connect**. The app identifies the firmware, reads the board's settings and shows *Firmware: ...*. If a
   different flavour answers than the one selected, a message says so.
5. Press **RESET E-STOP**. If the board was in alarm (for example "homing required"), the reset also unlocks it
   (`$X`). The **Unlock ($X)** button under the connection settings does the same.

**What is different from the RNR board**

| | RNR Eco Motion 2.0 | GRBL-family board |
|---|---|---|
| Steps/mm, speeds, accelerations, travel | *Motors* in the app | *Board Settings* (`$100`-`$132`, or FluidNC's configuration) |
| Limit and home switches, homing speeds, pull-off | *Limits & Homing* in the app | The board's own settings; **HOME ALL** runs its homing cycle (`$H`) |
| Single-axis homing (**H** buttons) | Yes | Only when the board supports it; plain GRBL 1.1 usually homes all axes together |
| Input and output pin assignment | *Inputs & Outputs* | Fixed by the board; polarity in its settings (`$5`, `$6`) |
| Feed override | 10-250 % | 10-200 %, plus **Rapids** 25 / 50 / 100 % |
| Corner tolerance, G61 / G64 | Used | The board blends corners with its junction deviation (`$11`) |
| Jogging during a feed hold | No | No |
| Plasma torch height control | Yes, by the app | grblHAL with the plasma plugin: by the board. Other boards: switch THC off |
| Laser | Dynamic power per 25 ms | `M4` dynamic power; needs the board's laser mode (`$32 = 1`) |

**Work offsets stay in the app.** Work offsets, tool lengths, G53 / G28, G68 rotation and height maps are applied by
BreakoutCNC, which sends the board machine-referenced coordinates. The board's own G54-G59 and G92 are not changed. A
pendant or web page attached to the board therefore shows a different *work* position than the app; machine
positions match.

**Board Settings** (appears for these boards) lists the firmware's settings with descriptions. Edit values, then
**Write all changes**; a value the board refuses shows the reason next to it. **Backup** saves all values to a text
file next to the application; **Restore...** loads such a file and lists the differences before writing them. On
FluidNC the panel shows the configuration tree. Changes there work at once but are lost when the board restarts: to keep
them, put them into the configuration file on the board. Pins can only be changed in that file.

**Plasma on grblHAL.** A grblHAL board built with the plasma plugin (`$350` set to a mode other than 0) runs torch
height control on the board: after `M3` it waits for Arc OK (with its own timeout and retries), and during the cut it
corrects the torch height from the arc voltage or the THC's up / down signals. BreakoutCut detects the plugin when it
connects. *Torch Height Control* then shows the board's state (torch, Arc OK, THC active, up / down, anti-dive) and the
arc voltage; the app's own THC inputs and speeds are not used. The plugin's settings (THC delay, threshold, anti-dive,
arc fail timeout, retries, ports) are in the *Plasma* group of *Board Settings*. If the torch does not start, the
board pauses the job: check the torch, then press **CYCLE START** to try again, or **STOP / REWIND**. On GRBL 1.1,
FluidNC and grblHAL without the plugin, plasma runs without THC.

**Board Console** shows what the app and the board exchange (status reports hidden by default) and takes commands
such as `$$`, `$#`, `$G` while the machine is idle. **Save board report** asks the board for its build info,
settings, offsets and modes (nothing is changed) and saves them, with the recent exchange, to a
`board_report_<board>_<date>.txt` file next to the application. Make one when a new board is connected for the first
time, or when something behaves unexpectedly, and keep it with your notes or send it along with a problem report.

**4th axis.** grblHAL and FluidNC boards built with an A axis report four axes when they connect; BreakoutMill then
shows the A row, the A jog buttons and its **H** button. The A axis is set up in the board (`$103`, `$113`, `$123`,
`$133` on grblHAL; FluidNC's configuration). A program that moves A cannot start on a 3-axis board. Motors ganged on
one axis (two Y motors) are configured in the board's firmware; the app's *Dual-Motor Gantry* setting is only for
the RNR board.

**Program check with the board's limits.** After homing, the program check warns about moves beyond the board's
travel (`$130`-`$133`; GRBL places machine zero at the home switch, so with homing toward the maximum the travel is
negative, for example X from -300 to 0), about feeds above the board's maximum rates (`$110`-`$113`), and about
custom outputs the board does not have. These are warnings: the job can still be started.

**Trying it without a board.** Start the application with `--fake-board` (for example
`BreakoutMill.exe --fake-board`): the three board choices then connect to a built-in emulator instead of hardware.
Nothing is sent to a real board or VFD, and the normal settings file is not touched. In BreakoutCut the emulated
grblHAL board has the plasma plugin, so board THC can be tried as well.

The **Emulated Board** window (click its arrow to open it) stands in for the switches on the machine. Tick a limit
switch to press it: this is how the *End Stop Check* is done in this mode, and homing works after it. With **Hard limits**
ticked, a pressed switch raises the alarm a real board would. The window also has the probe, door, E-stop and motor fault
inputs, the feed hold and cycle start buttons, and faults: a homing cycle that fails, any alarm, a refused line, lines
that stay unread, a board that stops answering, restarts or hangs while it stops (grblHAL). The emulator follows the firmware's rules, but it is no
proof for a real board: do the first runs there without a tool, with a hand on the E-stop.

**Alarms.** After a limit alarm (and on grblHAL after its E-stop or motor fault input) release the switch, then press
**RESET E-STOP**: the app resets and unlocks the board. If you reset with a limit switch still pressed, the app warns you:
the board does not stop at that switch again until it was released, **not even when you jog further into it**. Jog slowly
away from it, or move the axis off by hand with the power off. **Stop** during homing also resets the board; home the machine again.

**grblHAL and homing.** grblHAL forgets at every reset which axes are homed, also after a normal **Stop** and after RESET
E-STOP. The axes then show as not homed, and the board does not check its travel limits until you home again; the position
itself is kept when the machine stood still. When the board is set to need homing after switching on (`$22`), or a limit
switch is held, RESET E-STOP enables the machine with the message to press **HOME ALL**; until then it accepts nothing else.

**Very low acceleration.** With `$120`-`$123` near grblHAL's default of 10 mm/s², a board can hang while it stops a jog or a
feed hold. The app notices this and resets it (spindle and coolant go off). Set the accelerations of your machine.

**Safety.** The **EMERGENCY STOP** button resets the board at once. If the machine was moving, the board loses its
position and must be homed again. If the USB cable or network is lost during a job, the board finishes what it has
buffered (a few moves) and stops with the spindle still on: the hardwired E-stop is the safety device.

### 5.2 Units and motors

*Motors*:

![Motor tuning](images/guide/motor_tuning.png)

- **Unit of Measurement:** METRIC (mm) or IMPERIAL (inches). All settings and the readout follow it.
- **Steps/mm** for each axis: `motor steps per revolution × microstepping ÷ travel per revolution`. Example: a
  200-step motor, 8× microstepping on the driver, 5 mm ball screw → `200 × 8 ÷ 5 = 320` steps/mm. For a belt:
  travel per revolution = pulley teeth × belt pitch.
- **Steps/mm Calibration:** a wizard that corrects the value by measuring.
  1. Choose the axis, the direction and the distance. Take the longest distance you can measure well.
  2. The axis first moves 2 mm in the test direction, so that play in the screw or belt does not count.
  3. Mark the position, or set a dial gauge or caliper to zero, and start the measured move. **STOP** ends it at any time.
  4. Enter how far the axis really went. The wizard shows the new Steps/mm and the change in percent, and warns when it
     looks like a wrong microstepping setting or mixed-up millimetres and inches. **SAVE** stores it.
  5. **TEST AGAIN** checks the result, **MOVE BACK** returns to the start, **UNDO** restores the old value.

  Afterwards home the machine and set zero again: both were made with the old scale. With a dual-motor gantry the A motor
  gets the value of its master axis. On GRBL, grblHAL and FluidNC boards the wizard reads and writes the board's own
  setting; on FluidNC also put the value into the configuration file, or it is lost when the board restarts.
- **Max Speed** and **Acceleration / Deceleration:** start low (for example 3000 mm/min and 300 mm/s²) and raise them
  once everything works. If a motor stalls or loses steps, lower them again.
- **Step Active Low / Dir Invert:** if an axis moves the wrong way, tick **Dir Invert** for it. Step Active Low is
  only needed for drivers that step on the falling edge.
- **Gantry (dual motor):** at the bottom of this section the A output can follow X, Y or Z, for a second motor on
  that axis (a dual-motor gantry or a Z axis with two screws). It then copies every step of its master axis
  and has its position, zero and homed state; it cannot be zeroed, homed or jogged on its own. The gantry moves at most
  at the lower **Max Speed** of the two motors, so give A the same values as its master axis.

### 5.3 E-stop, limits and homing

*Limits & Homing*:

![End-stops, homing and soft limits](images/guide/limits_homing.png)

- **E-Stop Pin:** the board input of your E-stop button (0 = none). The hardwired E-stop should still cut the driver
  power directly; this input lets the software know about it.
- **End Stop Check:** homing is locked until every home and limit switch that is set up was checked once. Press **START
  END STOP CHECK** and follow the prompts: press the named switch by hand, then release it. The machine is put in E-stop
  first, so nothing can move. A switch counts only when its own input, and no other, goes on and off again: a broken
  wire, a wrong **Active Low** or two swapped switches are found here and not by a moving machine.
  - Switches that share one input (wired in series) are asked for one by one.
  - The result is saved. A changed pin or polarity must be checked again; **CHECK AGAIN** repeats the whole check, for
    example after work on the machine.
  - It also locks the H buttons, `cnc.home()` in scripts, and `$H` in the *Board Console*. The simulator needs no check.
  - On GRBL-family boards the limit switches of X, Y and Z are checked (and A when the board homes it, grblHAL
    `$44`-`$47`). The result belongs to the limit polarity `$5` (FluidNC: to the limit pins in its configuration).
- **Home Pin / Limit- Pin / Limit+ Pin** for each axis: board inputs IN1–IN12, 0 = not used. One switch can be used
  as both home and limit.
- **Active Low:** tick it for normally-closed (NC) switches wired to GND / COM, which trigger when the circuit opens.
  NC switches are recommended: a broken wire then triggers the switch instead of hiding it.
  **Check every input:** with nothing pressed, the bottom strip must show the input off; press the switch by hand and
  it must turn on (and the E-stop / limit alarm must appear).
- **Home Dir (-):** home towards the negative end (ticked) or the positive end.
- **Home Pull-Off:** how far the axis backs off the switch after homing. **Homing Speed:** keep it slow enough to
  stop safely when the switch triggers.
- **Square the gantry when homing** (RNR board, shown when *Dual-Motor Gantry* is set; off by default): needs a home
  switch at each side of the gantry, on two different inputs. Set the **Home Pin** of the axis to the switch at its own
  motor and the **A Home Pin** to the switch at the A motor. Homing then seeks with both motors, backs off, approaches
  the switches slowly, and lets the motor that has not reached its switch yet move on alone until it does. The gantry is
  as square as the two switches are placed: move one of them to correct a remaining error. **Max Correction** is how far
  one motor may move alone; beyond it the motor returns to where it was and homing stops with a message, for example
  when a switch or its cable is broken. With the setting off, both motors stop at the axis' home switch.
- **Enable Soft Limits** with **Min / Max** in machine coordinates: moves outside are refused before the job starts
  (only after the axis is homed).
- **Require homing for G53 / G28 / G30** (on by default): programs that move in machine coordinates are refused until
  the axes are homed. Turn it off only on a machine without home switches; machine coordinates then continue from the
  position saved when the app was last closed.
- **Program start: Lift Z before the first rapid** (on by default): when a program starts from its first line and the
  first move is a G0 that moves in X or Y, Z goes up first and X / Y follow, so the tool is not dragged sideways at a
  low height. A G0 without a Z word lifts to **Safe Z** (work Z of the tool tip), a G0 to a higher Z lifts to that Z.
  Untick it to run the first rapid exactly as written, with all axes moving together. **Run From Line** always lifts
  to Safe Z before it moves to the start point.
- **Corners & curves: Corner tolerance** (0.02 mm by default) sets how fast the machine goes through corners. A larger
  value is faster and less precise. `G64 P<value>` in a program overrides it for the moves that follow, in the
  program's units; `G64` or `G64 P0` goes back to this setting. `G61` makes the machine stop at the end of every
  programmed move (a whole arc counts as one move) until the next `G64`, which is exact but much slower on programs
  with many short moves.
- **Limit speed on curves** (on by default in BreakoutMill, off in BreakoutCut): slows down on curves made of many short moves, to keep the sideways
  acceleration near the axis limits and the tool close to the path. The path error is usually about the corner
  tolerance, and can be up to about twice that on very uneven paths; it is not a guaranteed maximum. Untick it to run
  these curves at full feed. On a plasma table, slowing down changes the cut and, below the THC minimum speed, locks
  the torch height control on those curves.
- **Curve acceleration** (100% by default, 25-200%): how much sideways acceleration curves may use, in percent of the
  axis acceleration. Lower it for a heavy or vibrating machine. Above 100% small curves run faster, but the motors can
  lose steps, so raise it gradually and test. Speed grows with the square root: 200% is about 1.4x as fast. If the
  corner tolerance is what limits a curve, this slider has no effect until the tolerance is raised too.

After this section: power the drivers, jog each axis slowly in both directions, check the direction and the distance
(mark a position, jog 100 mm, measure), then try **HOME ALL**.

### 5.4 Spindle and VFD

*Spindle & Feed*:

![Spindle and feed override](images/guide/spindle.png)

- **Start spindle (M3)** and the speed slider control the 0–10 V output of the board (the spindle output, OUT1 by default, switches the spindle relay).
- **Acceleration & Ramp Times:** how long the spindle needs to reach speed and to stop. Programs wait this long after
  M3 before cutting.
- **Feed override:** −10 % / +10 % and the presets scale the programmed feed while a job runs.

*Huanyang VFD*: for a Huanyang VFD on a USB RS-485 adapter, choose the serial port
(**Refresh** lists them again) and the baud rate (it must match the VFD's PD164), then **Read Parameters from VFD**
to check the VFD's maximum frequency and speed and **Use These Values**. The live
speed, current and alarms appear in the readout; a VFD alarm stops the job. See
[the VFD protocol notes](protocol/HUANYANG_VFD_PROTOCOL.md) for the VFD-side settings.

### 5.5 Probe and tool setter

*Probe Settings*: the **Probe Pin** (default IN5), **Z Plate Thickness**, probe tip diameter and the
clearances used by the probing routines. Check the input: touch the plate with the tool or clip and the *Touch probe*
line at the top of *Probing* must change from *READY (open circuit)* to *CONTACT (G31 hit)*.

### 5.6 Tool changes and tool lengths

![Tool changer and tool length settings](images/guide/tool_change.png)

*Tool Change* → **M6 Mode**:

- **Manual Toolchange** (default): on M6 the spindle stops, Z retracts to **M6 Safe Z Retract**, optionally moves
  to a park position, and the tool change prompt asks you to change the tool (and probe it). Cycle Start resumes.
  A tool change typed in the MDI field (`T2 M6`) does not start the program afterwards.
- **Auto Toolchanger (ATC - Automatic M6 Change):** for machines with an automatic changer. The M6 script does the change; with
  the script off, the program waits for the **ATC Change Time** with the spindle off and goes on.
- **Ignore M6:** for single-tool programs that still contain M6.

In both Manual and ATC mode the tool change itself is the Lua script `scripts/mill/m6.lua`: adapt it to your
changer or your way of working (see [10. Scripts and macros](#10-scripts-and-macros)).

*Tool Table* → **Tool Length Mode** says how this machine handles different tool lengths:

- **Touch off Z after every tool change:** after each M6 you touch off Z with the plate. G43 in programs is ignored.
- **Tool table (apply G43 H<n>):** each tool's length is measured once on a tool setter; G43 H<n> in the program
  applies it.
- **Not configured:** G43 is ignored and programs that use it show a warning until you choose one of the above.

### 5.7 Work offsets

*Work Offsets*: six work offsets. The active one (G54 by default, shown as *G54 Active*) is what **Zero X / Y / Z**
sets. Click an offset's name to make it active; programs select them with G54–G59. **Set** opens a dialog to type the
offsets or take the current machine position.

![Work offsets G54 to G59](images/guide/workspaces.png)

### 5.8 Inputs and outputs

*Inputs & Outputs* shows every board input and output in one place.

![Inputs and outputs](images/guide/io_settings.png)

- **Outputs (OUT1–OUT4):** choose what each output does. The Mill choices are spindle on, spindle direction, flood
  coolant and mist coolant. BreakoutCut offers torch or laser enable, red-dot pointer, air assist and exhaust fan,
  depending on the mode. Picking a function that is on another output swaps the two.
  - **Custom outputs:** an output without a function becomes a custom output. Give it a name (for example *Vacuum*)
    and switch it from the bottom strip, a macro button or Lua (`cnc.set_output(n, on)`).
  - **Turn on / Turn off** tests an output while the machine is idle.
  - The assignment can only be changed while the machine is idle, and all outputs switch off when it changes.
  - Outputs cannot be inverted: the board turns every output off on an E-stop, which would switch an inverted output
    on.
- **Inputs (IN1–IN12):** shows what each input is used for (end-stops, E-stop, probe, THC, laser interlocks). Those
  functions are still set in their own sections.
  - **Custom inputs:** an unused input can be named as a custom input, optionally inverted. Lua reads it with
    `cnc.get_input_by_name("name")`.

The bottom strip shows the same names (*OUT3 Flood*, *IN2 Arc OK*, your custom names).

### 5.9 Final check

Before the first real job, go through the [hardware validation checklist](HARDWARE_VALIDATION_CHECKLIST.md): it
tests the E-stop paths, limits, homing, probe, outputs and the spindle step by step, starting with the drivers off.

## 6. Migrate from Mach3

If the machine ran on Mach3, the migration wizard imports its profile (the `.xml` file in the Mach3 folder) and then
walks you through a 5-stage test. Open it with **MIGRATE FROM MACH3 XML…** at the top of *Motors*.

### 6.1 Import the profile

![Mach3 migration: select the profile](images/guide/mach3_start.png)

1. **Browse Mach3 XML File…** and pick the profile, usually `C:\Mach3\Mach3Mill.xml` (BreakoutMill) or
   `Mach3Plasma.xml` (BreakoutCut). Profiles found in `C:\Mach3` are offered as buttons. **Load Sample Profile** shows
   what an import looks like without a file.
2. **Native units:** normally *From the profile*. Change it only if the profile's units are set wrong in Mach3.
3. **Fold Homing/Limits 'Reversed' into Dir Invert:** Mach3 can reverse an axis in two places; BreakoutCNC has one.
   Leave it ticked.
4. **Swap soft limits when Min > Max:** fixes profiles with swapped soft limits. Leave it ticked.

What is imported:

- Motor tuning: steps per unit, maximum velocity and acceleration (converted from inches when needed).
- Step / direction polarity and the 'Reversed' flags.
- Homing direction and speed, pull-off, soft limits, and a slaved gantry axis.
- Inputs: limits, home switches, probe and E-stop. Profiles for a parallel-port breakout board get a wiring plan for
  the RNR board's terminals.
- Spindle delays, the RNR plugin's settings and the Huanyang VFD plugin's settings.

### 6.2 Check the report

![Mach3 migration: import report](images/guide/mach3_report.png)

- **Safety notes** at the top need your attention before the first run (here: confirm the VFD speed scaling).
- The table lists every imported value: the Mach3 value, what BreakoutCNC will use, and notes. Values marked
  *Converted* were changed (for example from inches); *Need Attention* rows are worth checking.
- Tick **Show only converted values and warnings** to shorten the list.
- Nothing changes until you press **Apply & Start Machine Test (Recommended)** or **Apply Settings Only**.
  **Cancel** keeps your current settings.

### 6.3 The machine test

**Apply & Start Machine Test** applies the settings and opens the test. Until you press **Save Settings & Close**,
**Cancel (Restore Previous Settings)** (or closing the window) undoes the whole import.

1. **Pin Polarity Sanity:** with nothing pressed and the E-stop released, every input must read *Clear (open)*. An
   input that reads *Triggered while idle* has the wrong polarity: press **Invert Polarity**. (The screenshot shows a
   sample profile in the simulator, where the inverted inputs read as triggered.)

   ![Machine test, stage 1: input polarity](images/guide/mach3_test_inputs.png)

2. **Axis Directions:** with the drivers on, nudge each axis a short distance at low speed, Z first (+Z must move
   up, away from the table). If an axis moves opposite to the button you pressed, click **Flip Direction & Re-Test**.
   For a slaved gantry, check that both motors turn the same way.
3. **Step Calibration:** zero the axis, move a test distance, measure the real travel with a ruler or dial indicator
   and enter it. **Apply Calibrated Steps** corrects steps/mm; **Distance Matches Exactly** marks it as verified.

   ![Machine test, stage 3: step calibration](images/guide/mach3_test_steps.png)

4. **Switch & Probe Test:** press every limit and home switch and touch the probe by hand; each must show as
   triggered.
5. **Spindle / Outputs:** switch the outputs (OUT1–OUT4) and run the spindle briefly to check the relays and the
   speed.

The red bar at the top resets the E-stop for testing and is an E-stop button while moving (Esc works too).

Not imported from Mach3: screen sets, brains, macros (`M*.m1s`) and plugin-specific features other than the RNR and
Huanyang plugins. Rewrite Mach3 macros as Lua scripts (see [10. Scripts and macros](#10-scripts-and-macros));
BreakoutCNC also accepts common Mach3 script calls (`Code`, `GetDRO`, `SetDRO`, `Sleep`).

## 7. Run a job

1. **Home** the machine (**HOME ALL**), if it has home switches.
2. **Load** the program (Load File, drop it on the window, or open it with the app). Check the toolpath and the part
   size (*Part Bounds*) in the view, and the program check card above the listing, if one is shown.
3. **Set the work zero:** jog to the zero point of the workpiece and press **Zero X / Zero Y**. For Z, use **PROBE Z**
   with the touch plate (or jog down to the surface and press **Zero Z**).
4. Check the spindle speed: most programs start the spindle themselves (`M3 S…`); the spindle slider and the
   override change it live.
5. Press **CYCLE START**. During the job:
   - **FEED HOLD** pauses; **CYCLE START** continues.
   - **STOP / REWIND** ends the job; pressed again it goes back to line 1.
   - Feed override changes the speed live.
   - At a tool change (M6) the job waits; change the tool, touch off if needed, then **RESUME CYCLE (M6)**.
6. To restart in the middle, select a line, press **Set Next Line**, then **CYCLE START**. If the spindle is off you
   are asked whether to start it first.

The *Progress* and *Elapsed* readouts in the toolpath view show how far the job is.

## 8. Probing

*Probing* in BreakoutMill:

![Probing routines](images/guide/probing.png)

- **PROBE Z:** touch off Z on the plate (the plate thickness is subtracted).
- **OUTSIDE / INSIDE / CENTER:** find edges and corners, the center of a bore, a boss, a slot or a web. Enter the
  approximate sizes so the routine knows how far to move. For an outside corner, start beside the workpiece, at most **XY
  Clearance** (*Probe Settings*) from the corner: the probe touches the side, drives around the corner and touches the
  other edge. Keep the way around the corner free of clamps.
- **SURFACE:** probes a grid over the workpiece (for example a warped board for engraving or PCB milling) and warps
  the toolpath to follow the measured surface. Choose the area (or **Fit to G-Code Bounds**), the number of points
  and the smoothing, then **START SURFACE PROBING**. The compensation can be cleared again.
- **Simulate Touch** triggers the probe input in the simulator.

The routines are Lua scripts in `scripts/` and can be adapted.

## 9. BreakoutCut: plasma and laser

BreakoutCut switches between **PLASMA** and **LASER** in the title bar; the settings column changes with it. The
built-in demo program follows the mode.

### Plasma

![BreakoutCut in plasma mode](images/breakoutcut_plasma.png)

- *Torch:* manual torch firing, **Dry-Run Mode** (traces the path with the torch off), the
  floating-head Z touch-off and the pierce delay override.
- *Torch Height Control:* real-time Z tracking from the THC's up / down signals, **Wait Arc OK** (motion waits
  for the arc-OK input after firing), anti-dive at corners, THC speed and Z limits. The **Sim Test** buttons simulate
  arc OK and up / down in the simulator.
- *Initial Height Sensing:* the probe input (ohmic or floating-head switch) and the **Floating Head Switch Offset**.
  **Floating-Head Z Touch-Off** (*Torch*) lowers the torch until the switch trips, sets work Z 0 at the sheet surface and
  goes to Z 3.8 mm. It moves at **IHS Search Speed**.
  - With a floating head the switch trips only after the tip has touched the sheet and Z has moved on. Enter that travel
    as **Floating Head Switch Offset**; at 0 (the default, right for ohmic sensing) the torch ends up too low.
  - To measure it: jog down until the tip just touches, press **Zero Z**, then jog down in 0.1 mm steps until the panel
    shows *Probe: contact*. Work Z without its minus sign is the travel.
  - **PROBE Z** is for a touch plate and does not use this offset.
  - **Touch off before each pierce** (off by default) does this in a running program, each time before the torch starts:
    the head goes down until the switch trips, work Z 0 is set to the sheet there, the torch goes up to the height at
    which the program pierces and only then fires. It works with and without THC, on RNR and GRBL-family boards.
    - The program must move to a pierce height above Z 0 before `M3` and must have Z 0 at the sheet surface. Otherwise
      Cycle Start is refused.
    - **Search Below Sheet** is how much lower than the last height the sheet may be. If the switch has not tripped by
      then, or is already active before the search, the job pauses and the torch does not fire. **CYCLE START** tries
      again, **STOP** ends the job. Keep it small: with a broken sensor the head is pushed down this far.
    - Before the first job, press **Floating-Head Z Touch-Off** once, so that Z 0 is about right.
    - Not done in dry run, nor when you continue after a feed hold in the middle of a cut. It cannot be used together
      with a surface height map.
- Starting in the middle of a program (**Set Next Line**) or continuing after a hold: the torch stays off until it is at the
  point where the program has it on, then it fires there and waits for the pierce delay.

Plasma programs from SheetCam and similar CAM programs use M3 / M5 to fire the torch and G4 for the pierce delay.

### Laser

![BreakoutCut in laser mode](images/breakoutcut_laser.png)

- *Laser Power:* source type presets, **Dynamic Laser Power (M4)** (power follows the speed, so
  corners do not burn), **Ignore G-Code Z Moves** (fixed focus height), min / max duty and the live power override.
  Programs use `S0`–`S1000` for 0–100 % power; set **S for 100% Power** to 255 if your CAM writes `S0`–`S255`. `S0`
  switches the beam off (LightBurn and LaserGRBL use it for overscan and white pixels); a program without any S word
  cuts at full power. The program check warns about S values above the 100 % value.
- *Laser Alignment & Framing:* **FRAME JOB BOUNDING BOX** traces the job outline, so you can position the
  material: with a low-power beam, the red-dot pointer (OUT2), both, or motion only. **FIRE TEST PULSE** gives a short
  pulse (duration and power set above it) for focusing. **Zero Work Coordinates to Red Dot** sets X0 Y0 where the red dot
  is; enter the offset from the dot to the beam first.
- *Air Assist & Exhaust:* air assist (automatic with the laser: the air comes on **Air Pre-Flow Delay** before the beam and
  stays on for **Air Post-Flow Delay** after it), exhaust fan.
- Starting in the middle of a program (**Set Next Line**) or continuing after a hold: the beam stays off until the head is at the
  point where the program has it on.
- *Laser Interlocks:* the laser only fires when the chiller flow (IN2 by default), the door / lid (IN3) and
  the laser PSU fault input (IN4) are all OK. Set an input to 0 to disable that interlock. In the simulator, click
  IN2 and IN3 in the bottom strip to close them.

## 10. Scripts and macros

The *Scripts & Macros* panel (below the program) runs Lua 5.4 scripts and holds user macro buttons.
Scripts drive tool changes (`scripts/mill/m6.lua`), homing (`home_all.lua`), probing and custom M-codes (for example
`scripts/macros/M100.lua` runs on `M100`). They can move the machine, read inputs, show dialogs and ask the operator
questions. The full API, with examples, is in [SCRIPTING_ENGINE_SPEC.md](architecture/SCRIPTING_ENGINE_SPEC.md) and in
the built-in guide (the ⓘ button in the panel).

Macro buttons: **+** adds a button for a script; right-click a button to edit it, remove it or pin it to the control
panel under the jog pad. Each button can have its own color: tick **Custom** next to *Button Color* in the add / edit
dialog, or use **Button Color** in the right-click menu (also on pinned buttons) and pick a color on the wheel;
**Default Color** goes back to the theme's color. The text switches between black and white to stay readable.

## 11. Remote monitoring

*Camera & Remote View* (BreakoutMill) / *Remote View* (BreakoutCut): a camera can be
shown under the toolpath (with calibration so the toolpath lines up with the workpiece), and a small web server can
stream it together with the job state and a remote E-stop. Open the **URL** shown in the panel
(`http://<pc address>:8080` by default) in a browser on the same network.

- **Listen on**: *All networks*, only one of the PC's network addresses (for example the shop network but not the
  office WiFi), or *This PC only*.
- **Access code**: when set, the page asks for it once per browser session; changing it signs every viewer out. Five
  wrong codes from one device lock that device out for a minute. The code is stored in the settings file as plain
  text: it keeps casual visitors out, it is not a strong password. Without a code, anyone who can reach the PC on the
  selected network can watch the camera and press the remote E-stop.
- **Allow remote G-code upload** is a separate option and off by default. Uploads are refused while a job is running
  or paused, and the file name is reduced to safe characters.
- Other web sites cannot use the server through your browser: it only answers to the PC's address or name, and the
  E-stop and upload only work from its own page.
- At most four browsers can watch the camera at once, so the page and the E-stop always get through.

> The remote E-stop depends on the network and the browser: it is **not a safety device**. Keep the machine's own
> E-stop within reach. Do not make the server reachable from the internet (port forwarding).

## 12. Troubleshooting and getting help

| Problem | What to check |
|---|---|
| Nothing moves, "E-STOP" shown | Press **RESET E-STOP**. If it does not reset, an E-stop or limit input is active (see the bottom strip and the message). |
| HOME buttons greyed out, "Homing is locked" | Run the *End Stop Check* in *Limits & Homing*: every home and limit switch must be checked once, and again after its pin or polarity changed. |
| Program refused: "uses machine coordinates … not homed" | Home the machine, or untick *Require homing* on machines without home switches. |
| An input shows as active while nothing is pressed | Wrong polarity: toggle its **Active Low** box (or use *Invert Polarity* in the machine test). |
| An axis moves the wrong way | Tick **Dir Invert** for that axis in *Motors*. |
| Wrong distance | Check steps/mm (and the driver's microstepping switches); use **Steps/mm Calibration** in *Motors*. |
| "G43 tool length offsets are ignored" warning | Choose a **Tool Length Mode** (section 5.6). |
| Board not found on Linux | Add the udev rule from the README, unplug and replug the board. |
| macOS: "app is damaged / cannot be opened" | Run `xattr -dr com.apple.quarantine <folder>` once. |
| Slow on an older PC | Raise **Detail** in the toolpath toolbar; press F12 to see where the time goes. |

**Reporting a problem:** tick **Diagnostics** in the bottom-right corner. The report window shows the version, OS,
graphics, window size and position, board state and a few key settings (no file paths or serial numbers); press
**Copy to clipboard** and paste it into a [new issue](https://github.com/rolanddd-hu/BreakoutCNC/issues/new/choose).

![Diagnostics report](images/guide/diagnostics.png)

For performance problems, start the app with the environment variable `BREAKOUTCNC_PERF_LOG=<file>`: it writes the
F12 overlay's numbers to that file once per second, which you can attach to the issue.
