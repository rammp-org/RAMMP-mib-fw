# Actuator component

`mib::Actuator` is one positioned axis of a Basicmicro MCP266. It is built on
`espp::Mcp266` (CANopen, CiA 402 profile position) and stays deliberately
small: the controller closes the position loop, runs the motion profile,
enforces its clamp and stops on limit switches; this class knows the axis's
calibrated travel, its default motion profile and a jog step, and turns "go
there" into the controller exchange. Engineering units and the kinematics
behind them are an application layer's job, above the BSP; the actuator only
ever speaks encoder counts, so it survives a redesign of the base unchanged.
The layer above can read the calibrated range with `range()` to build its
own mapping.

## Positions

The current position is not held as state. `read_position()` asks the encoder
(one SDO), and `current_position()` returns whatever the last read produced
together with `position_age()`; it is as fresh as the owner's periodic poll.
Relative moves always read the encoder first, so "relative" means relative to
where the joint is now, not to the last target (`last_target()` exists for a
layer that wants the other meaning).

## API

| Method | Purpose |
|---|---|
| `initialize()` | Once per boot: clear faults, install the range as the controller's clamp and software limits, restore a saved position for an incremental encoder |
| `ready()` | Initialised and, where required, homed. Moves are refused otherwise |
| `read_position(counts)` | Ask the encoder |
| `current_position()`, `position_age()` | The last reading, without a bus exchange |
| `move_absolute(counts)` | Profile move, clamped to the range; a per-move `Profile` overload exists |
| `move_relative(delta)` | Read the encoder, add, move |
| `increment()`, `decrement()` | One jog step in counts |
| `jog(delta)` | By `delta` counts from where the joint is, or on from the previous target while it still lies ahead (a held button's run of jogs adds up); the one move accepted in calibration mode. 0 retargets the joint to where it is, ending a move without a stale target |
| `stop()` | Disables voltage (the motor stops driving, the leg stays put) and ends the move and the rest watch |
| `poll()` | The move engine: streams the trapezoid's setpoints, releases the drive once the joint has arrived, then keeps the resting joint within `tolerance` of its target |
| `moving()` | A move is under way: setpoints still streaming, or the joint not yet arrived and released. No bus traffic |
| `is_target_reached(reached)`, `get_drive_state(state)` | The controller's arrival flag and decoded CiA 402 state |
| `read_position_pid(pid)`, `set_position_pid(pid)` | The controller's position PID gains (P, I, D, MaxI, deadzone), read and written in controller RAM |

Every method returns true on success and logs the reason on failure, as the
rest of the firmware does; espp's error codes stay inside. Every method that
talks to the controller blocks for one or more SDO round trips, a few
milliseconds each, and must be called from a task that may wait.

On the MCP266 firmware tested a profile-position target is taken as a step:
the profile acceleration and deceleration objects are accepted but no ramp is
applied, and only the controller's stored default speed caps the motion. So the
Actuator generates the trapezoid itself. A move sends the current position as
the first target to enable the drive, and from then on every `poll()` call
advances the setpoint at the profile's acceleration, cruise velocity and
deceleration and writes it to the controller, until the setpoint lands on the
target. A retarget mid-move continues from the setpoint and velocity in flight.
The owner therefore calls `poll()` every few tens of milliseconds; each call
during a move costs one setpoint write (a few SDOs).

A move leaves the controller's position loop holding the target, which on a
geared motor is audible hunting and holding current for nothing. So, once the
setpoints have reached the target, the joint counts as arrived when the
controller reports target reached, or when its count has sat within
`tolerance` of the target without changing between two polls (a P-only loop
can stall short of the controller's own window and never raise its flag), and
half a second later the drive is released (CiA 402 "switch on disabled": zero
duty, no loop). The released joint is then watched
at a slow rate: if its count leaves the target by more than `tolerance`, under
load, through a shock absorber in the linkage or from a bump, it is moved back
and released again, at most once a second. A joint released because it stalled
short of its target is not watched: its loop could not close, so it is left
released. stop(), calibration mode or a rewritten encoder count ends the watch;
the next move restarts it.

Two actuators share one controller (its M1 and M2) through a mutex passed to
both. A controller that stops answering is marked offline and skipped until a
retry interval passes. A controller that answers but has lost its limits (it
reset while the MIB ran and came back with the factory `[0, 0]` clamp) is
caught by a two-SDO check before every move and re-initialised.

## Two procedures that must not be confused

**Calibration** is for absolute encoders and happens once per installation.
`set_calibration_mode(true)` lifts the controller's clamp, the joint is jogged
to its mechanical ends and the counts read, `set_range({min, max})` installs
the range on the controller and saves it through the `ActuatorStore`, and
`set_calibration_mode(false)` restores the clamp. The saved range overrides the
compiled default at every later boot.

**Homing** is for incremental (AB) encoders, whose count is arbitrary at
power-up, and happens every boot. `home()` drives toward the limit switch at
the homing profile until the controller stops the motor on it (detected as the
count no longer changing), installs `homing.home_count` as the encoder value,
restores the clamp and saves the position. To avoid homing at every boot the
owner calls `save_position()` from its periodic poll; it writes the count to
NVS, throttled by an interval and a minimum movement so flash is not worn, and
`initialize()` then restores it with `restore_position()`. That restore assumes
the joint did not move while powered off; `home()` when in doubt.

`ActuatorStore` keeps both kinds of record in NVS under separate keys.

## Example

[`example/`](example) is a standalone project that brings up one actuator on
one MCP266 channel, with its pins, node id, range and profile written in the
example, and offers a serial console to exercise the API:
`status`, `pos`, `abs`, `rel`, `inc`, `dec`, `wait`, `stop`, the tuning command
`pid` (read the position PID gains, or write them: `pid <p> <i> <d>` keeps MaxI
and deadzone, five arguments write the whole record), the
calibration commands `cal`, `range`, `forget`, the homing commands `home`,
`restore`, `save`, `setenc`, and `selftest`. It doubles as the bench test for
one actuator: `status` proves the controller answers, `pos` the encoder, `inc`
the direction, `selftest` the position loop. Build it from that directory with
`idf.py set-target esp32p4` then `idf.py build flash monitor`.

## Behaviour of the controller worth knowing

- The MCP266 reverts to its EEPROM at power-up, and its factory position clamp
  is `[0, 0]`, which forces every target to zero. `initialize()` widens it every
  boot.
- Only profile position mode moves the motor over CANopen on the firmware
  espp tested; velocity and duty commands are accepted but inert. Jogging is
  therefore a small closed-loop position move, not an open-loop nudge.
- Homing writes the encoder count through `Mcp266::set_encoder` (espp 1.3.7,
  Basicmicro command 22/23 mirrored at 0x2016/0x2017). `home()` reads the count
  back and fails loudly if it did not take.
- Position loop gains live on the controller. `read_position_pid()` /
  `set_position_pid()` (the example's `pid` command) read and write them in
  controller RAM for tuning on the bench; a power cycle reverts to the
  controller's EEPROM, so save a finished tune there (Motion Studio, or the
  debugger's MCP266 / CAN page on the `feature/21-mib-debugger` branch).
