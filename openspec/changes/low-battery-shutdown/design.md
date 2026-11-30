# Design

## Context

See proposal.md for the motivation. The current state that shapes the approach:

- `core/protection/protection` turns one `Reading` (servo supply current and voltage, measured at the BEC's output) into "output allowed" and "force Sleep", with latched faults in a `uint16_t`: bits 0 to 6 are taken (`SIMULATION_SUPPLY` is bit 6). Faults in `INHIBITING_FAULTS` cut output at once and stop the body (the supervisor's `RunState::Stopped`, restart through Initialise); the others (`SUSTAINED_CURRENT`, `UNDERVOLTAGE`) only force Sleep, which folds the legs and then switches output off. A fault clears on a clear request once its condition is absent in that step's reading; `resume_gate` then keeps the body asleep until a new mode request. The external inputs `emergencyStop` and `simulationSupply` enter `protection::step` as booleans.
- The limits are `#define`s in `firmware/servo2040/src/power_limits.h` (tracked, with `power_limits.example.h` as the starting point for other supplies; `SPOODER_POWER_LIMITS` points a build at another file), checked by `static_assert`s in `config.h`. The virtual robot builds against the same `power_limits.h` by default (`mise.toml`, `tools/virtual-robot/CMakeLists.txt`). Neither configures the battery divider: `power_limits.example.h` has its two lines commented out, and `power_limits.h` has no divider lines.
- Telemetry flags bits 0 to 6 are taken (`TELEMETRY_BODY_STOPPED` is bit 6); bit 7 is the last free one. Bench simulation added a fault bit and a flag bit without a protocol version change, older receivers naming the fault by number; this change follows that precedent.
- `telemetry-v5` (section 1 of the v2 brief, implemented on `main`, not yet archived) adds the battery (pack) voltage: a 107 kΩ / 33.2 kΩ divider (ratio 0.2368, full scale about 13.9 V) on A2 (GPIO28, RP2040 ADC channel 2, J6 pin 8, with GND from J6 pin 16), read directly by the ADC and not through the board's analogue sensor mux, so all six sensor inputs stay free; the channel and ratio are build configuration in `power_limits.h`. Without a divider, telemetry reports the battery as unavailable through its availability bit in `sensorsAvailable` (`SENSOR_BATTERY` in `telemetry-v5`'s design; field zero); with one, it always reports the newest tick's reading, close to 0 V with no pack, and the measured reading also in bench simulation. Its accuracy scenario is within 2 % of a multimeter. It leaves telemetry flag bit 7 and the virtual robot's supply commands unchanged; the virtual robot reports the battery absent, which `desktop/e2e/e2e_test.go` asserts; this change replaces that with its simulated pack (D9). The reading reaches the tick as `robot_tick::Inputs::battery`, a `protection::BatteryReading` (`present`, `voltageV`). This change consumes that reading and its availability; it defines neither. In this design, "absent" means the availability bit is clear.
- In the v2 power chain (`electronics-mount-v2`), the pack feeds the XT60 inlet, a Wago splitter, then the servo switch and the BEC; the buck converter for the logic and the bridge taps before the switch. The divider sits on the pack side, so it reads the pack whether the servos are switched on or not, and the logic keeps drawing from the pack with the servos off. The robot cannot disconnect the pack itself.
- Measurements (brief, fully charged 2S pack through the 20 A BEC): BEC output at rest 6.13 V; TRI walk minimum 5.92 V at up to 5.34 A; QUAD 5.94 V at 5.14 A; HOP 5.57 V at 9.89 A (one 10 Hz point sample; the trip's 60 ms persistence was not reached). These sags are at the BEC's output (regulator and wiring), not at the pack. After the session the pack rested at 6.54 V (3.27 V per cell). The pack is healthy and balanced, so the pack voltage divided by the cell count stands for each cell.

## Goals / Non-Goals

**Goals:**
- Stop the robot in a controlled way (sit down, then output off) before the pack is over-discharged under load, and warn the operator a few minutes earlier.
- Never stop on a load peak, and never cycle between sitting and walking as a resting pack recovers.
- One threshold source (the robot's build configuration); the front-ends only show what telemetry reports.
- Robots without a divider (all v1 hardware) behave exactly as today, and say that battery protection is off.

**Non-Goals:**
- State of charge, percentage or remaining time (no coulomb counting, no discharge curve on the robot).
- Per-cell measurement (no balance lead is wired) or cell imbalance detection.
- Switching the pack off: no hardware can, hence the instruction to unplug it.
- Any change to the existing servo supply limits, or to the frame layout and protocol version.
- A warning tone on the handheld (see Open Questions).

## Decisions

### D1. Thresholds: 3.60 V warning, 3.50 V shutdown, 3.80 V restore, per cell

| Threshold | Per cell | 2S pack | Meaning |
|---|---|---|---|
| Restore | 3.80 V | 7.60 V | the warning ends and the fault may clear |
| Warning | 3.60 V | 7.20 V | 1 s average below it for 5 s while running, or at once at rest: warning; the start gate |
| Shutdown | 3.50 V | 7.00 V | 1 s average below it for 5 s: low-battery fault |
| No battery | 2.0 V | 4.0 V | below it: no pack connected, check idle |

How they were chosen:

- **Shutdown 3.50 V per cell under load.** It is the common RC cut-off for LiPo under load, above the 3.0 V absolute floor and well above the 3.27 V per cell the pack was found at. A cell that reads 3.50 V under a moderate load rests at roughly 3.55 to 3.65 V, on the knee of the discharge curve, with about 5 to 10 % of its capacity left. That reserve matters here: the logic keeps drawing a few hundred mA until the operator unplugs the pack, and 5 % of 5000 mAh runs it for roughly 40 to 80 minutes before the cells reach the floor.
- **Warning 3.60 V per cell.** On the knee the cell voltage falls about 0.1 V per 5 % of capacity; 250 mAh at the average walking draw of the pack (estimated below at about 3 to 5 A) is 3 to 5 minutes of walking between the warning and the shutdown, enough to walk the robot back.
- **Sag at the pack.** The measured sags are at the BEC's output and do not enter these thresholds. The pack-side sag has not been measured. An estimate: walking draws at most about 32 W from the BEC (5.92 V × 5.34 A, a point sample; the average is lower), HOP peaks at about 55 W (5.57 V × 9.89 A); at a 7.2 V pack and about 90 % BEC efficiency that is about 5 A and 8.5 A at the pack, plus the logic. A 5000 mAh 100C graphene pack is a few mΩ per cell, more when nearly empty; with the leads, the XT60 and the Wago, an assumed 15 to 20 mΩ in total gives a pack sag of about 0.1 V (0.05 V per cell) at 5 A and 0.15 to 0.17 V (about 0.08 V per cell) at the HOP peak. After the 1 s average (D2) the sag the thresholds see is about 0.05 V per cell or less. So the shutdown sits close to the rested voltage, which errs on the side of the cells. These figures are estimates; task 7.2 measures the pack's sag with `telemetry-v5`'s window minimum and confirms or moves the defaults, which are build configuration.
- **Restore 3.80 V per cell.** A rested flat pack recovers to about 3.6 to 3.7 V per cell and must not count as recovered, or the robot would stand, sag and sit again. 3.80 V per cell is roughly 40 % state of charge at rest: a charged or swapped pack passes it at once, a rested flat one does not.
- **No battery below 2.0 V per cell.** No usable LiPo reads that low, and with the divider fitted and no pack (USB power alone, or a lab supply feeding the BEC directly during bring-up) the input reads near 0 V. A fixed constant in core, not configuration: it only tells "no pack" from "a pack".
- **Cell count configured** (2 now): the thresholds stay per cell, so a 3S pack needs only the count. A 4S pack (16.8 V) exceeds the divider's full scale, and the build refuses it (power-protection: Battery limits).

Alternatives: a single threshold with no warning (rejected: the operator gets no time to walk back); 3.3 V per cell under load (rejected: the measured pack sag is small, so 3.3 V under load is nearly 3.3 V at rest, which is empty); thresholds on the BEC output (rejected: a regulated output says nothing until the pack is below the BEC's dropout).

### D2. A 1 s average and a 5 s debounce

The guard averages the battery readings over the last 1 s, time-weighted, and a threshold counts as crossed only when the average stays below it for the debounce time (5 s by default), as `UNDERVOLTAGE` uses its debounce.

- The average removes the peaks: a HOP peak of 9.89 A lasts less than the trip's 60 ms persistence, so it moves a 1 s average by a few percent of its own sag; the stand surge (11.8 A in one reading) likewise. The gait cycle's load swings (about 0.5 to 1.5 s) are averaged to the walking load, which is what "under load" means.
- The debounce lets a heavy manoeuvre of a few seconds (a series of hops, a push) pass without a shutdown, while a pack that is truly at the threshold stays below it. Five seconds of walking at about 5 A takes about 7 mAh, nothing against the reserve of D1. A longer debounce is not better: past the knee the voltage falls quickly.
- Reaction time: at most about 1 s (the average catching up) plus the debounce.

Alternatives: a first-order low-pass filter (equally cheap, but its response to a step depends on the step's size, and a window states its behaviour exactly in a spec); reusing the sustained-current window's 50 ms buckets (possible; the implementation may share the code, but the battery window is its own state).

### D3. Latched warning and restore hysteresis; recovery

```mermaid
stateDiagram-v2
    [*] --> Off: no battery measurement configured
    [*] --> NoBattery: configured
    NoBattery --> Ok: reading at or above 2.0 V per cell
    Ok --> NoBattery: reading below 2.0 V per cell
    Ok --> Low: average below warning for the debounce
    Ok --> Flat: average below shutdown for the debounce
    Low --> Flat: average below shutdown for the debounce
    Low --> Ok: average at or above restore
    Flat --> Ok: average at or above restore, then a clear request
    note right of Flat
        LOW_BATTERY latched: Sleep forced,
        warning raised; a reading below
        2.0 V per cell does not end it
    end note
```

`Off` lasts for the boot. In `Low` and `Flat`, a reading below the no-battery level stops the debounces but keeps the state. A restart returns to the start.

- **The window and both debounces restart** on every reading below the no-battery level and on the tick the body stops running (the supervisor's run state leaving `Running`), and the window holds no full average until it has 1 s of new readings; no threshold is judged until then, while `belowRestore`, the latched warning and the state keep their values through the restart, so a clear during a refill cannot remove `LOW_BATTERY` from a flat pack. The first rule keeps 0 V samples from the time before a pack was plugged in (on USB power) out of the pack's first average, which would otherwise read about half the pack and raise the warning against a full pack. The second keeps samples taken under load out of the rested judgement below, through the average and through a debounce already running: without it, a stop during a sag shorter than the debounce (a series of hops, then an overcurrent trip) would raise the warning at once from the loaded samples, and the latched warning would then refuse every restart until 3.80 V per cell. While the window refills after a stop the gate is pending, so a restart after a stop waits up to 1 s.
- **The guard sees the latched fault.** Its step runs before `protection::step` (it supplies `lowBattery` and `lowBatteryPresent`); its warning, state and start gate are then read with this tick's `LOW_BATTERY` bit, after `protection::step`: the state reads `flat` and `warning` stays raised while the fault is latched, so telemetry never carries fault bit 7 without the flag, and on the tick a clear succeeds at the restore voltage the warning ends and the gate does not refuse, so a new request sent with the clear is not swallowed.

- **The warning latches** until the average reaches the restore voltage. A pack that sags to the warning under load and recovers 0.05 to 0.1 V per cell when the robot stops would otherwise flicker the warning on and off.
- **The fault clears on a clear request once the average reaches the restore voltage.** For `protection::step`, the fault's condition for clearing is "average below the restore voltage", as `OVERCURRENT`'s clearing condition is "current above the trip current". The existing rule (clear request plus condition absent) then applies unchanged. In practice the pack is swapped by unplugging it, which in the v2 chain powers the logic down too: the restart ends the fault and the warning, and the fresh pack starts at `Ok`. Clearing without a restart only happens when USB keeps the Servo 2040 powered through the swap.
- **Not chosen: clearing when the voltage recovers above the shutdown or warning voltage.** The pack's own recovery would clear the fault and the robot would cycle between standing and sitting.
- **Not chosen: a restart as the only recovery.** It adds nothing over the restore rule, and with USB connected through a swap it would force a needless reset.
- **Start gate at the warning voltage (user decision).** The robot refuses to start on a low but usable pack, not only a flat one. With battery protection active and a battery connected, the guard reports the gate open only while its 1 s window has filled, the average is at or above the warning voltage (3.60 V per cell, 7.20 V on 2S) and the warning is not raised; pending while the window fills; refused otherwise. The supervisor starts the body (Initialise, from NotStarted or Stopped) only while the gate is open, besides its existing conditions. The gate only holds a start: it never stops a running body, and waking from a requested Sleep is not a start (the run state stays Running), so a warning while walking leaves the operator free to sit and stand the robot until the shutdown. With no battery connected (below 2.0 V per cell) or protection off, the gate is open, so USB-only bring-up and a lab supply feeding the BEC directly are unaffected.
- **Pending and refused.** A pending gate defers a start as the supply's 500 ms settle does: the request held meanwhile starts the body once the gate opens, so a usable pack at power-up starts on the request made from the first tick. A start that a refused gate actually holds (the body not running, output allowed, the resume gate not waiting and a non-Sleep mode after it: exactly the supervisor's existing start condition) also arms the resume gate with the current request sequence number, as entering bench simulation does: the body then starts only on a new request made since the last refusal. A refused gate never touches the resume gate while the body runs, nor while output is off (an inhibiting fault or the settle holds the start then, not the gate), so a warning raised while walking leaves the operator's requests alone. Without this, a Walk held through a refused start (the handheld repeats it with the same sequence number) would stand the robot by itself the moment a charged pack is fitted with USB keeping the board powered, while the operator's hands are at the XT60. Only a refusal is reported on the console with "charge the battery"; a pending start is not, since the pack may be fine.
- **No debounce at rest.** While the body is not running, output is off and the pack carries only the logic, so its reading is a rested voltage with nothing to ride out. The guard takes the run state as an input and, while the body is not running, raises the warning at once when a full average is below the warning voltage; the window restart on a stop makes that average a rested one. A refused start is therefore always shown, from the tick the window fills, as the warning with "charge the battery". A pack below the shutdown voltage also latches the fault after the debounce, and its display changes to "unplug the battery".
- **3.60 V or 3.80 V for the gate: both, in turn.** The first evaluation after start-up uses 3.60 V: a gate at the restore voltage would refuse packs resting between 3.60 and 3.80 V per cell, roughly 10 to 40 % charged, which the user's decision keys to the warning level as usable. Every later start uses the warning's hysteresis: the gate requires the warning not raised, and the warning, once raised, ends only at 3.80 V. This is what stops a loop. A pack resting at 7.25 V passes at power-up, sags under load, and raises the warning after the debounce while walking; from then on, a restart after any stop is refused until a charged pack reaches 7.60 V, however far the rested pack recovers above 7.20 V. Without the hysteresis the robot could start at 7.21 V, sag, stop on another fault, recover, and start again.
- **Across restarts.** RAM state is lost on a restart, so a pack resting just above 7.20 V passes again after a power cycle and walks until the warning, then on until the shutdown at 3.50 V under load. Each such run needs the operator to power-cycle the robot, drains the pack further, and ends at the same cut-off; the pack's rested voltage falls with each run until it is below 7.20 V and refused. The risk this change exists for, a pack left plugged in for hours, is unaffected.
- **Cost.** The first start after power-up, or after a battery appears, waits for the 1 s window instead of only the 500 ms supply settle; a restart after a stop waits for the window to refill (up to 1 s), since it restarts when the body stops.

### D4. The low-battery fault forces Sleep and does not inhibit; its place among the faults

`LOW_BATTERY = 1u << 7` is a Sleep-forcing fault, not in `INHIBITING_FAULTS`: the body sits down through Sleep (fold, then output off), keeping its run state, and nothing drops onto the frame. This is the brief's "sit down and output stops", and the undervoltage fault's behaviour.

Interactions:
- **Supervisor and resume gate:** unchanged. While the fault is latched every command is Sleep; after the clear the body wakes through the normal Sleep path on a new request.
- **Undervoltage and brown-out:** at 3.50 V per cell the pack (7.0 V) is still above the BEC's dropout, so the low-battery fault normally comes first and the servo supply limits stay as a backstop. If a nearly empty pack sags far enough to make the BEC drop out, `UNDERVOLTAGE` (Sleep) or `BROWNOUT` (output cut, body stopped) latch as today, beside `LOW_BATTERY`. Each needs its own condition gone before it clears.
- **Sustained current and overcurrent:** independent; a heavy load that sags the pack can also latch them, as today.
- **Emergency stop and bench simulation:** independent bits. The simulation supply fault keeps its priority.
- **LEDs:** violet (`{160, 0, 255}`) alternating with red on all six, as every fault. Violet is also Ripple's gait colour and the simulating overlay on LED 5, neither of which alternates with red on all six LEDs, so the fault stays distinct. Brown-out's magenta (`{255, 0, 255}`) is the nearest fault colour; when both latch the low-battery fault wins (below), and the console and the front-ends name each fault. In `FAULT_COLOURS` it goes after the simulation supply fault and the emergency stop and before the others: the operator's own stop stays recognisable, and when a flat pack also causes a brown-out or an undervoltage, the action the LEDs prompt is the right one, to unplug the battery.
- **Console:** `fault latched: low battery (6.98 V, 3.49 V/cell): unplug the battery` once, with the averaged pack voltage, in place of the generic current and voltage pair, which describe the servo supply. The warning logs `battery low: 7.18 V (3.59 V/cell)` when raised and `battery restored: ...` when it ends.

### D5. `protection/battery_guard`, beside `protection`

A new hardware-free unit, `core/protection/battery_guard.{h,cpp}`, holds the battery state of D3: the configuration (cells, the three per-cell voltages, the debounce; or none), the 1 s window, the two debounce timers and the latched warning. Each tick, `robot_tick` steps it with the battery reading from `telemetry-v5`, the time, and whether the body is running (the supervisor's run state from the previous tick), before `protection::step`; the warning, state and gate are read after it with this tick's `LOW_BATTERY` bit (D3). Its result gives:
- `shutdown`: the shutdown debounce has completed (latch request);
- the start gate of D3 (open while protection is off or no battery is connected; otherwise pending while the 1 s window fills, open once it has filled with an average at or above the warning voltage and the warning is not raised, refused otherwise), which `robot_tick` passes to `protection::supervise` as a new argument, defaulting to open: it holds the start condition, and a start it refuses arms the resume gate (only while the body is not running);
- `belowRestore`: the condition for clearing;
- `warning`, `state` (off, no battery, ok, low, flat) and the averaged voltage, for telemetry, the status line and the log.

`protection::step` gains two booleans after `simulationSupply`, as that one was added: `lowBattery` latches `LOW_BATTERY` and `lowBatteryPresent` keeps its condition present for clearing. The guard sets `warning` while `LOW_BATTERY` is latched as well. `protection.cpp` changes only in `presentConditions` and the latch mask. The guard is a separate unit because its time base, window and states are its own and it has no use for the servo readings; folding it into `protection::State` would grow a struct that already carries a 201-slot window. Alternative rejected: a front-end or the bridge judging the voltage, which would leave a robot on USB, or with a lost link, unprotected.

The guard takes the voltage and its availability from `robot_tick::Inputs::battery`.

### D6. Configuration

`power_limits.h` and `power_limits.example.h` gain, active, beside the divider configuration (which stays commented out in both; `power_limits.h` gains the commented block that the example already has):

```c
#define SPOODER_BATTERY_CELLS 2
#define SPOODER_BATTERY_WARN_CELL_V 3.60f     // 1 s average below this for the debounce: warning
#define SPOODER_BATTERY_SHUTDOWN_CELL_V 3.50f // likewise: low-battery fault, Sleep
#define SPOODER_BATTERY_RESTORE_CELL_V 3.80f  // the warning ends and the fault may clear only at or above this
#define SPOODER_BATTERY_DEBOUNCE_MS 5000u
```

The limits are defined in every build, with or without the divider: the firmware ignores them without one, the virtual robot (which always simulates a measurement, D9) uses them, and their checks compile in every standing build (`mise run build`, the virtual robot's build in `mise run e2e`), not only in a one-off build with the divider enabled. `config.h` builds a `protection::BatteryLimits` (or "none" when the divider is not configured) and checks, with `#error` and `static_assert`: all five present when the divider is; whenever they are defined, `3.0 ≤ shutdown < warning < restore ≤ 4.2`; cells from 1 to 4 and `cells × 4.2 V` within the divider's full scale (so 4S is refused with the specified divider); debounce from 1 s to 30 s. The comment in `power_limits.h` that tells the operator to keep a separate cut-off on the pack "until battery sensing exists" is updated: with a divider fitted, the robot now guards the pack under load, but it cannot stop the drain of the logic, and an external alarm remains a reasonable second guard.

### D7. Telemetry: fault bit 7 and `TELEMETRY_BATTERY_LOW`, bit 7

`protocol.h` gains `TELEMETRY_BATTERY_LOW = 1u << 7` (set while the warning is raised, so also while the fault is latched); Go gains `TelemetryBatteryLow` and `FaultLowBattery`. No version bump: the layout is unchanged, a version 5 front-end without this change names fault bit 7 by number (the desktop's `FaultNames` and the bridge strip already do), and the flag is only a warning. The battery voltage itself is `telemetry-v5`'s field. A golden vector `telemetry_low_battery` (fault bit 7, the flag, a pack voltage of 6.98 V) is added to `test/golden/protocol_v5.txt`, and the Go decoders' golden tests read it.

The flags byte is then full. A later flag needs a new field and a protocol version change; this is the trade-off of not bumping now.

Alternative rejected: carrying the battery limits in the diagnostics frame so that front-ends could judge the voltage themselves. That changes the frame layout (a protocol version), and duplicates the robot's decision.

### D8. Front-ends

- **Bridge** (`core/status/status_screen`): strip names `LOW BATT - CHARGE` (warning tone, only while `LOW_BATTERY` is not latched) and `BATTERY FLAT - UNPLUG` (fault tone) for bit 7. `faultName` gives `flat batt` for the drive page's fault text. Where the screen shows the battery reading (the drive page's sensor readings, under `telemetry-v5`), an absent measurement reads `BATT OFF` (Open Question 1). Both names fit the 240 px T-Display strip in `stripFits`; the 320 px layout of `waveshare-bridge` has more room. `mise run bridge-screenshots` re-renders the images if a default page changes.
- **Setup portal** (`firmware/bridge/main/portal_page.h`): `FAULTS` is indexed by bit, so bit 7's name `low battery` needs bit 6's entry too (`sim supply`, missing today and shown as `0x40`); both are added so the index stays right.
- **Desktop** (`desktop/internal/session`, `desktop/internal/ui`): `FaultLowBattery` named `low battery: unplug the battery`; `Snapshot` gains the battery state; `bannerSpecs` gains an alarm banner `Battery flat: unplug the battery` while the fault is latched and a warning banner `Battery low: charge the battery` while only the flag is set; the header's supply area shows `Battery protection off` when the measurement is absent. The console (`spooder-monitor --frames`) and the WiFi drive probe name the fault through `FaultNames`. The console's `--telemetry-every` throttle is unchanged (robot-console: Frame view): a newly latched fault already forces a line, and the warning's raised and ended lines arrive in the robot's debug text.
- **Handheld** (`desktop/handheld`): the screen model gains the battery state from the flag, the fault bit and `telemetry-v5`'s battery availability bit; the drive view shows `BATTERY LOW - CHARGE IT` in the warning colour, `BATTERY FLAT - UNPLUG IT` across both pages in the fault colour, and `BATT OFF` beside the battery reading when absent. The fault tone already plays for any newly latched fault other than the emergency stop (`feedback.FaultLatched`), so the shutdown is heard with no change to the tone requirement.

### D9. Bench simulation and the virtual robot

- **Bench simulation** keeps the battery reading real (spec: Battery in bench simulation). The bench model stands in for the servo supply because that supply is absent by definition; the pack is either really there (servos switched off at the KCD4 in the v2 chain) or not, and in both cases the real reading is the truthful one. With no pack it reads no battery and the check is idle. `bench_model` is unchanged.
- **The virtual robot** gains a simulated pack: a `battery <volts>` command and `battery absent` (the measurement reported unavailable, as a build without a divider), starting at a charged pack for its configured cells (8.2 V for 2S). `telemetry-v5` changes only the virtual robot's stepped timing, so the command is this change's. The virtual robot builds against `power_limits.h` by default, which configures no divider, and its simulated pack is not an ADC reading: it uses the build's battery limits whether or not the divider is configured, and its build fails, naming them, when its power limits file lacks them. One source of defaults: the limits files. Not chosen: enabling the divider in `power_limits.example.h` for the virtual robot's sake, which would make a v1 robot built from a copy of the example read a floating A2 as a pack (about 1 V reads as 4.2 V, above the no-battery level), raise the warning at rest and refuse every start.

## Implementation Assumptions

Decisions taken while implementing, where the artefacts above leave a detail open:

- **Group 1, the window's arithmetic.** The guard's 1 s window holds 50 ms buckets (as protection's sustained-current window) of the voltage integrated over time in mV·ms, in integers, and the average and the thresholds (cells times the per-cell voltage) are compared in whole mV. A pack held exactly at a threshold (7.60 V on 2S) therefore reads exactly at it, not a float rounding below it. A reading is clamped to 0 to 60 V (NaN reads 0 V) before conversion.
- **Group 1, the restarting reading.** The reading that restarts the window (one below the no-battery level, an unavailable one, or the one on the tick the body stops) is not added to it, and the first reading after power-up carries no time. The window counts as full once 1000 ms of readings after the restart have been added: 50 readings at the 20 ms tick, so the gate opens 1 s after a stop and on the 51st tick after power-up. One reading stands for at most 50 ms, so after a stall of the loop a single reading cannot fill the window: it needs at least 20 readings.
- **Group 1, an unavailable reading while configured.** With the limits configured, a reading reported unavailable (the virtual robot's `battery absent`, D9) is treated as one below the no-battery level (the window and debounces restart, the gate is open, the warning and `belowRestore` are kept), except that the state reads off rather than no battery.
- **Group 1, `shutdown`.** The guard reports `shutdown` on every tick while the shutdown debounce has completed and the average stays below the shutdown voltage, not only on the first; `protection::step` latches on each and reports it newly latched once. A `lowBattery` request also counts as the fault's condition present, so a clear on the same tick cannot remove it.
- **Group 1, the supervisor's refusal.** `Decision` gains `startRefused`, true on the tick the battery gate refuses a start (and arms the resume gate), for the refused-start report of task 2.2. `resume_gate` gains `armResumeGate`, which the supervisor calls on a refusal and `resumeGate` on a fault latch, so the resume gate's state is written only in its own unit.
- **Group 2, the limits in `config.h`.** `config::BATTERY_PACK_LIMITS` exists whenever all five battery limits are defined (the virtual robot's source for task 3.2), and `config::BATTERY_LIMITS` is that with the divider configured and `NO_BATTERY_LIMITS` without it (the firmware's). A file that defines only some of the five fails, naming all five; a file without the divider and without any of them still builds, so an older limits file for a v1 robot keeps working. The divider's full scale is the RP2040 ADC's 3.3 V reference over the divider ratio.
- **Group 2, the virtual robot until task 3.2.** It passes `config::BATTERY_LIMITS` (off: the tracked `power_limits.h` configures no divider, and its battery reads absent), so it logs battery protection off; task 3.2 switches it to `BATTERY_PACK_LIMITS` with its simulated pack.
- **Group 2, the console lines.** Start-up: `battery protection off: no battery measurement`, or `battery protection: 2 cells; warning 7.20 V, shutdown 7.00 V, restore 7.60 V`. The warning lines follow the warning as telemetry reports it (raised also while the fault is latched): `battery low: 7.10 V (3.55 V/cell): charge the battery` (the spec asks for the instruction with it) and `battery restored: 7.70 V (3.85 V/cell)`, the voltages left out when the window holds no average. A refused start: `start refused: battery 7.10 V (3.55 V/cell): charge the battery`; each refusal is a new attempt (a refusal arms the resume gate), so the report is rate-limited only: at most one per `BATTERY_REFUSAL_REPORT_MS` (1 s) from the last report, later attempts within the second not reported. The status line ends with `; battery off`, `; battery 0.02 V, no battery` or `; battery 7.42 V (avg 7.40 V), ok` (before `; SIMULATION`); `MAX_LOG_LINE` grows from 160 to 192 so the longest status line is not cut.
- **Group 2, "starts on the first tick after" the window fills** (task 2.2, 7.4 V) is read as the tick on which the window completes (the 51st), since the gate opens on that tick's status, as the emergency stop case's "starts on the tick it completes" says.
- **Group 3, the golden vector.** `telemetry_low_battery` is a frame after the shutdown has folded the body: Sleep, output off, the battery available at 6.98 V, fault bit 7 and the flag with the bridge in control. Until group 5 names the fault, the console's decode of it reads `fault bit 7`.
- **Group 3, the simulated pack.** A charged pack is 4.1 V per cell (8.2 V for 2S, as D9). `battery <volts>` accepts any value from 0 V (the guard clamps a reading to 0 to 60 V); `battery absent` reports the measurement unavailable. The `status` command's answer ends with `battery=<volts>` or `battery=absent`. The virtual robot passes `config::BATTERY_PACK_LIMITS` and, without `SPOODER_HAS_BATTERY_LIMITS`, fails with its own `#error` naming the five limits; `test_battery_config.py` compiles its `main.cpp` against both limits files and against one without the limits, so the check runs in `mise run test`.
- **Group 3, the virtual robot's scenarios in robot time.** `desktop/e2e/battery_test.go` runs them against a `--stepped` virtual robot, sending its own command frames on the USB terminal every 5 ticks (under the 200 ms link gap): no latch 250 ticks after `battery 6.9` (the debounce alone is 5 s) and the fault, the flag and Sleep at 300 ticks; then `battery 8.0`, a clear, the body asleep until a new request; then `battery absent`.
- **Group 4, the battery's place on the strip.** The battery's word (`BATTERY FLAT - UNPLUG` or `LOW BATT - CHARGE`, never both) goes right after `E-STOP` and before the other faults, not in bit order, so the instruction is never the word the strip cuts when many faults are latched (`E-STOP  BATTERY FLAT - UNPLUG` takes 29 of the line's 37 characters). Its 21 characters would make the strip's greedy layout (each word on the current line while it fits, never back) cut a later fault that a different split of the words between the two lines keeps whole (the e-stop, the battery and four supply faults; Codex review of group 4), which breaks the requirement to name every latched fault. The strip therefore keeps the greedy layout when it fits, otherwise takes the first split that keeps every word whole (each line in priority order, the first word on the first line; at most 12 words, 2^11 splits, searched), and falls back to the greedy layout with the last word cut only when no split fits. The switch notice is placed whenever some split fits it. The strip's tone follows its words as before: the warning alone is the warning tone, any fault or a source conflict beside it the fault tone. Neither is shown from stale telemetry (the strip then reads `LINK LOST`).
- **Group 4, `BATT OFF`.** The sensor line has one tone, so `BATT OFF` takes the line's tone (normal) and leads it as the voltage does (`BATT OFF TOF 123MM ...`, 36 characters at the widest); the line stays empty while the link is lost. The bridge's screenshots set `SENSOR_BATTERY`, so no default page changes.

## Risks / Trade-offs

- [The pack sag is estimated, not measured] → the defaults err towards early shutdown; task 7.2 measures the sag while walking with `telemetry-v5`'s window minimum and adjusts the build configuration.
- [The divider and the ADC read high or low: the RP2040's ADC reference and gain error can reach about 1 %, 0.07 V at 7 V, 0.035 V per cell; `telemetry-v5`'s own scenario allows 2 %, 0.07 V per cell, most of the 0.1 V gap between the warning and the shutdown] → task 7.1 checks the reading to 0.05 V per cell, tighter than `telemetry-v5`'s 2 %, at several voltages; the divider ratio is configuration and can be trimmed.
- [A broken divider (open bottom resistor) reads high and hides a flat pack; an open top resistor reads 0 V, which looks like no battery] → the servo supply's undervoltage and brown-out limits remain the backstop; the status line and the front-ends show the battery voltage, so a pack reading `no battery` while the robot walks is visible. A plausibility check (servo output on while no battery is read) is left as an open question.
- [A pack resting just above the warning voltage passes the start gate at power-up and walks until the warning and then the shutdown] → within a boot the latched warning refuses every later start until 7.60 V (D3); across power cycles each run ends at the same cut-off and drains the pack towards refusal.
- [The gate refuses packs between 3.60 and 3.80 V per cell after a warning in the same boot, though a fresh boot would accept them] → intended: it is the hysteresis that prevents a start-stop loop; a power cycle re-evaluates at 3.60 V.
- [The gate's rested reading is taken with the logic's few hundred mA drawn, the warning while running under the servo load] → the rested reading is the higher of the two by the load sag (about 0.05 V per cell, D1), so a pack that passes the gate may raise the warning soon after starting; task 7.2's sag measurement covers this.
- [The first start after power-up, after a pack is connected, and a restart after a stop wait for the 1 s battery window] → about 0.5 s longer than today's supply settle at power-up, up to 1 s on a restart; only with protection active and a battery connected.
- [The flags byte is full after bit 7] → stated in D7; the next flag comes with a protocol version change.
- [The operator ignores the instruction and leaves the pack plugged in] → nothing in the robot can prevent the drain; the instruction is on every front-end and the LEDs keep flashing. The user documentation repeats it.

## Migration Plan

1. Land after `telemetry-v5` (Sequencing below).
2. Flash the robot to get the protection; flash the bridge and rebuild the calibrator and the handheld for the names, the warning and the instruction. Mixed versions are safe: a front-end without this change shows the fault by number and does not show the warning.
3. v1 hardware has no divider: the robot reports battery protection off and behaves as today. A robot with the divider needs `power_limits.h` updated with the battery limits, or its build fails with a message naming them.
4. Rollback: build without the divider configuration (the protection is then off), or revert the change; no protocol version is involved.

## Sequencing

- **`telemetry-v5`** is implemented (the battery reading, its divider configuration and absent state, protocol version 5 and `test/golden/protocol_v5.txt`) but not yet archived; this change archives after it.
- `add-handheld-controller`, `add-bench-simulation` and the changes that modified their capabilities are archived: `openspec/specs/handheld-controller` and `openspec/specs/bench-simulation` exist, and this change adds to them.
- **`handheld-session-log`** (v2 #3) touches the handheld's screens; no requirement overlaps, but whichever lands second rebases the drive view.
- **`waveshare-bridge`** (v2 #4) rewrites the bridge screen's layout: whichever lands second carries the strip names and `BATT OFF` into the other's layout.
- **`electronics-mount-v2`** (v2 #6) places the divider; this change does not depend on it, but the on-board tasks of group 7 need a robot with the divider fitted (on the bench, a divider on a breadboard between the pack and A2 / GND on J6 will do).
- **`add-body-sensing`** (suspended) uses other bits of `sensorsAvailable`, not the flags or fault bits, and its IMU interrupt has moved from GPIO28 to GPIO19, so the divider on A2 does not clash with it.

## Open Questions

1. **The bridge's battery display** (settled). `status_screen`'s sensor line shows `BAT` with the voltage only while `SENSOR_BATTERY` is set and omits it otherwise, so this change adds `BATT OFF` there while it is clear (D8).
2. **Telemetry flag bit 7** (settled). The implemented `telemetry-v5` leaves it free (`TELEMETRY_BODY_STOPPED` is bit 6) and reports availability through `SENSOR_BATTERY`.
3. **A warning tone on the handheld.** The shutdown already sounds the fault tone. A tone for the warning would modify the handheld's tone requirement (from the archived `handheld-observations`); left out until the user wants it.
4. **A plausibility check on the divider.** Servo current drawn while the battery reads `no battery` points to an open divider or a wiring fault. Worth a warning once the v2 power chain is built and the case is seen to happen.
5. **The default thresholds** are reasoned from 2S practice and estimated sag (D1). If the on-board measurement (task 7.2) finds a larger sag, new defaults follow as a separate, reviewed change to power-protection: Battery limits and the limits files.
