## MODIFIED Requirements

### Requirement: Frame view
With `--frames` the monitor SHALL also print one line per decoded frame, in stream order with the text and timestamped the same way:
- telemetry: the sequence number; body mode and gait by name; output on or off; supply voltage and current, with the window's lowest voltage and highest current; faults by name (or none); the robot's valid and discarded frame counts; the operator source from the flags (none, bridge, USB or conflict); and the sensor readings, the battery voltage among them, when their availability bits are set;
- calibration report: sequence number, last request id, the result by name (accepted, clamped, rejected, none yet), and the number of reversed joints;
- any other frame type: its type name, sequence number and fields.

The monitor SHALL report each increase of the rejected-candidate count on its own line, before the next text or frame line it prints, or at the latest when the connection ends or the monitor exits. `--telemetry-every N` (N ≥ 1, default 1) SHALL print only every Nth telemetry frame. A telemetry frame whose mode, gait, output, faults or source differs from the last one printed SHALL always be printed. Without `--frames` no frame lines SHALL be printed. On exit the monitor SHALL print the totals: frames by type, rejected candidates and stray 0xA5 bytes.

#### Scenario: Telemetry line
- **WHEN** `--frames` is given, and the robot sends telemetry in Calibrate with output on, 6.012 V and 1.350 A, a window lowest of 5.920 V and highest of 2.400 A, no faults and USB in control
- **THEN** one line names Calibrate, the gait and output on. It shows 6.01 V and 1.35 A, the lowest 5.92 V and the highest 2.40 A, no faults, the link counts and source USB.

#### Scenario: Battery reading
- **WHEN** `--frames` is given and telemetry reports a battery voltage of 7.40 V as available
- **THEN** the telemetry line shows the battery voltage 7.40 V, and a frame with the reading unavailable shows none

#### Scenario: Throttled telemetry
- **WHEN** `--frames --telemetry-every 10` is given and twenty identical telemetry frames arrive
- **THEN** two telemetry lines are printed (the first and the eleventh)

#### Scenario: Fault appears while throttled
- **WHEN** a telemetry frame between two throttled lines reports a new fault
- **THEN** that frame is printed at once, naming the fault

#### Scenario: Rejected frame
- **WHEN** a frame with a bad CRC or an unknown version arrives
- **THEN** a line reports the rejection with the running count, and the following valid frame is still decoded
