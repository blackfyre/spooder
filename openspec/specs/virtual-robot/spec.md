# virtual-robot Specification

## Purpose
A host program that runs the robot's own control logic and speaks the link protocol over pseudo-terminals, so front-ends can be exercised end to end without the Servo 2040.

## Requirements

### Requirement: The robot's own logic
The virtual robot SHALL run the same control tick as the robot firmware, compiled from the same source: link decoding and arbitration, power protection, the supervisor, calibration guards, reports and rate limit, the body state machine and kinematics, the status LED state and telemetry. It SHALL NOT reimplement any of these. Only the hardware is simulated: the servo outputs, the supply readings and the terminals.

#### Scenario: Same behaviour as the board
- **WHEN** a front-end sends the same frames to the virtual robot as to the Servo 2040, with the same supply readings
- **THEN** the virtual robot answers with the same telemetry, calibration reports and debug text, in the same order

### Requirement: USB terminal
The virtual robot SHALL open a pseudo-terminal that stands for the robot's USB port, print its path on start, and on request keep a symbolic link to it at a given path. Link frames and debug text SHALL share the terminal as on the board: each frame whole, text as printable ASCII lines, neither inside the other. While no program has the terminal open, output SHALL be dropped, as the board drops output without a USB host. Pulling the USB cable SHALL be simulable: the terminal closes (its link removed), and replugging opens a new one at the same link path.

#### Scenario: Calibrator connects
- **WHEN** the desktop calibrator opens the terminal's link path
- **THEN** it shows the robot's debug log and live telemetry, as with the Servo 2040

#### Scenario: Unplug and replug
- **WHEN** the operator unplugs and then replugs the virtual USB cable
- **THEN** the calibrator reports the connection lost, then reconnects through the same link path

### Requirement: Bridge terminal and simulated bridge
On request the virtual robot SHALL open a second pseudo-terminal for the bridge link (UART1). Without it, a simulated bridge MAY feed command frames into the bridge link's decoder: with or without a connected gamepad, and with or without the e-stop signalled. Its frames SHALL go through the same decoder and receiver as frames from a terminal.

#### Scenario: E-stop from the simulated bridge
- **WHEN** the operator signals the e-stop on the simulated bridge
- **THEN** the robot latches EMERGENCY_STOP within one tick and output goes off, whichever link is in control

#### Scenario: Gamepad on both links
- **WHEN** the simulated bridge reports a connected gamepad while the calibrator is in control
- **THEN** the robot reports a source conflict and sleeps

### Requirement: Timing modes
The virtual robot SHALL tick every 20 ms of virtual time. In real time it SHALL pace ticks to 20 ms of wall-clock time; with a speed factor it SHALL pace them that many times faster; in stepped mode it SHALL tick only when told to, a given number of ticks at once. Robot time SHALL be the virtual time in every mode.

#### Scenario: Stepped
- **WHEN** the virtual robot runs stepped and is told to step 5 ticks
- **THEN** robot time advances by exactly 100 ms and one telemetry frame is sent per link

### Requirement: Simulated supply and current
The supply voltage SHALL be settable. The current SHALL be simulated from the servo outputs: zero with output off, an idle draw per powered servo, and a draw that grows with the pulse change per tick, scaled by a settable load factor. A fixed current MAY be set instead, until the simulation is restored. Protection SHALL see these readings exactly as it sees the board's.

#### Scenario: Overvoltage
- **WHEN** the supply is set above the configured maximum voltage
- **THEN** protection latches OVERVOLTAGE, output goes off, and telemetry reports the fault

#### Scenario: Current grows with motion
- **WHEN** the body moves its legs with output on
- **THEN** the simulated current rises above the idle draw, and with a high enough load factor protection trips

### Requirement: Control commands and observation
The virtual robot SHALL read line commands on standard input: at least the supply voltage, a fixed or simulated current, the load factor, the simulated bridge (off, present, gamepad, e-stop), unplug and plug, stepping, and quit. It SHALL answer each command on standard output, and SHALL report on standard output, with the robot time, each change of the applied calibration and of the servo output state, so tests can check what the hardware would have done.

#### Scenario: Applied calibration follows at the rate limit
- **WHEN** a calibration change is accepted
- **THEN** the virtual robot reports the applied value moving towards it by at most 60° per second through the joint's calibration, until it arrives

### Requirement: Virtual bridge in WiFi drive
On request the virtual robot SHALL run a virtual bridge in WiFi drive in place of the bridge terminal and the simulated bridge: it SHALL listen for UDP datagrams on a given address and port (default 127.0.0.1:52040), apply to them the bridge's own WiFi drive rules, compiled from the same source as the bridge firmware (datagram validation, the rate limit, the single-handheld lock, the sequence rule, liveness, counter translation, Sleep until a session's first mode request, and the e-stop flag), and feed one command frame per tick into the bridge link's decoder, built from the resulting desired state as the bridge builds it. It SHALL keep its receive backlog smaller than the datagrams it reads in one tick and read them in that tick, so that none is taken in a later tick than the one it arrived in, and its work per tick SHALL stay bounded however fast a sender sends. It SHALL send every frame the robot sends on the bridge link to the locked handheld, one frame per datagram, byte for byte, and nothing while no session is live. The `estop` command SHALL act as the bridge's GPIO35 button, ORed with the handheld's flag. It SHALL report each session start and end on standard output, with the robot time, and with each end the session's longest wall-clock interval between tick starts. It SHALL run only in real time, since the handheld's timing is wall-clock time.

#### Scenario: Handheld drives the virtual robot
- **WHEN** a program sends valid command frames at 50 Hz to the virtual bridge and changes the mode request to Stand
- **THEN** the virtual robot stands, and the program receives the robot's telemetry, pose and diagnostics frames from the virtual bridge's port

#### Scenario: Session starts in Sleep
- **WHEN** a program's first datagrams request Walk with no change of the mode-request counter
- **THEN** the robot stays in Sleep until the counter changes

#### Scenario: Handheld goes quiet
- **WHEN** the program stops sending for more than 150 ms
- **THEN** the virtual robot reports the session's end, the robot sleeps with no controller, and no more frames are sent to the program

#### Scenario: Flood then silence
- **WHEN** a program sends 500 valid datagrams at once and then stops
- **THEN** the virtual bridge takes at most 8 of them per 20 ms window, and the virtual robot reports the session's end within 190 ms of the last datagram

#### Scenario: Sustained flood
- **WHEN** the locked handheld sends valid datagrams as fast as it can for 1 s
- **THEN** the session's end reports no interval between tick starts longer than 40 ms, and the handheld keeps receiving telemetry at about 10 frames a second

#### Scenario: Second handheld
- **WHEN** a second program sends valid frames from another port while the first one's session is live
- **THEN** its frames are ignored and it receives nothing

#### Scenario: Not with a speed factor
- **WHEN** the virtual bridge is requested together with stepped mode or a speed factor
- **THEN** the virtual robot refuses to start and says why
