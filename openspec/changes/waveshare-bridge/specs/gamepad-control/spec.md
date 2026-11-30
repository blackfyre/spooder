## MODIFIED Requirements

### Requirement: Stick modes
The gamepad mapping SHALL offer two stick modes, steer and crab, toggled by `b` (one toggle per press) and kept across a controller reconnect like the other settings. Steer SHALL be the default. This requirement supersedes the stick rows of the input mapping table.
- In steer mode, left stick Y SHALL set the forward or backward translate, left stick X SHALL steer, and the translate's sideways part SHALL be zero. While the left stick points backward by more than 10 %, the robot SHALL reverse and steering SHALL be mirrored as a car's is: steering left while reversing turns the body clockwise. Between 0 and 10 % backward there SHALL be no reverse and no mirroring, so that a stick held sideways turns the body on the spot without flipping direction.
- In crab mode, the left stick SHALL set the translate vector and the right stick X the rotate amount, as before.
- In both modes, right stick X SHALL add to the rotate amount, and the sum SHALL be clamped to −100..100. A stick pushed right SHALL turn the body clockwise, and left anticlockwise.

#### Scenario: Steering while walking
- **WHEN** steer mode is on and the left stick points forward and to the left
- **THEN** the desired state carries a forward translate with no sideways part and a rotate amount that turns the body anticlockwise

#### Scenario: Steering while reversing
- **WHEN** steer mode is on and the left stick points backward and to the left
- **THEN** the desired state carries a backward translate and a rotate amount that turns the body clockwise

#### Scenario: Crab mode keeps the old layout
- **WHEN** crab mode is on and the left stick points to the right
- **THEN** the desired state carries a sideways translate and no rotation

### Requirement: Input mapping
The gamepad mapping SHALL map gamepad input to the desired movement state as follows. It is the reference the handheld follows (handheld-controller: input mapping), kept equal to the handheld's own mapping by a check that both implementations pass over one set of steps. Button names are Bluepad32's, kept as the mapping's names.

| Input | Effect |
|---|---|
| Left stick | Translate vector, scaled to −100..100 per axis, magnitude clamped to 100 |
| Right stick X | Rotate amount, −100..100; right stick Y unused |
| `miscHome` (press) | Toggle requested mode between Stand and Walk. While Sleep is requested, switch the mode Sleep returns to and keep Sleep requested. While Calibrate is requested, leave it for Stand |
| `y` (press) | Toggle Sleep. Leaving Sleep returns to Stand or Walk, whichever Sleep was entered from; Sleep entered from Calibrate returns to Stand |
| `miscBack` + `miscHome` held 1 s | Toggle Calibrate, also from Sleep. Leaving it returns to Stand |
| `r1` / `l1` (press) | Next / previous gait, wrapping around |
| D-pad up / down (press) | Body height +10 / −10, within 0..100 |
| D-pad right / left (press) | Speed +10 / −10, within 0..100 |
| `x` (press) | Toggle stride mode between dynamic and fixed |
| `thumbL` + `thumbR` held 1 s | Fault-clear request |

Toggles and steps SHALL act once per press. Holding a button SHALL NOT repeat it.

At start-up the selected gait SHALL be Wave. The gaits SHALL be selected in the order Tri, Wave, Ripple, Bi, Quad, Hop.

#### Scenario: Gait selection wraps
- **WHEN** the last gait is selected and `r1` is pressed
- **THEN** the first gait is selected

#### Scenario: Wave at start-up
- **WHEN** the mapping starts and a controller connects
- **THEN** the gait in the desired state is Wave, and one `l1` press selects Tri

#### Scenario: Calibrate needs a deliberate hold
- **WHEN** `miscBack` and `miscHome` are pressed together and released after 0.5 s
- **THEN** Calibrate is not toggled

#### Scenario: Sleep returns to Walk
- **WHEN** Walk is requested, `y` is pressed and then pressed again
- **THEN** Sleep is requested after the first press and Walk after the second, and the mode-request counter has advanced by two

#### Scenario: Sleep from Calibrate returns to Stand
- **WHEN** Calibrate is requested, `y` is pressed and then pressed again
- **THEN** Sleep is requested after the first press and Stand after the second

#### Scenario: miscHome while sleeping
- **WHEN** Sleep was entered from Stand, `miscHome` is pressed and then `y` is pressed
- **THEN** Sleep is still requested after `miscHome`, with the mode-request counter advanced by one, and Walk is requested after `y`

#### Scenario: Calibrate hold completes with y pressed
- **WHEN** Stand is requested and `y` is pressed at the moment the `miscBack` + `miscHome` hold reaches 1 s
- **THEN** Calibrate is entered and then left for Sleep, so Sleep is requested, the mode-request counter has advanced by two, and a further `y` press requests Stand

#### Scenario: Mapping and handheld kept equal
- **WHEN** the gamepad mapping or the handheld's mapping changes what a step of the shared golden steps produces without the other
- **THEN** a host test fails

### Requirement: Stick dead zone
The gamepad mapping SHALL report stick deflections within a radial dead zone of 8 % of full scale as zero. Outside the dead zone, output SHALL rise continuously from zero, with no jump at the edge.

#### Scenario: Drifting stick
- **WHEN** the left stick rests at 5 % deflection
- **THEN** the translate vector is zero

#### Scenario: Continuous beyond the dead zone
- **WHEN** the left stick moves from 7 % to 10 % deflection
- **THEN** the translate magnitude rises from zero without a step

### Requirement: Gesture layer
While L2 is held, the gamepad mapping SHALL map `a`, `b`, `x`, `y` and R2 to gesture requests (say hi, wiggle, dance, attack and ball, in that order), one request per press, and SHALL suppress those buttons' normal functions. Releasing L2 SHALL restore them.

#### Scenario: Wiggle on the layer
- **WHEN** L2 is held and `b` is pressed
- **THEN** one wiggle request is made and the stick mode is not toggled

### Requirement: Controller connection
While the mapping's controller is not connected, the gamepad mapping SHALL request Sleep with zero translate and rotate, and report that no controller is connected. When the controller connects, the requested mode SHALL start as Stand, and the height, speed, gait and stride settings SHALL be kept from before. Both implementations of the mapping SHALL pass the shared golden steps for it.

#### Scenario: Gamepad disconnects while walking
- **WHEN** the controller disconnects while the requested mode is Walk
- **THEN** the desired state requests Sleep with zero input and reports no controller connected

#### Scenario: Reconnect
- **WHEN** the controller reconnects
- **THEN** the requested mode is Stand and the previous height, speed, gait and stride are kept

## REMOVED Requirements

### Requirement: Supported controllers
**Reason**: Bluetooth drive and Bluepad32 are removed from the bridge; the TrimUI handheld, in WiFi drive, replaces the Bluetooth gamepad.
**Migration**: Drive the robot with the handheld (`Spooder.pak`) through the bridge's WiFi drive, or with the desktop calibrator on USB. A Bluetooth gamepad needs the v1.0.0 bridge firmware on a TTGO T-Display.

### Requirement: Bridge emergency-stop button
**Reason**: The bridge's e-stop button is not carried over to the Waveshare board: the handheld's emergency stop stops the robot while it is driven, and the battery's XT60 plug at the robot cuts all power (and, once `electronics-mount-v2` is fitted, its servo power switch cuts the servos).
**Migration**: Stop the robot with the handheld's emergency stop (Select + Start), the USB link's emergency stop, or by pulling the battery's XT60 plug (the servo power switch, once `electronics-mount-v2` is fitted).

### Requirement: Rumble feedback
**Reason**: It rumbled the Bluetooth gamepad, which is no longer supported. The handheld's sound feedback (handheld-controller: sound feedback) gives the operator the same events.
**Migration**: None.
