# Screenshots

## The desktop calibrator

All taken against the virtual robot, in the calibrator's dark or light look (following your system's).

<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/calibrator-light.png">
  <img alt="The desktop calibrator in Calibrate: the joint table, with coxa offsets shown from the servo centre, and the legs pane drawing leg 1 and all six legs from above" src="images/calibrator-dark.png">
</picture>

*Calibrate: the joint table, with coxa offsets shown from the servo centre, and the legs pane.*

<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/walking-legs-light.png">
  <img alt="The calibrator in control, walking forward in the tri gait from the keyboard: the status strip, the key hints and the legs pane drawing leg 1 mid-stride" src="images/walking-legs-dark.png">
</picture>

*Driving from the keyboard: walking forward in the tri gait, the legs pane following the reported pose.*

<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/four-views-light.png">
  <img alt="The four-view window: the robot mid-stride from the top, isometrically from the front left, from the front and from the left, with the selected leg 1 highlighted and the ground line at the feet" src="images/four-views-dark.png">
</picture>

*The four-view window (**4 views** in the top bar): top, isometric, front and left, from the same pose.*

<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/charts-light.png">
  <img alt="The charts tab: supply voltage with its limits and held low, servo current with the trip and sustained limits and held peak, and the frames accepted and rejected on each link" src="images/charts-dark.png">
</picture>

*The charts tab: ten minutes of supply, current, link and robot-internal history, with the recent peak current and low voltage held for 3 s, and CSV export.*

<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/estop-light.png">
  <img alt="The calibrator after an emergency stop: the red banner, the fault in the status strip, output off, and the debug log showing the fault latching and movement stopping" src="images/estop-dark.png">
</picture>

*An emergency stop: the fault latches, output turns off, and the debug log records why.*

## The bridge screen

The bridge's 480×320 screen in WiFi drive, and its setup screen, rendered on the host by its own drawing code (`mise run bridge-screenshots`). A short press of the BOOT button cycles the pages; the status strip at the bottom shows the e-stop, faults and link state on every page. The voltage and current read green, amber or orange by band against the protection limits the robot reports: amber in the warning band (within the brown-out-to-undervoltage gap of the voltage limits, or from the sustained current), orange at or past a fault level (undervoltage, overvoltage, the trip current). White ticks hold the recent peak current and lowest voltage, from the telemetry's window extremes, for 3 s; a value in the green band turns amber when it sets a new high or a deeper sag.

| Drive | Stand surge | Power | Link |
| --- | --- | --- | --- |
| ![The drive page: walking in the tri gait, WF CTRL (the handheld in control) in the header, the battery at 7.40 V on the sensor line, 6.08 V and 1.84 A in green with bars, ticks holding the recent 4.3 A peak and 5.54 V low, height 60 and speed 44, dynamic stride, output on, no faults](images/bridge-wifi-drive.png) | ![The drive page at a stand surge: 5.54 V and 4.30 A in amber, each a new extreme beyond its held tick](images/bridge-surge.png) | ![The power page: the last minute of supply voltage and current as traces of 100 ms extremes (each sample the lowest voltage and highest current of the telemetry windows since the previous one), with the sag and surge of a stand, the lowest voltage and the highest current](images/bridge-power.png) | ![The link page before a handheld joins: 50 frames per second accepted by the robot and 75 by the bridge, none rejected, telemetry 40 ms old with SD NONE (no card) beside it, the bridge as the source, the network name and the password, and HANDHELD NONE](images/bridge-wifi-link.png) |

| Fault | Emergency stop | Link lost | Setup mode |
| --- | --- | --- | --- |
| ![The drive page after a brown-out: low V and brown-out in the orange status strip, output off](images/bridge-fault.png) | ![The power page with the emergency stop in the orange status strip](images/bridge-estop.png) | ![The drive page with the link lost: no robot values, LINK LOST in the strip](images/bridge-lost.png) | ![The setup screen: SETUP MODE, the setup network's name and password, the portal's address, a phone on the portal, the link up, the e-stop off, the robot in Calibrate and SD NONE (no card), with the joining QR code on the right](images/bridge-setup.png) |

The SD log (see [The bridge's SD log](bridge-sd-log.md)): a green dot at the header's right while a file is being written, and the log line on the link page and the setup screen, never in the status strip.

| Recording | Recording, link page | Full card | Setup mode, recording |
| --- | --- | --- | --- |
| ![The drive page while the SD log records: the green recording dot at the right of the header](images/bridge-sd-recording.png) | ![The link page while the SD log records: SD 000013 2.4M in green beside the telemetry age, and the recording dot in the header](images/bridge-sd-recording-link.png) | ![The link page with a full card: SD FULL in amber beside the telemetry age, no recording dot, the status strip unchanged](images/bridge-sd-full.png) | ![The setup screen while the SD log records: SD 000013 2.4M in green as its last line, beside the joining QR code](images/bridge-setup-sd.png) |

## The handheld

The TrimUI's 1280×720 start and drive screens, rendered on the host by the pak's own drawing code from sample states (see [Development](development.md#screenshots)). [The handheld controller](handheld.md) describes each.

| Start screen | Ready | Settings |
| --- | --- | --- |
| ![The start screen with the join message and the A RETRY, X SETTINGS and B QUIT keys](images/handheld-join.png) | ![The ready state on spooder-drive-1a2b, nothing sent until A, with the A DRIVE, X SETTINGS and B QUIT keys](images/handheld-ready.png) | ![The settings screen: logging and the sound on, 3 logs of 4.5 MB to delete](images/handheld-settings.png) |

| Panels | Driving view |
| --- | --- |
| ![The panels page while walking](images/handheld-driving.png) | ![The driving view: the robot from a chase camera behind it, 45° down](images/handheld-driveview.png) |

| Bench simulation | Faults and the clear hold | Leaving |
| --- | --- | --- |
| ![The panels page in bench simulation, with the SIM chip](images/handheld-simulation.png) | ![The panels page with the emergency stop and undervoltage faults](images/handheld-fault.png) | ![The leave banner, waiting for Sleep](images/handheld-leaving.png) |

| Off the network | Recording a log |
| --- | --- |
| ![The panels page with the OFF NETWORK chip and the notice to rejoin spooder-drive-1a2b, nothing sent](images/handheld-offnetwork.png) | ![The panels page with the LOG chip, a session log being recorded](images/handheld-logging.png) |

| Gesture overlay |
| --- |
| ![The gesture overlay while L2 is held: five tiles as the TrimUI's buttons, wiggle playing, dance, attack and ball not scripted yet](images/handheld-gestures.png) |
