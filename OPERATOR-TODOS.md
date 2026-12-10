# Operator to-dos

Work only you can do: decisions, measurements, and checks at the bench. Each check names its OpenSpec task. That task holds the full checklist; once a check passes, tick it there as well as here. `add-body-sensing` is suspended and left out.

## 1. Decisions

- [✓] Commit and merge `handheld-network-check` (`3570218`).
- [✓] Commit and merge `leg-mass` (`24c3477`).
- [✓] Commit and merge `wave-default-gait` (`dc7d7d9`).
- [✓] Push `main` (`dc7d7d9`).
- [✓] Flash the bridge and the robot from `dc7d7d9`.
- [✓] Commit and merge `handheld-start-screen` (`94c8242`), push `main`, and copy the pak to the SD card.
- [✓] Commit and merge `battery-position`, push `main`.
- [✓] Commit and merge `bench-usb-ready` (`fd75a1b`), push `main`.
- [✓] Commit and merge `start-gait` (`70c58c5`, `5002a86`, `9d407f7`), push `main`. The boards and the pak run the same code as uncommitted `d595f4658076-dirty`.

## 2. Weighing and measuring

- [✓] Weigh one leg outward of the coxa servo: 303 g.
- [✓] Weigh the central frame with the six coxa servos: 827 g (`BODY_G` = 827 − 6 × 55 = 497 g).
- [✓] The battery's position: it fills the cavity under the frame, so its centre is that cavity's, (0, −0.18, 1.13) mm (`battery-position`, merged). Optional: check on the robot that it reaches the step in the floor at y −76, not the frame's rear edge.
- [ ] Optional: weigh the tibia alone, detached at the knee servo's horn. Without it, the model splits a leg's mass between its links by estimate.
- [ ] Measure the underside's height below the coxa pivots on the robot (`add-gestures` 2.7). Do this before rehearsing ball.
- [ ] Measure the parts for the electronics mount with calipers (`add-electronics-mount` 1.1).

## 3. Robot board on USB only

- [ ] Bench simulation: entry, refusals, the supply fault and USB disconnects (`add-bench-simulation` 7.1–7.4). After RESET, LED 6 blinks amber slowly until USB is ready, then fast white: press USER while it is white.
- [ ] Relay timing baseline, then after flashing, on the calibrator (`relay-pose-diagnostics` 3.1).
- [ ] Bridge build identity on the console and the screen (`firmware-build-identity` 5.2).

## 4. Bridge in WiFi drive

- [ ] Optional: flash the stage 1 bridge (no switch, no Bluetooth drive) and check that it starts WiFi drive at every power-up (`waveshare-bridge` 3.4). The GPIO32 switch check (`add-wifi-drive` 6.1) no longer applies.
- [ ] Drive with `spooder-wifi-probe` from a laptop (`add-wifi-drive` 6.2).
- [x] Install the pak and check the libraries and joining (`add-handheld-controller` 7.1).
- [x] Gesture overlay on the TrimUI (`add-handheld-gesture-overlay` 6.1).
- [x] Driving view, hint keys and supply bands (`handheld-observations` 7.1).
- [x] Tones, volume, mute and `Select` + `B` (`handheld-observations` 7.2).
- [x] Network check (`handheld-network-check` 3.3). The pak from `94c8242` is on the SD card.
  - [x] Start the pak on the bridge's setup network (`spooder-XXXX`). It should name that network and send nothing.
  - [x] Start the pak on another network. It should name that network and send nothing.
  - [x] While driving, switch NextUI's WiFi to another network. The robot should sleep and the header should show `OFF NETWORK`.
  - [x] Switch back. The robot should stay in Sleep until you request a mode, and held controls should do nothing until you release them.
  - [x] Leave (Menu) while off the network. The pak should exit after about 3 s.

- [ ] With the pak from `94c8242` on the SD card and the bridge flashed, check that the bridge screen, the pak and the calibrator show Wave after start-up, also with no servo supply and before a controller is in control (`wave-default-gait` 2.2).
- [ ] With the pak from `94c8242` (on the SD card), check the start screen: started off the bridge's network, the join message shows in the Blackfyre look with the A RETRY and B QUIT keycaps; A retries, B and Menu quit (`handheld-start-screen` 2.2).

## 5. Robot assembled on its supply

- [ ] Drive from the handheld through the bridge (`add-handheld-controller` 8.1).
- [ ] Rehearse the five gestures on the virtual robot (`add-gestures` 2.7).
- [ ] Rehearse them on the supported robot, with attack and ball last (`add-gestures` 2.7).

## 6. Electronics mount

- [ ] Test prints (`add-electronics-mount` 7.2).
- [ ] Fit check on the robot (`add-electronics-mount` 7.3).

## 7. Reference parts

- [ ] After `mise run cad-reference`, open `build/cad/groups/femur.mitcad` in MitCad 0.77.0, change the axis-to-axis length parameter `AXIS_TO_AXIS`, and confirm both femur plates and the `knee` frame follow (`mitcad-reference-parts` 6.2).
