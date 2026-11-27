// The words of the assembly page. Every count and size here comes from
// hardware/aecert-hexapod-v1/BOM.md, hardware/spooder-assembly/README.md or
// docs/wiring.md; where those leave a choice open, the text says so.
import { legSpec, bodySpec, legsSpec } from "./specs.mjs";
import { wiringSpec } from "./wiring.mjs";

export const FIGURES = [
  {
    anchor: "leg",
    kicker: "Leg blocks",
    title: "Build the leg blocks.",
    short: "TWO BLOCKS PER LEG",
    spec: legSpec,
    lede: "Off the robot, each leg is two blocks: the coxa block (the femur servo in its mount on the Coxa Bearing Side) and the tibia. The rest of the leg goes on at the robot (section 03), because it cannot go on any other way: the coxa connectors' tongues lock between the coxa plates' ears, and the femur plates straddle the coxa block and the tibia. Build six of each.",
    overview:
      "<p>The two blocks of one leg, where they sit on the robot, the horns towards you. Pick a step to see its parts go on, or <b>Exploded</b> to see every part at once.</p><p>Every printed part is PETG: black, with the Servo Mounts, the Femur and Tibia Supports, the feet and the hubcaps in red (tinted here).</p>",
    apart:
      "<p>Each part comes on along a straight path that passes through nothing fitted before it: every path is checked on the CAD solids. Screws, heat-set inserts, horns and 608 bearings are not drawn.</p>",
    notes: {
      "femur-servo":
        "<p>Seat an MG996R in a <b>Servo Mount</b>, its ears on the mount's pads and its shaft away from the cable notch.</p><ul><li>Four self-tapping screws (about ST2.2–2.6 × 8–10, usually supplied with the servo) hold the ears in the Ø2.1 pilot holes.</li><li>Set the mount's four M3 heat-set inserts first: one at each end of its two through holes (BOM.md assumes two inserts per hole and names single long inserts as the open alternative).</li></ul>",
      "coxa-bearing":
        "<p>Screw the <b>Coxa Bearing Side</b> to the mount's other side, with a <b>Bearing Axle Mount</b> on it: two M3 × 22 through both into the mount.</p><ul><li>The axle mount's Ø7.9 axle lines up with the servo's shaft, 9.9 mm off the screw pair.</li><li>The Coxa Horn Side, on the horn side, goes on at the robot, after the connectors.</li></ul>",
      "tibia-servo": "<p>Seat the second MG996R in its <b>Servo Mount</b> off the leg, as for the femur servo (four servo screws, four inserts in the mount). Then lay the pair on Tibia Right, the mount on the plate's countersunk pair: two M3 × 12 through the plate into the mount.</p>",
      "tibia-right": "<p>The tibia is built up from its horn plate, <b>Tibia Right</b>: the foot and the support go on before the servo, whose mount would be in their way.</p>",
      foot:
        "<p>Build the foot off the leg, then lay it on Tibia Right. Its spring is printed: each half carries a serpentine flexure, so there is nothing to buy.</p><ul><li>Lay the <b>Foot Shaft</b> in <b>Foot Left</b>'s channel, its collar in the pocket, the <b>Foot Tip</b> on its end; close it with <b>Foot Right</b>.</li><li>Foot Left goes against Tibia Right, its post in the plate's post hole.</li><li>The shaft's upper end points to the knee; the Tibia Support goes on over it next.</li></ul>",
      "tibia-support": "<p>The <b>Tibia Support</b> spaces the plates 15 mm apart. Slide it down the tibia from the knee end until it sits over the shaft's upper end; four M3 × 12 hold it, two through each plate, into its four inserts.</p>",
      "tibia-left":
        "<p><b>Tibia Left</b> closes the tibia, with a <b>Bearing Axle Mount</b> over its plain pair: two M3 × 22 through both into the servo mount.</p><ul><li>One M3 × 25 through Tibia Left and both foot halves into the insert at the foot end of Tibia Right.</li><li>Screw the Tibia Support's other two M3 × 12.</li></ul>",
    },
  },
  {
    anchor: "body",
    kicker: "Body",
    title: "Build the body.",
    short: "BODY · 6 COXA SERVOS",
    spec: bodySpec,
    lede: "The body is a sandwich: the six coxa servos stand between Frame Bottom and Frame Top, and the electronics deck sits on Frame Top under a cover. The legs go on afterwards, onto the coxa servos' horns.",
    overview:
      "<p>The assembled body, its front to the left and its right side towards you. Legs 1–3 are on the left, front to rear, and legs 4–6 on the right, rear to front, as the Servo 2040's outputs are numbered.</p>",
    apart: "<p>Each layer lifts off upwards in the order it goes on. The battery, under the frame, is not drawn.</p>",
    notes: {
      bottom:
        "<p><b>Frame Bottom</b> is the base. Press its ten M3 heat-set inserts first: they take Frame Top's screws.</p><ul><li>Its six slots take the coxa servos, horn down, so each horn sits below the plate.</li></ul>",
      servos:
        "<p>Seat each coxa servo in a <b>Servo Mount</b> (four servo screws, four inserts in the mount), then stand it in its slot, horn down.</p><ul><li>Two M3 × 22 through Frame Bottom into each mount (twelve in all).</li><li>Each coxa axis lies 9.9 mm outboard of its mount's 28.5 mm screw pair: at (±97.5, 0) mm for the middle legs and (±60.4, ±89.6) mm for the corners.</li></ul>",
      top:
        "<p>Lay <b>Frame Top</b> over the six mounts and screw it to Frame Bottom.</p><ul><li>Six M3 × 8 at its 4 mm thick points and four M3 × 14 at its 9.8 mm points.</li><li>A <b>Bearing Axle Mount</b> above each coxa servo, its axle on the coxa axis: two M3 × 22–25 through it and Frame Top into the mount (twelve in all).</li></ul>",
      deck:
        "<p>The electronics mount's printed parts.</p><ul><li>Press three M3 inserts into the deck's cover posts.</li><li>Stand the four spacers on Frame Top's floor inserts, lay the deck on the ring and the spacers, and drive its eight screws: M3 × 6 at the ring, M3 × 10 through the spacers.</li><li>Drop the loose holders into their pockets: the LM2596's two standoffs, the IMU's pad, and the fans' holders; the T-Display's holder goes on after the LM2596.</li></ul>",
      boards:
        "<p>Set the converters on the bench before they go in: the <b>SZBK07</b> to 6.0 V, the <b>LM2596</b> to 5.0 V. Then fit them in this order:</p><ul><li>the SZBK07 between its blocks and ribs, input end left;</li><li>the <b>Servo 2040</b> on its standoffs, the servo leads down through the two lead slots in front of it;</li><li>the <b>XT60</b> in its cradle and the fuse holder, both tied down;</li><li>the LM2596 on its standoffs, the Schottky diode tied in front of it;</li><li>then the wiring (section 04), the T-Display's holder, the <b>T-Display</b> screen up, and the fans if fitted.</li></ul>",
      cover:
        "<p>Lower the <b>cover</b> straight down onto the deck's rim and drive its three M3 × 10 screws through the lid. Slide a <b>bumper</b> down each corner's rails until its detents snap in.</p><p>To calibrate or flash, unplug the battery at the XT60 and lift the cover off: the bumpers come with it, and nothing needs unplugging.</p>",
    },
  },
  {
    anchor: "legs",
    kicker: "Legs on",
    title: "Fit the legs.",
    short: "SIX LEGS · 18 SERVOS",
    spec: legsSpec,
    lede: "Each leg goes together on the robot, from the coxa outwards: the connectors, the coxa block, the coxa link's other plate, then the femur round the coxa block and the tibia. The figure shows the right front leg going on, with the other five already fitted the same way.",
    overview:
      "<p>Spooder assembled, in the pose the CAD assembly is checked in: every foot 190 mm out from its pivot and 120 mm below it (femur 36.9°, tibia −110.4°).</p>",
    apart: "<p>The stages come off in reverse, each part along the straight path it went on by. Every path is checked on the CAD solids: no part passes through another.</p>",
    notes: {
      body: "<p>The body from section 02, with its six coxa servos centred before any leg goes on.</p>",
      "other-legs": "<p>Five legs, each fitted by the stages that follow. The figure then shows the sixth, the right front, going on.</p>",
      "horn-connectors": "<p>Push the <b>Coxa Horn Connector</b> up onto the coxa servo's spline under Frame Bottom: the horn sits in its recess (horn screws), and a centre screw goes into the spline.</p>",
      "bearing-connectors": "<p>Press a 608 bearing into the <b>Coxa Bearing Connector</b> and lower it over the frame's axle above Frame Top.</p>",
      "coxa-blocks": "<p>Bring the coxa block in from the side, its <b>Coxa Bearing Side</b> onto the two connectors' tongues: one M3 × 12 through each ear into the tongue's insert.</p>",
      "coxa-horn": "<p>Close the coxa link with its <b>Coxa Horn Side</b>, from the other side: two M3 × 12 into the femur servo's mount, and one M3 × 12 through each ear into its tongue.</p>",
      "femur-horn": "<p><b>Femur Horn Side</b> takes the femur servo's horn at the hip: four horn screws, and a centre screw (M3 × 10–12) into the spline; at the knee its second horn waits for the tibia servo. Which horn screws fit is still open: see BOM.md, open question 1.</p><p>Centre the servos before fitting the horns; the desktop calibrator trims what is left.</p>",
      tibias: "<p>Bring the tibia in from the other side, its servo's spline into the horn at the knee: a centre screw into the spline.</p>",
      "femur-supports": "<p>The <b>Femur Support</b> sits between the femur plates, in the recesses round their middle holes: one M3 × 10 through each plate into its two inserts.</p>",
      "femur-bearing": "<p><b>Femur Bearing Side</b> closes the femur. Press two 608 bearings into it first; they go over the coxa block's and the tibia's axles.</p>",
      hubcaps: "<p>A <b>Hubcap</b> on each axle tip, three per leg: over the coxa bearing connector, at the hip and at the knee. M3 × 6 into each axle's insert.</p><p>Leg <i>n</i>'s servos plug into outputs 3<i>n</i> − 2 (coxa), 3<i>n</i> − 1 (femur) and 3<i>n</i> (tibia).</p>",
    },
  },
  {
    anchor: "wiring",
    kicker: "Wiring",
    title: "Wire it.",
    short: "ON THE BENCH",
    spec: wiringSpec,
    lede: "Two converters split the 2S LiPo: the SZBK07 gives the servos 6 V on the Servo 2040's screw terminals, and the LM2596 gives the two boards' logic 5 V. The bridge talks to the robot on three wires to J6. Wire it on the bench first, then lay the cables in the deck's routes.",
    overview:
      "<p>The modules laid out on a bench so that every wire shows, at their measured sizes; on the robot they sit on the deck (section 02), each cable in a route the deck keeps clear for it. Wire colours: red positive, black ground; the bridge link's TX and RX in yellow and blue; one servo's lead brown, red and orange.</p><p>Before anything: cut the Servo 2040's <b>Separate USB and Ext. Power</b> trace, and set both converters with a multimeter.</p>",
    apart: "<p>The modules lift off the bench, and the cables lift above them.</p>",
    notes: {
      modules: "<p>The modules: the 2S LiPo with its XT60, the 15 A inline fuse, the SZBK07 (servo rail), the LM2596 (logic) and its 1N5819 diode, the Servo 2040, the T-Display and its drive mode switch, and one MG996R. The rules that keep the boards alive:</p><ul><li>External ground goes only to J6's logic GND (pins 1, 3, 5, 11 or 16), never to a servo connector's ground: the current shunt is in the servo ground return.</li><li>J6 is 3.3 V logic: no pin is 5 V tolerant.</li><li>Never join the two boards' 5 V rails.</li></ul>",
      battery:
        "<p>The pack's XT60 is the power switch. From the XT60 socket:</p><ul><li>positive through the 15 A inline fuse to the SZBK07's input, 14–16 AWG;</li><li>negative straight to the SZBK07's input, 14–16 AWG.</li></ul><p>The pack's negative reaches the board only through the SZBK07, so servo current never returns through the thin logic wires.</p>",
      "servo-rail": "<p>The SZBK07's output, set to 6.0 V (the MG996R's limit is 7.2 V), to the Servo 2040's screw terminals: positive and negative, 14–16 AWG.</p>",
      logic:
        "<p>The 5 V logic supply, 22–24 AWG:</p><ul><li>from the fuse's output to the LM2596's input;</li><li>LM2596 5 V through the 1N5819 Schottky diode to J6 pin 17 (about 4.7 V there), and to the T-Display's 5V pin;</li><li>the LM2596's IN− and OUT− to J6 logic GND (here pins 5 and 11; any of 1, 3, 5, 11 and 16 will do), as is the T-Display's GND (pin 16, in the bridge link): one ground point.</li></ul>",
      link: "<p>The bridge link, crossed TX to RX:</p><ul><li>T-Display GPIO27 (TX) → J6 pin 13, GPIO21 (RX);</li><li>T-Display GPIO26 (RX) ← J6 pin 14, GPIO20 (TX);</li><li>T-Display GND → J6 pin 16.</li></ul>",
      switch: "<p>The drive mode switch is a latching switch between the T-Display's GPIO32 and its GND, with no resistor: the bridge turns on the pin's internal pull-up and reads it once at boot. Open boots Bluetooth drive; closed boots WiFi drive.</p><p>Check that GPIO32 reaches the header on the fitted v1.1 board before soldering.</p>",
      leads:
        "<p>Each servo's lead plugs into the Servo 2040's header, ground (brown) on the row nearest the board's edge and signal (orange) on the innermost; on the robot the eighteen leads go down through the deck's two lead slots to the legs. Shown: leg 1's coxa servo on output 1.</p><p>Leg <i>i</i> (0–5) joint <i>j</i> (0 coxa, 1 femur, 2 tibia) plugs into output 3<i>i</i> + <i>j</i> + 1: legs 1–3 left, front to rear; 4–6 right, rear to front.</p>",
    },
  },
];
