// The words of the assembly page. Every count and size here comes from
// hardware/aecert-hexapod-v1/BOM.md, hardware/spooder-assembly/README.md,
// docs/wiring.md or, for the electronics mount and its power chain, the
// mount's design (openspec electronics-mount-v2: design.md, the mount's
// layout.json and measurements.json); where those leave a choice open, the
// text says so.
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
      "<p>The two blocks of one leg, where they sit on the robot, the horns towards you. Pick a step to see its parts go on, or <b>Exploded</b> to see every part at once.</p><p>Every printed part is PETG: black, with the Servo Mounts, the Femur and Tibia Supports, the feet and the hubcaps in orange (tinted here).</p>",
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
        "<p>The electronics deck, built off the robot first as far as the buck shelf, which is screwed from under the deck.</p><ul><li>Press the M3 heat-set inserts into the deck's four lid posts and the power panel's two bosses.</li><li>Set the servo converter's jumper to 6.0 V, and the <b>XL4005-M</b> buck to 5.0 V with a multimeter, then seal its trimmer.</li><li>Tie the Schottky diode, in its sleeve, into its two tie slots beside the converter's place.</li><li>Stand the <b>servo converter</b> on its long edge between its ribs, heatsink towards the right wall, output end forward; lay the <b>buck shelf</b> over it (its front column on a pin, its rear column screwed from under the deck) and screw the buck to the shelf (two M2.5 self-tapping).</li><li>Stand the four <b>spacers</b> on Frame Top's floor inserts, lay the deck on the ring and the spacers, and drive its eight M3 screws into Frame Top's inserts: the four at the floor lie under the inlet and the Servo 2040, so they go in now.</li></ul>",
      boards:
        "<p>The power panel, the boards and the splitters, in this order:</p><ul><li>the KCD4 rocker snapped into the orange <b>power panel</b> and the <b>XT60E-M</b> inlet screwed through its flange (two M2.5 self-tapping), the panel stood in the deck's groove and its two tabs screwed to the bosses (M3);</li><li>the 15 A <b>fuse</b> holder (soldered to the inlet's + tail off the robot) on its post, and the <b>inlet clamp</b> over the inlet's negative and the fuse holder, over a rubber or heat-shrink pad, screwed from above into the deck's column (M3 × 16 self-tapping);</li><li>the <b>Servo 2040</b> on its four standoffs, the servo leads coming up from inside the frame nine through each of the deck's two servo lead entries (over Frame Top's front-left and front-right windows), plugs whole, one at a time;</li><li>the IMU breakout on its two bosses, if fitted;</li><li>before wiring, check with a meter that all ten clamps of each WAGO 221-420 are common;</li><li>the <b>− splitter</b> (a 221-420) in its keyed pocket by the engraved <b>−</b>, levers to the access side; the lower 221-413 (the converter's output −), the <b>junction shelf</b> on its three pins, and the upper 221-413 (output +);</li><li>the <b>+ holder</b> over the Servo 2040 (its left arm on the deck's pin, its right arm screwed into the deck's column, M3 self-tapping), the <b>+ splitter</b> in its pocket, marked orange (paint or tape), and the divider on the holder's shelf, tied down;</li><li>then the wiring (section 04), and last the <b>Waveshare 3.5\"</b> bridge board on its <b>bridge holder</b>: off the robot, seat the board's four standoffs in the holder's cups and screw it on from under the holder (four M2 × 5 through the holder into the standoffs); then lay the holder on the deck's three columns, screen up under the lid's window, and screw it down from above (three M3 self-tapping). Tie the bridge's 5 V lead's inline connector to the holder's tab beside it.</li></ul>",
      cover:
        "<p>Lower the <b>cover</b> straight down over the deck, the power panel filling its wall opening, and drive its four M3 × 6 button heads through the lid into the lid posts' inserts.</p><ul><li>Slide a <b>bumper</b> down each corner's two rails and drive its M3 × 6 button head into the corner's insert.</li><li>Push the <b>BOOT plunger</b> into its bore in the left wall from outside, until its prongs spring out inside and keep it.</li></ul><p>To calibrate or flash, switch the servos off, unplug the battery at the inlet, pull the BOOT plunger out by its head (pushed in, it can catch under the board's glass) and lift the cover off: nothing needs unplugging. Before the bridge's USB-C goes to a computer, unplug the bridge's 5 V lead at its inline connector.</p>",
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
    lede: "The 2S LiPo plugs into the panel inlet; through the fuse it reaches the + splitter, which feeds the servo power switch, the logic buck and the pack voltage divider. With the switch off the servos have no power and the boards stay on. The bridge talks to the robot on three wires to J6. Wire it on the bench first, then lay the cables in the deck's routes.",
    overview:
      "<p>The modules laid out on a bench so that every wire shows, at the electronics mount's named sizes (most of them still nominal, to be measured); on the robot they sit on the deck (section 02), each cable in a route the deck keeps clear for it. Wire colours: red positive, black ground; the divider's tap white; the bridge link's TX and RX in yellow and blue; one servo's lead brown, red and orange.</p><p>Before anything: cut the Servo 2040's <b>Separate USB and Ext. Power</b> trace, set the servo converter's jumper to 6.0 V and the buck to 5.0 V, and check that each WAGO 221-420's ten clamps are common.</p>",
    apart: "<p>The modules lift off the bench, and the cables lift above them.</p>",
    notes: {
      modules: "<p>The modules: the 2S LiPo with its XT60 plug, the XT60E-M panel inlet, the 15 A inline fuse, two WAGO 221-420 splitters (one per polarity), the KCD4 rocker (the servo power switch), the 20 A servo converter with its two 221-413 junctions, the XL4005-M buck (logic 5 V) with its Schottky diode, the divider, the Servo 2040, the Waveshare ESP32-S3-Touch-LCD-3.5 (drawn screen down, so its J8 header shows) and one MG996R. The rules that keep the boards alive:</p><ul><li>All ten clamps of a 221-420 are one potential: never put both polarities on one block.</li><li>External ground goes only to J6's logic GND (pins 1, 3, 5, 11 or 16), never to a servo connector's ground: the current shunt is in the servo ground return.</li><li>J6 is 3.3 V logic: no pin is 5 V tolerant.</li></ul>",
      battery:
        "<p>From the XT60E-M inlet, 12 AWG:</p><ul><li>positive through the 15 A inline fuse to the <b>+ splitter</b>, the block marked orange;</li><li>negative straight to the <b>− splitter</b>.</li></ul><p>The fuse protects every branch after it. The pack's negative reaches the board only through the − splitter, the servo converter and the screw terminals, so servo current never returns through the thin logic wires.</p>",
      "servo-rail": "<p>The servo rail, switched by the rocker:</p><ul><li>+ splitter to the KCD4, and the KCD4 to the servo converter's red input lead;</li><li>the converter's black input lead to the − splitter, the only other wire on that block;</li><li>its two output pairs, set to 6.0 V (the MG996R's limit is 7.2 V): both reds into one 221-413, both blacks into the other, never swapped;</li><li>from each 221-413, one short ferrule-terminated lead to the Servo 2040's screw terminal (EXT) of its polarity.</li></ul>",
      logic:
        "<p>The 5 V logic supply, which stays on with the switch off:</p><ul><li>+ splitter to the buck's IN+;</li><li>the buck's IN− to J6 pin 1 and its OUT− to J6 pin 3 (one ground path: never to the − splitter);</li><li>OUT+ through the Schottky diode to J6 pin 17, so a computer on the Servo 2040's USB cannot feed the buck;</li><li>OUT+ through a single-way inline connector to the bridge's 5 V (VBUS) pin on J8. Nothing on the board stops 5 V reaching its USB-C, so unplug that connector before the bridge's USB-C goes to a computer.</li></ul><p>Because the logic stays on, unplug the battery after use.</p>",
      sense:
        "<p>The pack voltage divider, its values from the telemetry change, in a sleeve tied down near J6:</p><ul><li>its top to the + splitter;</li><li>its tap to J6 pin 8 (A2, GPIO28);</li><li>its ground to J6 pin 16.</li></ul><p>With the switch off, the logic's return current flows through the board's reverse-polarity FET's body diode, so the reported pack voltage reads low by that drop until the switch is on.</p>",
      link: "<p>The bridge link, crossed TX to RX, on J8's pins named by signal (find J8's 5 V pin with a meter before any wire goes on; the pin numbering differs between Waveshare's documents):</p><ul><li>bridge GPIO17 (TX) → J6 pin 13, GPIO21 (RX);</li><li>bridge GPIO18 (RX) ← J6 pin 14, GPIO20 (TX);</li><li>bridge GND → J6 pin 16.</li></ul>",
      leads:
        "<p>Each servo's lead plugs into the Servo 2040's header, ground (brown) on the row nearest the board's edge and signal (orange) on the innermost; on the robot the eighteen leads come up to it from inside the frame through the deck's two servo lead entries, nine a side, plugs whole. Shown: leg 1's coxa servo on output 1.</p><p>Leg <i>i</i> (0–5) joint <i>j</i> (0 coxa, 1 femur, 2 tibia) plugs into output 3<i>i</i> + <i>j</i> + 1: legs 1–3 left, front to rear; 4–6 right, rear to front.</p>",
    },
  },
];
