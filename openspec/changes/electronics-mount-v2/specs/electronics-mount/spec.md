# Spec Delta

## MODIFIED Requirements

### Requirement: Generated and checked parts
The mount's parts SHALL be generated from named measurements by a committed command script that the pinned version of the CAD program replays on an empty design. The build SHALL refuse to run when the CAD program's version or checksum differs from the pin. It SHALL check that the script replays to the same design, SHALL check the parts, and SHALL write print files only when every check passes. Parts SHALL be exported in the frame top's coordinates (the coordinates of Frame Top's own reference files: millimetres, +y forward, +z up, the ring's top at z 25.75), so they load into an assembly that places Frame Top at the identity. The build SHALL also write a layout description that lists, for every printed part, its name, its CAD and print files, the colour of its body and of each inlay (black or orange only), and the placements of its copies relative to the exported part, the identity first. Every measurement not taken from a reference file or a measured part SHALL be listed in the documentation as a value to check before printing, with the name of the value to change, and SHALL equal the design's parameter of that name.

#### Scenario: A check fails
- **WHEN** any check fails
- **THEN** the build reports each failure and writes no print files

#### Scenario: All checks pass
- **WHEN** every check passes
- **THEN** the build writes each distinct part once, as a print file and a CAD file, each in the frame top's coordinates

#### Scenario: Layout description for the assembly
- **WHEN** every check passes
- **THEN** the layout description names each printed part with its files, colours and copies' placements, and placing each part's exported file at each of its placements reproduces the mount on the frame top

#### Scenario: Wrong CAD program version
- **WHEN** the build is run with a CAD program whose version or checksum is not the pinned one
- **THEN** it stops before building, naming the version it found and the one it needs

#### Scenario: Design edited but not exported
- **WHEN** the design is changed interactively and the script is not exported again
- **THEN** the build builds from the committed script only, and the print files do not carry the change

#### Scenario: Measurement and parameter disagree
- **WHEN** a measurement in the documentation's table differs from the design's parameter of the same name
- **THEN** the build fails and names both values

### Requirement: What the mount holds
The mount SHALL hold the Servo 2040, the Waveshare ESP32-S3-Touch-LCD-3.5 bridge board, the servo converter (the 20 A BEC set to 6 V), one XL4005-M 5 V buck converter, the inline fuse holder, two WAGO 221-420 splitters (one per battery polarity), two WAGO 221-413 junctions (one per output polarity of the servo converter), the battery sense divider and the Schottky diode on the Servo 2040's 5 V feed. Each SHALL be located with clearance and retained so that it cannot shift in use. The bridge board SHALL be screwed down through its four M2 mounting holes. The buck converter SHALL be screwed down through its mounting holes, or held by a printed clamp where it has none; its output trimmer SHALL be set to 5.0 V and sealed before it is fitted. Each splitter SHALL sit in its own pocket that locates it on every side, keyed and marked so that the + and − blocks cannot be swapped, with a tie-down holding its wires. Each junction SHALL sit in its own pocket that locates it front and back, between the Servo 2040's edge at EXT and the servo converter's output run on its other two sides (where its own wires pass and no wall can stand), marked with its polarity, with a tie-down holding its wires. The divider and the Schottky diode, each carried inline on its leads in heat-shrink, SHALL be tied down at a tie point on their own routes. No held part SHALL overlap a printed part or another held part. The cover SHALL enclose every held part except the faces that are meant to show through it:
- the bridge's screen;
- its BOOT button, or the printed plunger that works it;
- the inlet's mating face;
- the switch's rocker.

No held part SHALL have a micro-USB connector.

#### Scenario: No collisions
- **WHEN** the parts and the held parts' outlines are checked
- **THEN** no held part overlaps a printed part or another held part, and each lies inside the cover except its declared exposed faces

#### Scenario: Battery plugged in from outside
- **WHEN** the battery's XT60 plug is pushed into the inlet and pulled out ten times with the cover on
- **THEN** the inlet does not move in the power panel, and the solder joints behind it carry no load from the wires

### Requirement: Cable routes
Each cable run SHALL have a reserved route that no printed or held part enters, except an inline part lying inside its own route. The Schottky diode SHALL lie inside the route of the buck's output to J6, and the divider inside the route of the sense lead, and neither anywhere else. Each of those routes SHALL be wide enough to carry its part in heat-shrink along the sleeve's whole length, where the part is tied down at both ends of its sleeve; the rest of the route carries the bare lead. The two WAGO 221-413 junctions SHALL lie inside the route of the servo converter's output, and nowhere else. The runs are:
- the inlet's positive to the fuse and on to the + splitter, and the inlet's negative to the − splitter;
- the + splitter to the switch, and the switch to the servo converter's input;
- the − splitter to the servo converter's input;
- the servo converter's output to the Servo 2040's EXT terminal, its two output pairs joined per polarity in a WAGO 221-413 and one short lead per pole from each junction to EXT;
- the + splitter to the buck's input, the buck's input negative to J6 pin 1 and its output negative to J6 pin 3 (both logic GND);
- the buck's output to J6 pin 17 (through the Schottky diode), and through the bridge feed's disconnect connector to the bridge's 5 V (VBUS) header pin;
- the bridge's GPIO17 TX header pin to J6 pin 13 (GPIO21, the robot's RX), its GPIO18 RX header pin to J6 pin 14 (GPIO20, the robot's TX), and its GND header pin to J6 pin 16;
- the sense lead from the + splitter through the divider to J6's A2 (GPIO28) pin, with the divider's ground from J6's GND pin 16;
- the 18 servo leads from below the deck to their headers;
- the sensor wires: the six end-stop signal wires and their ground to the sensor header, and the I²C sensors' wires to J6 pins 10 (GPIO26, SDA), 9 (GPIO27, SCL), 12 (GPIO19, INT), 15 (3V3) and 5 (GND).

Each route SHALL end at the terminals this list names, and the build SHALL fail, naming the route, when a route ends elsewhere. No J6 pin SHALL take more than two wires, and the build SHALL fail, naming the pin, when more routes end at one. Each route SHALL reach its terminal from the side that terminal takes its wires from; at the bridge's header, that is the space behind the board, where the jumpers' plugs stand straight out of the header with their wires bent. Wherever a 12 AWG wire turns in its route, the bend's inner radius SHALL be at least the radius the documentation states for that wire. Every cable-tie hole and wire slot through the deck SHALL open onto at least 1.5 mm of free space under the deck, measured on the frame top's model.

#### Scenario: Routes kept clear
- **WHEN** the routes are checked
- **THEN** no printed or held part overlaps a reserved route, apart from the Schottky diode wholly inside the buck's output route to J6, the divider wholly inside the sense lead's route and the two WAGO 221-413 junctions wholly inside the servo converter's output route

#### Scenario: Link wires crossed
- **WHEN** the layout ends the bridge's GPIO17 TX route at J6 pin 14 instead of pin 13
- **THEN** the build fails and names that route

#### Scenario: Ties over open frame
- **WHEN** each tie hole and slot is checked against the frame top's model
- **THEN** the frame leaves at least 1.5 mm below the deck along it

### Requirement: Access and service
The cover SHALL be fastened with M3 screws into heat-set inserts. It SHALL lift off once the screws are out, with no wire connecting it to the deck (unless the optional fan of "Cooling" is fitted, whose lead is unplugged first): the power panel and the bridge stay with the deck. Every screw SHALL have a straight path for a screwdriver. With the cover on, the bridge's BOOT button SHALL be operable from outside, for setup mode and for changing pages, and nothing outside SHALL work its PWR or RESET button. With the cover off:
- the Servo 2040's USB-C port and the bridge's USB-C port SHALL be reachable for flashing and calibrating;
- the bridge's TF card SHALL be insertable and removable, and its PWR and RESET buttons SHALL be pressable;
- the robot SHALL be able to run.

#### Scenario: Opening the cover
- **WHEN** the cover's screws are removed
- **THEN** the cover lifts straight off, and nothing has to be unplugged

#### Scenario: Running with the cover off
- **WHEN** the cover is off and the battery is plugged in
- **THEN** a USB-C cable plugs into the Servo 2040 and, once the bridge's 5 V feed is disconnected, another into the bridge, without touching any part, a TF card goes in and out of the bridge's slot, and the robot runs

#### Scenario: Pressing BOOT with the cover on
- **WHEN** the cover is on and the operator presses the BOOT button's position from outside
- **THEN** the bridge's BOOT button is pressed, its PWR and RESET buttons are not, and BOOT is released when the operator lets go

#### Scenario: Screwdriver access
- **WHEN** each screw position is checked
- **THEN** a 4 mm cylinder along the screw's axis, out to the outside, meets no part

### Requirement: Cooling
The mount SHALL be cooled passively. The cover SHALL have an air inlet low on one side and an outlet high on another side, at the far end of the servo converter's run, with the converter's heatsink in the path between them. A reserved air channel, whose free cross-section is nowhere smaller than the inlet's net open area, SHALL run from the inlet past the servo converter's heatsink to the outlet. No fan SHALL be fitted on the deck, and no fan wiring SHALL be routed. The cover SHALL keep a provision for one 30 mm fan behind one of its vents (the screw holes through its wall, the grille in front of the fan and the space behind it kept clear), to be fitted only if the converter runs too hot without it. The lid SHALL have no openings above the servo converter, whose heatsinks are live.

#### Scenario: No fans fitted
- **WHEN** the mount is assembled without a fan and the air channel is checked
- **THEN** no printed or held part enters the channel from the inlet, past the servo converter, to the outlet, and the channel's cross-section is nowhere smaller than the inlet's net open area

#### Scenario: Exhaust fan fitted
- **WHEN** a 30 x 30 x 10 mm fan is screwed into the cover's provision
- **THEN** it collides with no part, its face lies behind the vent's grille, and the cover lifts off once the fan's lead is unplugged

#### Scenario: Converter stays cool
- **WHEN** the robot walks for 10 minutes with the cover on, at a room temperature of 20 to 25 °C
- **THEN** the servo converter's heatsink reads at most 70 °C, with the provision's fan fitted if it reads more without

#### Scenario: Nothing falls onto the heatsinks
- **WHEN** the lid is checked
- **THEN** it has no opening above the servo converter's footprint

### Requirement: Protection
Bumpers at the corners SHALL stand proud of the cover's sides and of the lid, so that in a knock or a rollover they meet the ground or obstacle first. The bridge's screen, the BOOT button's plunger, the switch's rocker and the mated battery plug SHALL sit inside the bumpers' reach. The rocker SHALL be guarded, so that a flat surface or a straight edge pressed against the panel cannot switch it. The bumpers SHALL be separate parts, each held by a screw that is visible from outside. Each SHALL be replaceable with the cover in place, without taking the mount apart, and SHALL flex under impact when printed in PETG. The cover is not sealed against water.

#### Scenario: Rollover
- **WHEN** the robot rests upside down on a flat surface
- **THEN** it rests on the bumpers, and the screen, the BOOT plunger and the rocker do not touch the surface

#### Scenario: Knock on the power panel
- **WHEN** a flat plate is pressed against the power panel's face
- **THEN** it meets the guard or the bumpers before the rocker, and the switch does not change state

#### Scenario: Replacing a bumper
- **WHEN** a bumper is broken
- **THEN** its screw is undone, it comes off and its replacement is fitted and screwed on, with the cover in place

### Requirement: Printability
Every part SHALL print in PETG on a 256 x 256 mm bed, in the print orientation the documentation states, without support:
- no face SHALL look down more steeply than 45° unless it is at most 3 mm wide;
- every hole running horizontally as printed SHALL be a teardrop pointing up as printed;
- every part's body SHALL be a single solid. A part with inlays (the cover, the power panel) SHALL hold them as further bodies of the same print file, flush with the body's face; an inlay may be several disconnected solids, and its solids do not count against the body's.

#### Scenario: Overhang check
- **WHEN** each part is checked in its print orientation
- **THEN** no face needs support

#### Scenario: Bed size
- **WHEN** each part is checked
- **THEN** it fits within 256 x 256 x 256 mm

#### Scenario: Body of more than one solid
- **WHEN** a part's body, without its inlays, is more than one solid
- **THEN** the build fails and names the part

### Requirement: Colours
The cover and the power panel SHALL each be produced as a multi-part print file, with flush inlays in a second colour on the outer face. Each other part SHALL be a single colour. The robot's scheme is black with orange accents. The documentation SHALL state each part's colour:
- the cover black, with orange inlays;
- the power panel orange, with black inlays;
- the bumpers orange;
- the deck and the small inside parts black.

#### Scenario: Multi-colour cover
- **WHEN** the cover's print file is opened in the slicer
- **THEN** it holds the body and the inlays as separate parts that the slicer can assign to different filaments, with the inlays flush with the lid's outer face

#### Scenario: Multi-colour power panel
- **WHEN** the power panel's print file is opened in the slicer
- **THEN** it holds the body and the inlays as separate parts that the slicer can assign to different filaments, with the inlays flush with its outer face

### Requirement: Sensor provisions
The mount SHALL reserve:
- a flat pad with two screw bosses for the I²C IMU breakout that `add-body-sensing` reads (on I²C1, GPIO26/27, with its interrupt on GPIO19, J6 pin 12), within 60 mm of the body's centre, with at least 10 mm between the breakout's outline and the servo converter's outline, and with a route to the Servo 2040's J6 header;
- a pass-through for four wires from the inside of the mount to below the frame top, for an I²C distance sensor under the body on the same bus;
- an entry for six end-stop signal wires and a shared ground, with a route to the Servo 2040's sensor header (all six analogue sensor inputs are the end-stops').

#### Scenario: IMU pad
- **WHEN** the deck is checked
- **THEN** the IMU pad lies within 60 mm of the body's centre, its breakout outline overlaps no held part, and at least 10 mm separates that outline from the servo converter's outline

#### Scenario: Pass-through over open frame
- **WHEN** the pass-through is checked against the frame top's model
- **THEN** it opens onto free space below the deck

#### Scenario: End-stop entry
- **WHEN** the end-stop entry is checked
- **THEN** it takes seven wires, and its reserved route reaches the Servo 2040's sensor header from the side the header takes its wires from

## ADDED Requirements

### Requirement: Servo lead entry
The 18 servo leads come up from inside the frame through the frame top's two side openings (the floor openings between the spokes on the left and on the right; the centre hole stays empty). No lead SHALL be threaded through the deck: over each side opening the deck SHALL have an opening as large as the frame top's side opening and the mount's parts allow, continuing as a lay-in slot to the deck's outer edge, so that the leads, with their factory plugs fitted, are laid in sideways. Each slot SHALL be at least as wide as a servo plug's housing is thick (`SERVO_PLUG_SECTION`, nominal 8 × 4 mm, in the measurements table) and is closed after wiring by a printed retainer, screwed or clipped to the deck, that holds the bundle without pinching it. Each opening, and every section of the route from it to the Servo 2040's servo header, SHALL pass a servo plug's housing (by `SERVO_PLUG_LENGTH`, nominal 15 mm) and have a cross-section of at least 1.5 times the leads it carries (`SERVO_LEAD_SECTION` each, nominal 3.0 × 1.2 mm; 9 leads per side). Every printed edge a lead bears on (the openings' and slots' rims, the retainer, the route's turns) SHALL be chamfered or rounded by at least 1 mm. No printed part of the deck or the holders SHALL stand across an opening or its slot, and the cover, with the lid on or off, SHALL leave the openings, the slots' retainers and the routes clear.

#### Scenario: Openings over the frame's side windows
- **WHEN** the deck is checked against the frame top's model
- **THEN** each deck opening overlaps a side opening of the frame top by at least the plug housing's section, and no printed part stands across it

#### Scenario: Leads laid in, not threaded
- **WHEN** each opening's lay-in slot is checked
- **THEN** it runs from the opening to the deck's outer edge with no printed or held part across it, at least as wide as the plug housing is thick, and its retainer closes it without entering the space of the leads it holds

#### Scenario: A plug passes
- **WHEN** a body of the plug housing's size is swept along each servo lead route from its opening to the Servo 2040's servo header
- **THEN** it meets no printed or held part

#### Scenario: Room for the bundle
- **WHEN** each opening and each route section is checked
- **THEN** its cross-section is at least 1.5 times the section of the leads it carries

#### Scenario: Missing entry fails the build
- **WHEN** the deck is closed over either side opening, an opening has no lay-in slot to the edge, or an opening or slot is narrower than the plug housing
- **THEN** the build fails, naming the opening, the slot or the route section

### Requirement: Power panel
The battery inlet and the servo power switch SHALL be held in a power panel. The panel SHALL be a separate printed part fixed to the deck, its face showing through an opening in the cover's wall, so that the cover lifts off without it.
- **Inlet:** an Amass XT60E-M male panel-mount inlet, screwed to the panel through its flange.
- **Clamp:** a clamp behind the inlet SHALL hold its wires, so that a pull on the wires does not reach the solder joints.
- **Switch:** the KCD4 rocker SHALL snap into a cut-out whose wall is 1 mm thick, within a pocket round the cut-out. The panel elsewhere SHALL keep its full wall thickness.
- **Depth:** behind the switch, a clear space at least 47 mm deep, measured from the panel's inner face, SHALL be kept free for its body and the first bend of its 12 AWG wires.
- **Keep-clear:** the panel SHALL be recessed far enough that the mated battery plug and its lead's first bend stay inside the legs' keep-clear region.
- **Sizes:** the cut-outs' sizes SHALL be named measurements. The documentation SHALL give the starting sizes and the test print that confirms them.

#### Scenario: Switch snaps in
- **WHEN** the KCD4 is pushed into the panel's cut-out
- **THEN** its clips pass the 1 mm wall and hold it, and it does not push out when the rocker is switched

#### Scenario: Depth behind the switch
- **WHEN** the layout is checked
- **THEN** no printed or held part enters the switch's 47 mm clear space, other than the switch and its wires' route

#### Scenario: Plug within the legs' sweep
- **WHEN** the mated battery plug and its lead's first bend are checked
- **THEN** they lie inside the legs' keep-clear region

### Requirement: Power chain with the servos switched off
The mount's routes and terminals SHALL carry this power chain: the inlet, the fuse, the + splitter, the switch, the servo converter, and the Servo 2040's servo terminals, with the pack's negative through the − splitter. The buck converter SHALL take its input from the + splitter, before the switch, and SHALL return its input and output negatives to the Servo 2040's logic ground on J6. The pack's negative SHALL reach the Servo 2040 only through the − splitter, the servo converter and the screw terminals, so that no logic wire carries servo return current; the build SHALL fail, naming the route, when any route other than the inlet's negative and the servo converter's input ends at the − splitter. The buck SHALL feed both the Servo 2040's logic, on J6 pin 17 through the Schottky diode, and the bridge's 5 V (VBUS) header pin. The bridge board joins its USB-C VBUS to that header pin with nothing to block back-feed, so the bridge's 5 V feed SHALL have an inline connector on its route that disconnects it, outside the bridge board's footprint and reachable with the cover off without reaching under the board; the build SHALL fail when a part enters that connector's access envelope; and the documentation SHALL state that the feed is disconnected before the bridge's USB-C port goes to a computer. The divider SHALL take the pack voltage from the + splitter, before the switch. With the battery plugged in and the switch off, the Servo 2040 and the bridge SHALL stay powered, and the servo terminals SHALL carry no voltage. With the switch off the Servo 2040's reverse-polarity FET (Q2, gated from the servo supply) is off and the logic return current crosses its body diode, so the documentation SHALL state how far the reported pack voltage then lies below a meter's reading, as measured at the fit check.

#### Scenario: Servos switched off
- **WHEN** the battery is plugged in and the switch is off
- **THEN** the Servo 2040 and the bridge run and link, the robot's telemetry still reports the pack voltage, the servo terminals read 0 V, and the difference between the reported pack voltage and a meter's reading is recorded in the documentation

#### Scenario: Logic negative on the − splitter
- **WHEN** the layout ends the buck's negative route at the − splitter
- **THEN** the build fails and names that route

#### Scenario: One ground path
- **WHEN** the battery is unplugged and the servo converter's input wires are taken out of the − splitter
- **THEN** a meter in continuity mode shows no continuity between the − splitter and J6's GND

#### Scenario: Computer on the Servo 2040's USB, battery out
- **WHEN** the battery is unplugged and a computer is connected to the Servo 2040's USB-C port
- **THEN** no current flows from the USB port back into the buck converter's output

#### Scenario: Flashing the bridge
- **WHEN** the cover is off and the bridge's USB-C port is to be connected to a computer
- **THEN** the bridge's 5 V feed is first disconnected at its inline connector without tools or soldering, and without reaching under the board, the computer is connected, and the feed is reconnected after the computer is unplugged

### Requirement: Bridge screen in a recessed bezel
The bridge's screen SHALL show through a window in the lid, recessed below the lid's top inside a bezel whose sides slope at 45° to the lid. The window's opening at the screen SHALL be no smaller than the screen's active area. The screen SHALL sit below the bumpers' tops, and below the lid's top by at least the bezel depth the documentation states. The board SHALL rest on supports that bear only where the board has no parts. Pressing the screen SHALL NOT move the board.

#### Scenario: Screen fully visible
- **WHEN** the window is checked against the screen's active area
- **THEN** rays straight up from every point of the active area leave the cover without meeting it

#### Scenario: Pressing the screen
- **WHEN** a 5 N press (about a firm touch) is applied to the screen's centre with the cover on
- **THEN** the board does not move on its supports: no gap opens between the board and any standoff that admits a 0.2 mm feeler gauge, and the screen's centre deflects by at most 0.5 mm

### Requirement: Markings
The mount's markings SHALL be flush inlays or engravings, never raised on a face that prints on the bed. Their strokes SHALL be at least 0.8 mm wide, and no stroke engraved into a face that prints on the bed SHALL be wider than 3 mm. The markings SHALL include:
- the inlet's polarity and its supply (2S);
- the switch's on and off positions and its function (servo power);
- a hazard stripe beside the power panel;
- the robot's name.

#### Scenario: Marking widths
- **WHEN** the markings are checked
- **THEN** every stroke is at least 0.8 mm wide, and no engraved stroke on a bed face is wider than 3 mm

#### Scenario: Switch positions readable
- **WHEN** the power panel is fitted
- **THEN** the switch's on and off positions and the words for servo power are marked next to the rocker

### Requirement: Splitter polarity
Battery + and battery − SHALL each have their own WAGO 221-420 block: the + splitter and the − splitter. All ten clamps of a 221-420 are one potential, so one block SHALL never carry both polarities. Before the first wiring, a continuity check SHALL confirm that all ten clamps of each block are common. Each block SHALL sit in its own pocket, which seats it only with its levers towards the access side. A printed wall at least as high as the blocks SHALL separate the two pockets. The deck, a single-colour part, SHALL carry an engraved `+` beside the + splitter's pocket and an engraved `−` beside the − splitter's, each pocket on the side of the inlet's terminal of the same polarity, and the + splitter block itself SHALL carry an orange mark (paint or tape, not a printed part). The build SHALL check that every positive route ends at the + splitter and every negative route at the − splitter, and SHALL fail, naming the route, when a route ends at the other block.

#### Scenario: Route to the wrong block
- **WHEN** the layout ends a positive route at a clamp of the − splitter
- **THEN** the build fails and names that route

#### Scenario: Clamps confirmed common
- **WHEN** a meter in continuity mode is put between any two clamps of one unwired block
- **THEN** it shows continuity for every pair, confirming the block is one potential

#### Scenario: Blocks kept apart
- **WHEN** the deck is checked
- **THEN** the two pockets are separated by a wall at least as high as the blocks, and each is marked with its polarity

### Requirement: Heat-set insert holes
Every hole that takes one of the ordered M3 × 4.6 × 4.0 heat-set inserts (knurl Ø4.6, core Ø4.00, lead-in Ø3.9, length 4.0, per the insert's datasheet) SHALL be a tapered cavity, as Markforged's heat-set insert guide describes: the depth of the insert (4.0 mm), Ø4.00 at the mouth (the insert's core) narrowing to Ø3.90 at the bottom (its lead-in), so the plastic the insert melts and displaces is pushed in round its knurl. Below the cavity a relief hole of the screw's clearance diameter (Ø3.4) SHALL continue at least 1.0 mm, for the screw's tip and the excess plastic. The cavity's mouth SHALL have no chamfer, so the installed insert sits flush with the face. At least 2.0 mm of material SHALL surround the cavity on every side, and below the relief hole's end unless the relief hole runs through the part; where a part cannot give 2.0 mm, the design SHALL say why and use a smaller insert. A cavity whose axis is vertical as printed SHALL be preferred; a cavity whose axis is horizontal as printed SHALL be a teardrop pointing up as printed, as every horizontal hole is. Where a joint is pulled hard, the insert SHOULD go in from the side away from the mating part, so the load seats the insert's taper against the cavity's. The diameters and depths SHALL be named measurements, so the test print in the hardware checks can correct them. Every such cavity SHALL be declared by name in the design, and every screw position that takes such an insert SHALL have one. The build SHALL check each declared cavity's mouth and bottom diameters, depth, relief hole and surrounding material, and SHALL fail naming the cavity that misses one, or naming the screw position that has no declared cavity.

#### Scenario: Cavity without its taper
- **WHEN** an insert cavity is modelled as a straight Ø4.00 bore
- **THEN** the insert-hole check fails, naming the cavity and the Ø3.90 bottom diameter it lacks

#### Scenario: Horizontal insert cavity
- **WHEN** a bumper's insert cavity runs horizontally as printed
- **THEN** it is a teardrop pointing up as printed, and the overhang check passes on it

#### Scenario: Thin wall round an insert
- **WHEN** an insert cavity sits 1.6 mm from a part's outer face
- **THEN** the insert-hole check fails, naming the cavity and the 2.0 mm minimum

#### Scenario: Insert position without a declared cavity
- **WHEN** a screw position that takes an M3 × 4.6 × 4.0 insert has no declared insert cavity, for example a bumper's hole drawn as a straight Ø4.4 bore
- **THEN** the insert-hole check fails, naming the screw position
