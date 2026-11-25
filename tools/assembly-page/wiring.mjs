// Fig 4: the electronics laid out on a bench and wired as docs/wiring.md
// wires them. The modules are drawn at their measured sizes
// (hardware/spooder-electronics-mount/measurements.py); the Servo 2040's
// header, terminal and J6 positions are its drawing's, and the T-Display's
// pins follow its KiCad footprint (hardware/lilygo-t-display/kicad). The
// layout on the bench is chosen so every wire shows; on the robot the same
// modules sit on the deck (Fig 2).
//
// Measured: the outlines of the SZBK07, LM2596, Servo 2040, T-Display, XT60,
// fuse holder and diode, and the Servo 2040's header, EXT and J6 positions.
// Assumed, for the picture only: the battery's size (a typical 2S 5000 mAh
// pack, 138 x 46 x 25 mm), the switch, and the parts drawn on each module
// (heatsink fins, inductors, trimmers, standoffs). The T-Display's 5V end is
// taken as its USB end.
import * as k from "./kit/iso-kit.mjs";
import * as G from "./kit/lathe.mjs";
import { tubePieces, tubeSvg } from "./kit/tube.mjs";
import * as A from "./kit/audit.mjs";
import { compose, translation, pointsOf } from "./render.mjs";

const PCB = 1.6;
const PITCH = 2.54;

// Module positions on the bench (x right, y back, z up), mm.
const S2 = { x: 40, y: 20, z: 6 }; // Servo 2040 corner (0, 0), on 6 mm standoffs
const SZ = { x: 30, y: -70, w: 60, d: 54, h: 28 }; // SZBK07 envelope; input end at x0, output at x1
const LM = { x: -40, y: -5, w: 20, d: 45, z: 5 }; // LM2596 PCB on 5 mm standoffs; input at y0, output at y1
const TD = { x: -110, y: -10, z: 9 }; // T-Display, turned 180°: PCB x -110..-84.84, y -10..41.48
const BAT = { x: -168, y: -150, w: 138, d: 46, h: 25, r: 4 }; // behind the modules, its lead out of its front face
const XT = { x: -62, y: -58, w: 16, d: 15.5, h: 8.2 }; // socket body; mating face at x0, cups beyond x1
const FUSE = { x: -20, y: -36, w: 35, r: 5 }; // inline holder along x, axis at y, z = r
const SW = { x: -74, y: -2, w: 12, d: 8, h: 7, r: 1 }; // drive mode switch
const DIODE = { x: -8, y: 50, w: 5.2, r: 1.35 };
const SERVO_AT = [56, 118, 0];

const s2 = (x, y, z = S2.z + PCB) => [S2.x + x, S2.y + y, z];
const j6 = (n) => s2(34.81 + (9 - n) * PITCH, 1.5);
// The T-Display is turned 180° on the bench: its STEP frame's (x, y) lands at
// (TD.x - x, TD.y + 51.48 - y), so its row 0 (x -23.9, with 5V) faces +x.
export const TD_PINS = { "5V": 1, GND: 2, GPIO27: 3, GPIO26: 4, GPIO32: 7 };

/** The modules: items for the recorder, each a list of solids and lines. */
function modules(P) {
  const out = [];
  const put = (name, at, svg, shapes) => out.push({ name, at, svg, shapes });
  const slab = (plan, z, h, tone = "mid", opts = {}) => ({ svg: k.solidSvg(k.slabOf(plan, z, h, P, opts.steps ?? 3, opts.bevel ?? 0), { tone, inner: opts.inner }), shape: A.slab(plan, z, h, {}, opts.steps ?? 3) });
  const cyl = (cx, cy, r, z, h, tone = "mid") => ({ svg: k.solidSvg(k.cylinder(cx, cy, r, z, h, P, 24), { tone }), shape: A.cylinder(cx, cy, r, z, h) });
  const dots = (pts, size = 0.45, tone = "mid") => k.dotsSvg(k.pointsAt(pts, P), { size, tone });
  const group = (name, parts, extra = "") => put(name, parts.at, parts.list.map((p) => p.svg).join("") + extra, parts.list.map((p) => p.shape));

  // The bench: a plate on feet, a groove and corner screws.
  const BENCH = { x: -184, y: -166, w: 344, d: 304, r: 10 };
  const bench = slab(BENCH, -10, 10, "lo", { steps: 8, bevel: 1.2, inner: k.lineSvg(k.planOutline(k.insetPlan(BENCH, 6), 0, P), { tone: "faint" }) });
  put("bench", [BENCH.x + BENCH.w / 2, BENCH.y + BENCH.d / 2, -5], `<g class="sp-bench">` + bench.svg + `</g>` + dots(k.corners(BENCH, 14).map(([x, y]) => [x, y, 0]), 0.6), [{ ...bench.shape, ground: true, name: "stand.bench" }]);

  // Battery: a 2S LiPo in its sleeve, its lead out of the right end.
  const bat = slab(BAT, 0, BAT.h, "mid", { steps: 6, bevel: 1 });
  const label = { x: BAT.x + 40, y: BAT.y + 8, w: 70, d: 30, r: 2 };
  group("battery", { at: [BAT.x + BAT.w / 2, BAT.y + BAT.d / 2, BAT.h / 2], list: [bat, slab(label, BAT.h, 0.4, "lo")] }, k.lineSvg(k.lineOnTop([label.x + 6, label.y + 22], [label.x + 56, label.y + 22], BAT.h + 0.4, P), { tone: "lo", free: true }) + k.lineSvg(k.lineOnTop([label.x + 6, label.y + 15], [label.x + 44, label.y + 15], BAT.h + 0.4, P), { tone: "faint", free: true }));

  // XT60: the battery's plug in the robot's socket.
  const plug = slab({ x: XT.x - 18, y: XT.y + 0.5, w: 18, d: XT.d - 1, r: 1.5 }, 0, XT.h - 0.6, "mid");
  const socket = slab({ x: XT.x, y: XT.y, w: XT.w, d: XT.d, r: 1.5 }, 0, XT.h, "hi", { bevel: 0.4 });
  const cups = [0, 1].map((i) => slab({ x: XT.x + XT.w, y: XT.y + 2 + i * 6.5, w: 7, d: 5, r: 1 }, 1.5, 5, "mid"));
  group("xt60", { at: [XT.x, XT.y + XT.d / 2, XT.h / 2], list: [plug, socket, ...cups] });

  // Inline fuse holder along x.
  const F = G.frameOf([FUSE.x, FUSE.y, FUSE.r], [1, 0, 0], [0, 1, 0], [0, 0, 1]);
  const fuseBody = G.solidOf([[0, 3.2], [3, 3.2], [4, FUSE.r], [15, FUSE.r], [16.5, FUSE.r - 0.8], [18.5, FUSE.r - 0.8], [20, FUSE.r], [31, FUSE.r], [32, 3.2], [FUSE.w, 3.2]], F, P);
  put("fuse", [FUSE.x + FUSE.w / 2, FUSE.y, FUSE.r], k.solidSvg(fuseBody, { tone: "hi" }), [A.solid(F, [[0, 3.2], [3, 3.2], [4, FUSE.r], [31, FUSE.r], [32, 3.2], [FUSE.w, 3.2]])]);

  // SZBK07: a PCB with two heatsinks, an inductor, the trimmers and a terminal block at each end.
  const szPcb = slab({ x: SZ.x, y: SZ.y, w: SZ.w, d: SZ.d, r: 1 }, 4, PCB, "lo");
  const legs = k.corners({ x: SZ.x, y: SZ.y, w: SZ.w, d: SZ.d }, 3).map(([x, y]) => cyl(x, y, 1.6, 0, 4, "lo"));
  const fins = [];
  for (const [hx, hy] of [[SZ.x + 14, SZ.y + 6], [SZ.x + 14, SZ.y + 32]])
    for (let f = 0; f < 7; f++) fins.push(slab({ x: hx + f * 3.6, y: hy, w: 1.4, d: 16, r: 0.3 }, 5.6, SZ.h - 5.6, "mid"));
  const coil = cyl(SZ.x + 47, SZ.y + 27, 7, 5.6, 11, "mid");
  const trims = [0, 1, 2].map((i) => slab({ x: SZ.x + 40 + i * 5.5, y: SZ.y + 4, w: 4.5, d: 9, r: 0.6 }, 5.6, 9.5, "hi"));
  const blocks = [SZ.x + 1, SZ.x + SZ.w - 9].map((x) => slab({ x, y: SZ.y + 17, w: 8, d: 20, r: 0.8 }, 5.6, 9, "hi"));
  const screws = [SZ.x + 5, SZ.x + SZ.w - 5].flatMap((x) => [SZ.y + 22, SZ.y + 32].map((y) => [x, y, 14.6]));
  group("szbk07", { at: [SZ.x + SZ.w / 2, SZ.y + SZ.d / 2, 10], list: [...legs, szPcb, ...fins, coil, ...trims, ...blocks] }, dots(screws, 0.9, "hi"));

  // LM2596: a PCB on standoffs, the regulator, an inductor and the trimmer.
  const lmPlan = { x: LM.x, y: LM.y, w: LM.w, d: LM.d, r: 1 };
  const lmPcb = slab(lmPlan, LM.z, PCB, "lo");
  const lmLegs = [[LM.x + 2.5, LM.y + 7], [LM.x + 17.5, LM.y + 38]].map(([x, y]) => cyl(x, y, 2, 0, LM.z, "lo"));
  const chip = slab({ x: LM.x + 4, y: LM.y + 6, w: 10, d: 9, r: 0.4 }, LM.z + PCB, 4.4, "mid");
  const ind = cyl(LM.x + 10, LM.y + 25, 6, LM.z + PCB, 7, "mid");
  const pot = slab({ x: LM.x + 12, y: LM.y + 34, w: 6, d: 9, r: 0.5 }, LM.z + PCB, 6, "hi");
  const caps = [[LM.x + 4.5, LM.y + 38], [LM.x + 5, LM.y + 18]].map(([x, y]) => cyl(x, y, 3.2, LM.z + PCB, 9, "mid"));
  group("lm2596", { at: [LM.x + LM.w / 2, LM.y + LM.d / 2, LM.z + 4], list: [...lmLegs, lmPcb, chip, ind, pot, ...caps] }, dots([[LM.x + 3, LM.y + 1.6], [LM.x + 17, LM.y + 1.6], [LM.x + 3, LM.y + LM.d - 1.6], [LM.x + 17, LM.y + LM.d - 1.6]].map(([x, y]) => [x, y, LM.z + PCB]), 0.7, "hi"));

  // Schottky diode along x, its band at the cathode (the J6 end).
  const D = G.frameOf([DIODE.x, DIODE.y, 3], [1, 0, 0], [0, 1, 0], [0, 0, 1]);
  put("diode", [DIODE.x + 2.6, DIODE.y, 3], k.solidSvg(G.solidOf([[0, DIODE.r], [DIODE.w - 1, DIODE.r], [DIODE.w - 1, DIODE.r + 0.05], [DIODE.w, DIODE.r + 0.05]], D, P), { tone: "hi" }) + k.lineSvg(G.arcOf(D, DIODE.w - 1, DIODE.r, P), { tone: "lo" }), [A.disc(D, 0, DIODE.w, DIODE.r)]);

  // Servo 2040: PCB on four standoffs, the servo header in three groups of six columns, the EXT terminal, J6, USB-C, the RP2040.
  const s2Plan = { x: S2.x, y: S2.y, w: 62, d: 42, r: 1.5 };
  const s2Legs = [[2.7, 2.7], [59.3, 2.7], [2.7, 39.3], [59.3, 39.3]].map(([x, y]) => cyl(S2.x + x, S2.y + y, 2.4, 0, S2.z, "lo"));
  const s2Pcb = slab(s2Plan, S2.z, PCB, "lo", { bevel: 0.3 });
  const zTop = S2.z + PCB;
  const headers = [0, 1, 2].map((g) => slab({ x: S2.x + 7.25 + g * 17.4 - 1.27, y: S2.y + 35.56 - 1.27, w: 6 * PITCH, d: 3 * PITCH, r: 0.3 }, zTop, 2.5, "mid"));
  const pins = [];
  for (let g = 0; g < 3; g++) for (let c = 0; c < 6; c++) for (const row of [35.56, 38.1, 40.64]) pins.push(s2(7.25 + g * 17.4 + c * PITCH, row, zTop + 2.5));
  const ext = slab({ x: S2.x + 58.1 - 3, y: S2.y + 28 - 4.6, w: 6, d: 9.2, r: 0.6 }, zTop, 8, "hi");
  const sensor = slab({ x: S2.x + 58.1 - 3.8, y: S2.y + 16.3 - 7.6, w: 7.6, d: 15.2, r: 0.3 }, zTop, 2.5, "mid");
  const usb = slab({ x: S2.x - 1.2, y: S2.y + 21 - 4.5, w: 7.5, d: 9, r: 1 }, zTop, 3.2, "hi");
  const mcu = slab({ x: S2.x + 22, y: S2.y + 12, w: 7, d: 7, r: 0.3 }, zTop, 0.9, "mid");
  const j6pads = Array.from({ length: 17 }, (_, i) => j6(i + 1));
  group("servo2040", { at: [S2.x + 31, S2.y + 21, zTop], list: [...s2Legs, s2Pcb, ...headers, ext, sensor, usb, mcu] }, dots(pins, 0.35, "hi") + dots(j6pads, 0.45, "mid") + dots([s2(58.1, 28 - 1.75, zTop + 8), s2(58.1, 28 + 1.75, zTop + 8)], 0.9, "hi"));

  // T-Display: PCB, screen, two buttons, both header rows.
  const tdPlan = { x: TD.x, y: TD.y, w: 25.16, d: 51.48, r: 1 };
  const tdPcb = slab(tdPlan, TD.z, 1.01, "lo");
  const tdLegs = [[TD.x + 4, TD.y + 4], [TD.x + 21, TD.y + 4], [TD.x + 4, TD.y + 47], [TD.x + 21, TD.y + 47]].map(([x, y]) => cyl(x, y, 1.8, 0, TD.z, "lo"));
  const screen = slab({ x: TD.x + 3.84 + 0, y: TD.y + 51.48 - 42.65, w: 17.6, d: 32, r: 0.6 }, TD.z + 1.01, 1.56, "mid");
  const glass = { x: TD.x + 5, y: TD.y + 51.48 - 41.2, w: 15.3, d: 28.8, r: 0.4 };
  const tdUsb = slab({ x: TD.x + 8.6, y: TD.y + 51.48 - 1.2, w: 8, d: 3.2, r: 1 }, TD.z + 1.01, 3.2, "hi");
  const buttons = [[-22.05, -19.28, 1.45, 5.44], [-5.56, -2.79, 1.3, 5.28]].map(([x0, x1, y0, y1]) => slab({ x: TD.x - x1, y: TD.y + 51.48 - y1, w: x1 - x0, d: y1 - y0, r: 0.5 }, TD.z + 1.01, 2, "hi"));
  const rows = [];
  for (const rx of [23.9, 0.99]) for (let n = 0; n < 12; n++) rows.push([TD.x + rx, TD.y + 51.48 - (16.1 + n * PITCH), TD.z + 1.01]);
  group(
    "t-display",
    { at: [TD.x + 12.6, TD.y + 25.7, TD.z], list: [...tdLegs, tdPcb, screen, tdUsb, ...buttons] },
    `<path class="sp-screen" d="${k.planOutline(glass, TD.z + 2.58, P, 3)}"/>` + dots(rows, 0.45, "hi"),
  );

  // Drive mode switch: a latching toggle on a small base.
  const swBase = slab(SW, 0, SW.h, "mid", { bevel: 0.4 });
  const bush = cyl(SW.x + SW.w / 2, SW.y + SW.d / 2, 2.4, SW.h, 2.2, "hi");
  const lever = slab({ x: SW.x + SW.w / 2 - 0.9, y: SW.y + SW.d / 2 - 0.9, w: 1.8, d: 1.8, r: 0.8 }, SW.h + 2.2, 7, "hi");
  group("switch", { at: [SW.x + SW.w / 2, SW.y + SW.d / 2, SW.h], list: [swBase, bush, lever] });
  return out;
}

/** Wire ends: [x, y, z] of each terminal. */
function terminals() {
  return {
    batPlus: [BAT.x + BAT.w - 14, BAT.y + BAT.d, 12],
    batMinus: [BAT.x + BAT.w - 24, BAT.y + BAT.d, 12],
    plugPlus: [XT.x - 18, XT.y + 11, 4],
    plugMinus: [XT.x - 18, XT.y + 4.5, 4],
    cupPlus: [XT.x + XT.w + 7, XT.y + 11, 4],
    cupMinus: [XT.x + XT.w + 7, XT.y + 4.5, 4],
    fuseIn: [FUSE.x, FUSE.y, FUSE.r],
    fuseOut: [FUSE.x + FUSE.w, FUSE.y, FUSE.r],
    szInPlus: [SZ.x + 1, SZ.y + 32, 12],
    szInMinus: [SZ.x + 1, SZ.y + 22, 12],
    szOutPlus: [SZ.x + SZ.w - 1, SZ.y + 32, 12],
    szOutMinus: [SZ.x + SZ.w - 1, SZ.y + 22, 12],
    extPlus: s2(58.1 + 3, 28 + 1.75, S2.z + PCB + 4),
    extMinus: s2(58.1 + 3, 28 - 1.75, S2.z + PCB + 4),
    lmInPlus: [LM.x + 3, LM.y + 1.6, LM.z + PCB],
    lmInMinus: [LM.x + 17, LM.y + 1.6, LM.z + PCB],
    lmOutPlus: [LM.x + 3, LM.y + LM.d - 1.6, LM.z + PCB],
    lmOutMinus: [LM.x + 17, LM.y + LM.d - 1.6, LM.z + PCB],
    diodeA: [DIODE.x, DIODE.y, 3],
    diodeK: [DIODE.x + DIODE.w, DIODE.y, 3],
    td: (name) => [TD.x + 23.9, TD.y + 51.48 - (16.1 + (TD_PINS[name] - 1) * PITCH), TD.z + 1.01],
    j6,
    swA: [SW.x + SW.w, SW.y + 2.5, 3.5],
    swB: [SW.x + SW.w, SW.y + 5.5, 3.5],
    header: (col, row) => s2(7.25 + col * PITCH, [35.56, 38.1, 40.64][row], S2.z + PCB + 2.5),
  };
}

const lift = (p, z) => [p[0], p[1], z];

/** The wires: step, colour, radius and the route's corners (terminal to terminal). */
function wires() {
  const t = terminals();
  const W = [];
  const add = (step, colour, r, pts) => W.push({ step, colour, r, pts });
  const H = 16; // wires run above the boards
  // Battery to XT60 plug (part of the pack).
  add("battery", "red", 1.1, [t.batPlus, [t.batPlus[0], t.batPlus[1] + 10, 12], [t.plugPlus[0] - 12, t.plugPlus[1], 4], t.plugPlus]);
  add("battery", "black", 1.1, [t.batMinus, [t.batMinus[0], t.batMinus[1] + 6, 12], [t.plugMinus[0] - 18, t.plugMinus[1], 4], t.plugMinus]);
  // XT60 + through the fuse to the SZBK07; XT60 − straight to it.
  add("battery", "red", 1.1, [t.cupPlus, [t.cupPlus[0] + 6, t.cupPlus[1], 4], [t.cupPlus[0] + 6, FUSE.y, FUSE.r], t.fuseIn]);
  add("battery", "red", 1.1, [t.fuseOut, [t.fuseOut[0] + 6, FUSE.y, FUSE.r], [t.fuseOut[0] + 6, t.szInPlus[1], 12], t.szInPlus]);
  add("battery", "black", 1.1, [t.cupMinus, [t.cupMinus[0] + 30, t.cupMinus[1], 4], [t.cupMinus[0] + 30, t.szInMinus[1], 12], t.szInMinus]);
  // SZBK07 6 V out to the Servo 2040's terminals.
  add("servo-rail", "red", 1.1, [t.szOutPlus, [SZ.x + SZ.w + 14, t.szOutPlus[1], 12], [SZ.x + SZ.w + 14, t.extPlus[1], t.extPlus[2]], t.extPlus]);
  add("servo-rail", "black", 1.1, [t.szOutMinus, [SZ.x + SZ.w + 20, t.szOutMinus[1], 12], [SZ.x + SZ.w + 20, t.extMinus[1], t.extMinus[2]], t.extMinus]);
  // Fuse out to the LM2596's input; LM2596 5 V through the diode to J6 pin 17, and to the T-Display's 5V.
  add("logic", "red", 0.6, [lift(t.fuseOut, FUSE.r + 4), [t.fuseOut[0] - 4, FUSE.y + 8, 10], [t.lmInPlus[0], FUSE.y + 8, 10], t.lmInPlus]);
  add("logic", "black", 0.6, [t.lmInMinus, lift(t.lmInMinus, H), [t.j6(5)[0], t.lmInMinus[1], H], [t.j6(5)[0], t.j6(5)[1] - 6, H], t.j6(5)]);
  add("logic", "red", 0.6, [t.lmOutPlus, lift(t.lmOutPlus, H), [t.lmOutPlus[0], DIODE.y, H], [DIODE.x - 4, DIODE.y, 3], t.diodeA]);
  add("logic", "red", 0.6, [t.diodeK, [DIODE.x + DIODE.w + 4, DIODE.y, 3], [t.j6(17)[0], DIODE.y, H], [t.j6(17)[0], t.j6(17)[1] - 6, H], t.j6(17)]);
  add("logic", "red", 0.6, [t.lmOutPlus, [t.lmOutPlus[0] - 6, t.lmOutPlus[1], H - 3], [t.td("5V")[0] + 8, t.td("5V")[1], H - 3], t.td("5V")]);
  add("logic", "black", 0.6, [t.lmOutMinus, lift(t.lmOutMinus, H + 3), [t.j6(11)[0], t.lmOutMinus[1], H + 3], [t.j6(11)[0], t.j6(11)[1] - 6, H], t.j6(11)]);
  // Bridge link: GPIO27 -> pin 13, GPIO26 <- pin 14, GND -> pin 16.
  const linkY = 12;
  [["GPIO27", 13, "yellow"], ["GPIO26", 14, "blue"], ["GND", 16, "black"]].forEach(([pin, n, colour], i) => {
    const a = t.td(pin);
    const b = t.j6(n);
    add("link", colour, 0.55, [a, [a[0] + 5 + i * 2, a[1], H + 6], [a[0] + 5 + i * 2, linkY - i * 2.4, H + 6], [b[0], linkY - i * 2.4, H + 6], [b[0], b[1] - 2, H], b]);
  });
  // Drive mode switch between GPIO32 and GND.
  add("switch", "white", 0.5, [t.swA, [t.swA[0] + 4, t.swA[1], 3.5], [t.td("GPIO32")[0] + 3, t.td("GPIO32")[1], 6], t.td("GPIO32")]);
  add("switch", "black", 0.5, [t.swB, [t.swB[0] + 2, t.swB[1] + 6, 4], [t.td("GND")[0] + 3.5, t.td("GND")[1], 7], t.td("GND")]);
  // One servo's lead into output 1 (leg 1's coxa): signal, power, ground rows.
  [["orange", 0], ["red", 1], ["brown", 2]].forEach(([colour, row], i) => {
    const a = t.header(0, row);
    add("leads", colour, 0.6, [a, lift(a, a[2] + 6), [a[0] + i * 1.3, SERVO_AT[1] - 30, a[2] + 6], [SERVO_AT[0] + 2 + i * 1.3, SERVO_AT[1] - 14, 14], [SERVO_AT[0] + 2 + i * 1.3, SERVO_AT[1] - 6, 14]]);
  });
  return W;
}

export function wiringSpec(Gm) {
  const servoDef = Gm.parts.MG996R;
  const [lo, hi] = servoDef.bbox;
  const m = compose(translation([SERVO_AT[0] - (lo[0] + hi[0]) / 2, SERVO_AT[1] - (lo[1] + hi[1]) / 2, -lo[2]]), [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]);
  const extras = (P) => {
    const items = [];
    for (const mod of modules(P)) items.push({ at: mod.at, back: mod.name === "bench", piece: "modules", move: [0, 0, 40], svg: mod.svg, shapes: mod.shapes.map((s) => ({ ...s, name: s.name ?? mod.name })) });
    for (const [i, w] of wires().entries()) {
      const pts = G.fillet(w.pts, 2.8 * w.r + 1.5, 7, { P, tube: w.r });
      const pieces = tubePieces(pts, w.r, P, { maxLength: 22 });
      for (const piece of pieces)
        items.push({ at: piece.mid, piece: w.step, move: [0, 0, 26], svg: `<g class="sp-wire" data-colour="${w.colour}">${tubeSvg(piece, { tone: "lo" })}</g>`, shapes: [A.tube(piece.points, w.r, { name: `wire${i}`, limp: true })] });
      const ends = k.pointsAt([w.pts[0], w.pts[w.pts.length - 1]], P);
      items.push({ at: w.pts[0], piece: w.step, move: [0, 0, 26], svg: k.dotsSvg(ends, { size: 0.9, tone: "hi" }), shapes: [] });
    }
    return items;
  };
  return {
    id: "wiring",
    label: "Spooder's electronics laid out on a bench and wired: the 2S LiPo and its XT60, the 15 A fuse, the SZBK07 servo converter, the LM2596 logic converter with its Schottky diode, the Servo 2040, the T-Display bridge with its drive mode switch, and one MG996R on output 1.",
    width: 640,
    height: 480,
    azimuth: 118,
    elevation: 52,
    pad: 22,
    fit: [[-184, -166, -10], [160, -166, -10], [-184, 138, -10], [160, 138, -10], [-168, -150, 65], [120, 120, 75]],
    restFit: [[-184, -166, -10], [160, -166, -10], [-184, 138, -10], [160, 138, -10], [-168, -150, 30], [120, 120, 40]],
    restPad: 10,
    steps: [
      { id: "modules", name: "The modules", move: [0, 0, 40], parts: [{ part: "MG996R", label: "MG996R", m, def: servoDef }] },
      { id: "battery", name: "Battery input", parts: [] },
      { id: "servo-rail", name: "Servo rail, 6 V", parts: [] },
      { id: "logic", name: "Logic supply, 5 V", parts: [] },
      { id: "link", name: "Bridge link", parts: [] },
      { id: "switch", name: "Drive mode switch", parts: [] },
      { id: "leads", name: "Servo leads", parts: [] },
    ],
    extras,
  };
}
