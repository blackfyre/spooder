// Fig 4: the electronics laid out on a bench and wired as the electronics
// mount's power chain wires them (openspec electronics-mount-v2, "Layout
// follows the power flow" and "Power chain details"). The modules are drawn
// at the mount's named measurements (hardware/spooder-electronics-mount/
// measurements.json, passed on by extract.py as geometry.json's
// measurements); the Servo 2040's header, terminal and J6 positions are its
// drawing's. The layout on the bench is chosen so every wire shows; on the
// robot the same modules sit on the deck (Fig 2).
//
// From the measurements: the outlines of the XT60E-M inlet, the fuse holder,
// the two WAGO 221-420s and the two 221-413s, the KCD4 rocker, the servo
// converter (the JDHMBD 20 A SBEC), the XL4005-M buck, the Schottky diode's
// body, the divider's sleeve, the Servo 2040 and the Waveshare
// ESP32-S3-Touch-LCD-3.5 (its glass, its depth and its J8 header). Most of
// them are nominal until the change's measurement tasks; the drawing follows
// the file. Assumed, for the picture only: the battery's size (a typical 2S
// 5000 mAh pack, 138 x 46 x 25 mm), the parts drawn on each module (heatsink
// fins, inductors, trimmers, levers, standoffs), the inline connector's size,
// and where on J8 its four wires land: the guide names J8's pins by signal
// only (5 V (VBUS), GND, GPIO17, GPIO18), and waveshare-bridge task 8.1 finds
// the 5 V pin with a meter before any wire goes on. The bridge board lies
// screen down, so J8 shows.
import * as k from "./kit/iso-kit.mjs";
import * as G from "./kit/lathe.mjs";
import { tubePieces, tubeSvg } from "./kit/tube.mjs";
import * as A from "./kit/audit.mjs";
import { compose, translation } from "./render.mjs";

const PITCH = 2.54;

// The measurements the figure draws from; a missing one stops the build.
const NAMES = [
  "XT60E_FLANGE_LENGTH", "XT60E_FLANGE_WIDTH", "XT60E_FLANGE_THICKNESS", "XT60E_CONTACT_PITCH", "XT60E_OVERALL_DEPTH",
  "XT60E_TAIL_LENGTH", "XT60E_HOUSING_PROUD", "XT60E_HOUSING_WIDTH", "XT60E_HOUSING_HEIGHT", "XT60_PLUG_LENGTH",
  "FUSE_HOLDER_LENGTH", "FUSE_HOLDER_WIDTH", "FUSE_HOLDER_HEIGHT",
  "WAGO_221_420_LENGTH", "WAGO_221_420_WIDTH", "WAGO_221_420_HEIGHT",
  "WAGO_221_413_LENGTH", "WAGO_221_413_WIDTH", "WAGO_221_413_HEIGHT",
  "KCD4_CUTOUT_LENGTH", "KCD4_CUTOUT_WIDTH", "KCD4_BEZEL_LENGTH", "KCD4_BEZEL_WIDTH", "KCD4_FRONT_PROUD", "KCD4_BODY_DEPTH",
  "SBEC_LENGTH", "SBEC_WIDTH", "SBEC_HEIGHT",
  "XL4005_LENGTH", "XL4005_WIDTH", "XL4005_HEIGHT", "XL4005_HOLE_INSET",
  "SCHOTTKY_BODY_LENGTH", "SCHOTTKY_BODY_D", "DIVIDER_SLEEVE_D", "DIVIDER_SLEEVE_LENGTH",
  "S2040_LENGTH", "S2040_WIDTH", "S2040_PCB_THICKNESS", "S2040_HOLE_INSET",
  "WS35_GLASS_LENGTH", "WS35_GLASS_WIDTH", "WS35_GLASS_CORNER_R", "WS35_GLASS_THICKNESS", "WS35_OVERALL_HEIGHT",
  "WS35_GLASS_TO_PCB_BACK", "WS35_ACTIVE_LENGTH", "WS35_ACTIVE_WIDTH",
  "WS35_J8_LENGTH", "WS35_J8_WIDTH", "WS35_J8_EDGE_INSET", "WS35_J8_DEPTH",
];

export function measured(Gm) {
  const M = Gm.measurements ?? {};
  const missing = NAMES.filter((name) => typeof M[name] !== "number");
  if (missing.length) throw new Error(`the wiring figure needs the mount's measurements ${missing.join(", ")}`);
  return M;
}

// J8 is 2 x 16 at 2.54 mm. Drawn positions (column from the end nearer the
// buck, row): illustrative only, see the header comment.
export const J8_PINS = { "5V": [0, 0], GND: [1, 0], GPIO17: [7, 0], GPIO18: [8, 0] };

/** Where each module sits on the bench (x right, y back, z up), mm. */
export function layoutOf(M) {
  const L = {};
  L.BENCH = { x: -190, y: -190, w: 384, d: 330, r: 10 };
  L.BAT = { x: -176, y: -178, w: 138, d: 46, h: 25, r: 4 }; // its lead out of its front face
  // XT60E-M inlet: mating face at x, flange behind the housing's proud part, tails beyond.
  const tails = M.XT60E_TAIL_LENGTH;
  L.XT = { x: -12, cy: -110, depth: M.XT60E_OVERALL_DEPTH - tails, tails, w: M.XT60E_HOUSING_WIDTH, h: M.XT60E_HOUSING_HEIGHT,
    proud: M.XT60E_HOUSING_PROUD, flange: [M.XT60E_FLANGE_LENGTH, M.XT60E_FLANGE_WIDTH, M.XT60E_FLANGE_THICKNESS], pitch: M.XT60E_CONTACT_PITCH, plug: M.XT60_PLUG_LENGTH };
  L.XT.z = (M.XT60E_FLANGE_WIDTH - L.XT.h) / 2; // housing centred on the flange, the flange on the bench
  L.XT.plus = L.XT.cy + L.XT.pitch / 2; // the + contact
  L.XT.minus = L.XT.cy - L.XT.pitch / 2;
  L.XT.zc = L.XT.z + L.XT.h / 2;
  L.FUSE = { x: L.XT.x + L.XT.depth + tails + 9, y: L.XT.plus, w: M.FUSE_HOLDER_LENGTH, d: M.FUSE_HOLDER_WIDTH, h: M.FUSE_HOLDER_HEIGHT, r: M.FUSE_HOLDER_HEIGHT / 2 }; // along x, its leads at mid-height
  // The splitters: entry face at x, towards the fuse; the + one on the fuse's line.
  const wago = (x, cy) => ({ x, y: cy - M.WAGO_221_420_WIDTH / 2, w: M.WAGO_221_420_LENGTH, d: M.WAGO_221_420_WIDTH, h: M.WAGO_221_420_HEIGHT });
  L.PL = wago(L.FUSE.x + L.FUSE.w + 9, L.XT.plus);
  L.MN = wago(L.PL.x, L.XT.cy - 41);
  // The rocker stands on the bench, its face towards -y, its terminals at +y.
  L.SW = { x: L.PL.x + L.PL.w + 14, y: -150, bezel: [M.KCD4_BEZEL_LENGTH, M.KCD4_BEZEL_WIDTH], body: [M.KCD4_CUTOUT_LENGTH - 2, M.KCD4_CUTOUT_WIDTH - 2, M.KCD4_BODY_DEPTH], proud: M.KCD4_FRONT_PROUD };
  // The servo converter lies flat along y, its heatsink up: input leads out of its -y end, output pairs out of its +y end.
  L.BEC = { x: 145, y: -120, w: M.SBEC_WIDTH, d: M.SBEC_LENGTH, h: M.SBEC_HEIGHT };
  // The two 221-413s at the converter's output, entry faces towards it.
  const j = (x) => ({ x, y: L.BEC.y + L.BEC.d + 27, w: M.WAGO_221_413_LENGTH, d: M.WAGO_221_413_WIDTH, h: M.WAGO_221_413_HEIGHT });
  L.JP = j(L.BEC.x - 5);
  L.JM = j(L.JP.x + L.JP.w + 3.4);
  // The buck: input pads at its +x end, output pads at its -x end, on 3 mm standoffs.
  L.BK = { x: -20, y: -55, w: M.XL4005_LENGTH, d: M.XL4005_WIDTH, z: 3, h: M.XL4005_HEIGHT, inset: M.XL4005_HOLE_INSET };
  L.DIODE = { x: 20, y: 10, w: M.SCHOTTKY_BODY_LENGTH, r: M.SCHOTTKY_BODY_D / 2 };
  L.DIV = { x: 110, y: -40, d: M.DIVIDER_SLEEVE_LENGTH, r: M.DIVIDER_SLEEVE_D / 2 }; // along y: pack + in at y, tap and ground out at y + d
  L.S2 = { x: 40, y: 20, z: 6, w: M.S2040_LENGTH, d: M.S2040_WIDTH, pcb: M.S2040_PCB_THICKNESS, inset: M.S2040_HOLE_INSET };
  // The bridge board, screen down: its glass on the bench, J8 along its +y long edge.
  L.WS = { x: -150, y: -40, w: M.WS35_GLASS_LENGTH, d: M.WS35_GLASS_WIDTH, r: M.WS35_GLASS_CORNER_R, glass: M.WS35_GLASS_THICKNESS,
    back: M.WS35_GLASS_TO_PCB_BACK, height: M.WS35_OVERALL_HEIGHT, active: [M.WS35_ACTIVE_LENGTH, M.WS35_ACTIVE_WIDTH],
    j8: { w: M.WS35_J8_LENGTH, d: M.WS35_J8_WIDTH, inset: M.WS35_J8_EDGE_INSET, face: M.WS35_J8_DEPTH } };
  L.PLUG5 = { x: -52, y: -5, w: 14, d: 2.6, z: 6.7 }; // the bridge's 5 V lead's inline connector, a single-way housing pair
  L.SERVO_AT = [56, 118, 0];
  return L;
}

/** The modules: items for the recorder, each a list of solids and lines. */
function modules(P, L) {
  const out = [];
  const put = (name, at, svg, shapes) => out.push({ name, at, svg, shapes });
  const slab = (plan, z, h, tone = "mid", opts = {}) => ({ svg: k.solidSvg(k.slabOf(plan, z, h, P, opts.steps ?? 3, opts.bevel ?? 0), { tone, inner: opts.inner }), shape: A.slab(plan, z, h, {}, opts.steps ?? 3) });
  const cyl = (cx, cy, r, z, h, tone = "mid") => ({ svg: k.solidSvg(k.cylinder(cx, cy, r, z, h, P, 24), { tone }), shape: A.cylinder(cx, cy, r, z, h) });
  const along = (o, a, profile, tone = "mid") => {
    const u = Math.abs(a[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1];
    const F = G.frameOf(o, a, u, G.cross3(a, u));
    return { svg: k.solidSvg(G.solidOf(profile, F, P), { tone }), shape: A.solid(F, profile), F };
  };
  const dots = (pts, size = 0.45, tone = "mid") => k.dotsSvg(k.pointsAt(pts, P), { size, tone });
  const group = (name, parts, extra = "") => put(name, parts.at, parts.list.map((p) => p.svg).join("") + extra, parts.list.map((p) => p.shape));

  // The bench: a plate on feet, a groove and corner screws.
  const { BENCH } = L;
  const bench = slab(BENCH, -10, 10, "lo", { steps: 8, bevel: 1.2, inner: k.lineSvg(k.planOutline(k.insetPlan(BENCH, 6), 0, P), { tone: "faint" }) });
  put("bench", [BENCH.x + BENCH.w / 2, BENCH.y + BENCH.d / 2, -5], `<g class="sp-bench">` + bench.svg + `</g>` + dots(k.corners(BENCH, 14).map(([x, y]) => [x, y, 0]), 0.6), [{ ...bench.shape, ground: true, name: "stand.bench" }]);

  // Battery: a 2S LiPo in its sleeve, its lead out of its front face.
  const { BAT } = L;
  const bat = slab(BAT, 0, BAT.h, "mid", { steps: 6, bevel: 1 });
  const label = { x: BAT.x + 40, y: BAT.y + 8, w: 70, d: 30, r: 2 };
  group("battery", { at: [BAT.x + BAT.w / 2, BAT.y + BAT.d / 2, BAT.h / 2], list: [bat, slab(label, BAT.h, 0.4, "lo")] }, k.lineSvg(k.lineOnTop([label.x + 6, label.y + 22], [label.x + 56, label.y + 22], BAT.h + 0.4, P), { tone: "lo", free: true }) + k.lineSvg(k.lineOnTop([label.x + 6, label.y + 15], [label.x + 44, label.y + 15], BAT.h + 0.4, P), { tone: "faint", free: true }));

  // XT60E-M: the battery's plug in the panel inlet; flange, housing and solder tails.
  const { XT } = L;
  const [fl, fw, ft] = XT.flange;
  const plug = slab({ x: XT.x - XT.plug, y: XT.cy - XT.w / 2 + 0.5, w: XT.plug, d: XT.w - 1, r: 1.5 }, XT.z + 0.3, XT.h - 0.6, "mid");
  const housing = slab({ x: XT.x, y: XT.cy - XT.w / 2, w: XT.depth, d: XT.w, r: 1.5 }, XT.z, XT.h, "hi", { bevel: 0.4 });
  const flange = slab({ x: XT.x + XT.proud, y: XT.cy - fl / 2, w: ft, d: fl, r: 1 }, 0, fw, "hi");
  const cups = [XT.plus, XT.minus].map((y) => slab({ x: XT.x + XT.depth, y: y - 2, w: XT.tails, d: 4, r: 1 }, XT.zc - 2, 4, "mid"));
  group("inlet", { at: [XT.x, XT.cy, XT.zc], list: [plug, housing, flange, ...cups] });

  // Inline fuse holder along x: its body at its measured length, width and height, the cap's seam across it, the leads' sleeves at the ends.
  const { FUSE } = L;
  const fuseBody = slab({ x: FUSE.x + 4, y: FUSE.y - FUSE.d / 2, w: FUSE.w - 8, d: FUSE.d, r: 3 }, 0, FUSE.h, "hi", { steps: 4 });
  const sleeves = [FUSE.x, FUSE.x + FUSE.w - 4].map((x) => along([x, FUSE.y, FUSE.r], [1, 0, 0], [[0, 3.2], [4, 3.2]], "mid"));
  const seam = k.lineSvg(k.lineOnTop([FUSE.x + FUSE.w / 2, FUSE.y - FUSE.d / 2], [FUSE.x + FUSE.w / 2, FUSE.y + FUSE.d / 2], FUSE.h, P), { tone: "lo" });
  group("fuse", { at: [FUSE.x + FUSE.w / 2, FUSE.y, FUSE.r], list: [fuseBody, ...sleeves] }, seam);

  // The splitters: a WAGO 221-420 each, levers on top, ten entries in its entry face (at x).
  const splitter = (name, W, mark) => {
    const body = slab({ x: W.x, y: W.y, w: W.w, d: W.d, r: 1 }, 0, W.h - 1.2, "lo", { bevel: 0.3 });
    const levers = Array.from({ length: 5 }, (_, i) => slab({ x: W.x + 2, y: W.y + 1 + i * (W.d - 2) / 5 + 0.3, w: W.w * 0.6, d: (W.d - 2) / 5 - 0.6, r: 0.4 }, W.h - 1.2, 1.2, "hi"));
    const extra = dots(entries(W).flat(), 0.5, "hi") + (mark ? k.lineSvg(k.planOutline({ x: W.x + W.w - 6, y: W.y + 2, w: 4, d: W.d - 4, r: 0.6 }, W.h - 1.2, P), { tone: "hi" }) : "");
    group(name, { at: [W.x + W.w / 2, W.y + W.d / 2, W.h / 2], list: [body, ...levers] }, extra);
  };
  splitter("plus-splitter", L.PL, true); // the + block carries an orange mark
  splitter("minus-splitter", L.MN, false);

  // KCD4 rocker: bezel and rocker on the face, its body behind, two tabs at the back.
  const { SW } = L;
  const [bl, bw] = SW.bezel;
  const [cl, cw, cd] = SW.body;
  const bezel = slab({ x: SW.x, y: SW.y, w: bl, d: 2, r: 0.6 }, 0, bw, "hi");
  const rocker = slab({ x: SW.x + (bl - cl) / 2 + 1, y: SW.y - (SW.proud - 2), w: cl - 2, d: SW.proud - 2, r: 0.8 }, 3, bw - 6, "mid");
  const swBody = slab({ x: SW.x + (bl - cl) / 2, y: SW.y + 2, w: cl, d: cd, r: 0.6 }, (bw - cw) / 2, cw, "lo");
  const tabs = switchTabs(L).map(([x]) => slab({ x: x - 3.15, y: SW.y + 2 + cd, w: 6.3, d: 7, r: 0.3 }, bw / 2 - 0.4, 0.8, "hi"));
  group("switch", { at: [SW.x + bl / 2, SW.y + cd / 2, bw / 2], list: [swBody, bezel, rocker, ...tabs] });

  // The servo converter: a heat-shrunk board under its finned heatsink, the jumper header at its output end.
  const { BEC } = L;
  const becBody = slab({ x: BEC.x, y: BEC.y, w: BEC.w, d: BEC.d, r: 3 }, 0, BEC.h - 3.5, "lo", { steps: 4 });
  const fins = Array.from({ length: 6 }, (_, i) => slab({ x: BEC.x + 2 + i * (BEC.w - 4) / 6 + 0.6, y: BEC.y + 3, w: (BEC.w - 4) / 6 - 1.2, d: BEC.d - 16, r: 0.3 }, BEC.h - 3.5, 3.5, "mid"));
  const jumper = slab({ x: BEC.x + 5, y: BEC.y + BEC.d - 10, w: 13, d: 3, r: 0.4 }, BEC.h - 3.5, 2.5, "hi");
  const ring = along([BEC.x + BEC.w / 2, BEC.y + BEC.d + 6, 9], [0, 1, 0], [[0, 9], [6, 9]], "mid");
  group("servo-converter", { at: [BEC.x + BEC.w / 2, BEC.y + BEC.d / 2, BEC.h / 2], list: [becBody, ...fins, jumper] });
  put("ferrite", [BEC.x + BEC.w / 2, BEC.y + BEC.d + 9, 9], ring.svg, [ring.shape]);

  // The two 221-413s: three levers on top, three entries in the face towards the converter.
  for (const [name, J] of [["junction-plus", L.JP], ["junction-minus", L.JM]]) {
    const body = slab({ x: J.x, y: J.y, w: J.w, d: J.d, r: 1 }, 0, J.h - 1, "lo", { bevel: 0.3 });
    const levers = [0, 1, 2].map((i) => slab({ x: J.x + 1 + i * (J.w - 2) / 3 + 0.3, y: J.y + 4, w: (J.w - 2) / 3 - 0.6, d: J.d - 6, r: 0.4 }, J.h - 1, 1, "hi"));
    group(name, { at: [J.x + J.w / 2, J.y + J.d / 2, J.h / 2], list: [body, ...levers] }, dots(junctionEntries(J), 0.5, "hi"));
  }

  // XL4005-M: a board on standoffs, the inductor, the regulator, two capacitors and the trimmer (set and sealed).
  const { BK } = L;
  const pcbZ = BK.z + 1.6;
  const top = BK.z + BK.h;
  const bkPcb = slab({ x: BK.x, y: BK.y, w: BK.w, d: BK.d, r: 1 }, BK.z, 1.6, "lo");
  const bkLegs = [[BK.x + BK.inset, BK.y + BK.inset], [BK.x + BK.w - BK.inset, BK.y + BK.d - BK.inset]].map(([x, y]) => cyl(x, y, 2, 0, BK.z, "lo"));
  const coil = cyl(BK.x + BK.w / 2 + 2, BK.y + BK.d / 2, Math.min(7, BK.d / 2 - 2), pcbZ, Math.min(9, top - pcbZ), "mid");
  const chip = slab({ x: BK.x + 10, y: BK.y + 4, w: 9, d: 7, r: 0.4 }, pcbZ, 3, "mid");
  const caps = [BK.x + 8, BK.x + BK.w - 9].map((x) => cyl(x, BK.y + BK.d - 6, 4, pcbZ, top - pcbZ, "mid"));
  const pot = slab({ x: BK.x + BK.w - 18, y: BK.y + 2, w: 9.5, d: 4.5, r: 0.5 }, pcbZ, 9, "hi");
  const pads = Object.values(buckPads(L));
  group("buck", { at: [BK.x + BK.w / 2, BK.y + BK.d / 2, pcbZ], list: [...bkLegs, bkPcb, coil, chip, ...caps, pot] }, dots(pads, 0.8, "hi"));

  // Schottky diode along x, its band at the cathode (the J6 end).
  const { DIODE } = L;
  const D = G.frameOf([DIODE.x, DIODE.y, 3], [1, 0, 0], [0, 1, 0], [0, 0, 1]);
  put("diode", [DIODE.x + DIODE.w / 2, DIODE.y, 3], k.solidSvg(G.solidOf([[0, DIODE.r], [DIODE.w - 1, DIODE.r], [DIODE.w - 1, DIODE.r + 0.05], [DIODE.w, DIODE.r + 0.05]], D, P), { tone: "hi" }) + k.lineSvg(G.arcOf(D, DIODE.w - 1, DIODE.r, P), { tone: "lo" }), [A.disc(D, 0, DIODE.w, DIODE.r)]);

  // The divider: its resistors and capacitor in a heat-shrink sleeve along y.
  const { DIV } = L;
  const sleeve = along([DIV.x, DIV.y, DIV.r], [0, 1, 0], [[0, DIV.r - 1.5], [2, DIV.r], [DIV.d - 2, DIV.r], [DIV.d, DIV.r - 1.5]], "mid");
  put("divider", [DIV.x, DIV.y + DIV.d / 2, DIV.r], sleeve.svg, [sleeve.shape]);

  // Servo 2040: PCB on four standoffs, the servo header in three groups of six columns, the EXT terminal, J6, USB-C, the RP2040.
  const { S2 } = L;
  const s2 = (x, y, z = S2.z + S2.pcb) => [S2.x + x, S2.y + y, z];
  const s2Plan = { x: S2.x, y: S2.y, w: S2.w, d: S2.d, r: 1.5 };
  const s2Legs = k.corners({ x: S2.x, y: S2.y, w: S2.w, d: S2.d }, S2.inset).map(([x, y]) => cyl(x, y, 2.4, 0, S2.z, "lo"));
  const s2Pcb = slab(s2Plan, S2.z, S2.pcb, "lo", { bevel: 0.3 });
  const zTop = S2.z + S2.pcb;
  const headers = [0, 1, 2].map((g) => slab({ x: S2.x + 7.25 + g * 17.4 - 1.27, y: S2.y + 35.56 - 1.27, w: 6 * PITCH, d: 3 * PITCH, r: 0.3 }, zTop, 2.5, "mid"));
  const pins = [];
  for (let g = 0; g < 3; g++) for (let c = 0; c < 6; c++) for (const row of [35.56, 38.1, 40.64]) pins.push(s2(7.25 + g * 17.4 + c * PITCH, row, zTop + 2.5));
  const ext = slab({ x: S2.x + 58.1 - 3, y: S2.y + 28 - 4.6, w: 6, d: 9.2, r: 0.6 }, zTop, 8, "hi");
  const sensor = slab({ x: S2.x + 58.1 - 3.8, y: S2.y + 16.3 - 7.6, w: 7.6, d: 15.2, r: 0.3 }, zTop, 2.5, "mid");
  const usb = slab({ x: S2.x - 1.2, y: S2.y + 21 - 4.5, w: 7.5, d: 9, r: 1 }, zTop, 3.2, "hi");
  const mcu = slab({ x: S2.x + 22, y: S2.y + 12, w: 7, d: 7, r: 0.3 }, zTop, 0.9, "mid");
  const j6pads = Array.from({ length: 17 }, (_, i) => j6Of(L)(i + 1));
  group("servo2040", { at: [S2.x + S2.w / 2, S2.y + S2.d / 2, zTop], list: [...s2Legs, s2Pcb, ...headers, ext, sensor, usb, mcu] }, dots(pins, 0.35, "hi") + dots(j6pads, 0.45, "mid") + dots([s2(58.1, 28 - 1.75, zTop + 8), s2(58.1, 28 + 1.75, zTop + 8)], 0.9, "hi"));

  // The Waveshare board, screen down: the glass, the display module, its board's back and J8.
  const { WS } = L;
  const glass = slab({ x: WS.x, y: WS.y, w: WS.w, d: WS.d, r: WS.r }, 0, WS.glass, "mid", { steps: 6 });
  const module = slab({ x: WS.x + 1.5, y: WS.y + 1.5, w: WS.w - 3, d: WS.d - 3, r: Math.max(1, WS.r - 1.5) }, WS.glass, WS.back - WS.glass - 1.6, "lo", { steps: 6 });
  const board = slab({ x: WS.x + 1, y: WS.y + 1, w: WS.w - 2, d: WS.d - 2, r: Math.max(1, WS.r - 1) }, WS.back - 1.6, 1.6, "lo", { steps: 6 });
  const parts = [[WS.x + 30, WS.y + 18, 12, 12], [WS.x + 50, WS.y + 30, 8, 6], [WS.x + 14, WS.y + 22, 10, 8]].map(([x, y, w, d]) => slab({ x, y, w, d, r: 0.4 }, WS.back, WS.height - WS.back, "mid"));
  const J = j8Of(L);
  const j8 = slab({ x: J.x, y: J.y, w: J.w, d: J.d, r: 0.4 }, WS.back, J.face - WS.back, "mid");
  const j8pins = [];
  for (let c = 0; c < 16; c++) for (let r = 0; r < 2; r++) j8pins.push(j8Pin(L, c, r));
  group("bridge", { at: [WS.x + WS.w / 2, WS.y + WS.d / 2, WS.back], list: [glass, module, board, ...parts, j8] }, dots(j8pins, 0.4, "hi"));

  // The bridge's 5 V lead's inline connector: two housings pushed together.
  const { PLUG5 } = L;
  const halves = [0, 1].map((i) => slab({ x: PLUG5.x + i * PLUG5.w / 2, y: PLUG5.y - PLUG5.d / 2, w: PLUG5.w / 2 - 0.3, d: PLUG5.d, r: 0.3 }, PLUG5.z, PLUG5.d, i ? "hi" : "mid"));
  group("bridge-5v-connector", { at: [PLUG5.x + PLUG5.w / 2, PLUG5.y, PLUG5.z + PLUG5.d / 2], list: halves });
  return out;
}

/** A 221-420's ten entries, two rows of five across its entry face (at x). */
function entries(W) {
  return [4.5, W.h - 5.5].map((z) => Array.from({ length: 5 }, (_, i) => [W.x, W.y + 1 + (i + 0.5) * (W.d - 2) / 5, z]));
}
/** A 221-413's three entries in its face at y. */
function junctionEntries(J) {
  return [0, 1, 2].map((i) => [J.x + 1 + (i + 0.5) * (J.w - 2) / 3, J.y, J.h / 2]);
}
function switchTabs(L) {
  const { SW } = L;
  return [SW.x + SW.bezel[0] / 2 - 6, SW.x + SW.bezel[0] / 2 + 6].map((x) => [x, SW.y + 2 + SW.body[2] + 7, SW.bezel[1] / 2]);
}
function buckPads(L) {
  const { BK } = L;
  const z = BK.z + 1.6;
  return { inPlus: [BK.x + BK.w - 2, BK.y + BK.d - 4, z], inMinus: [BK.x + BK.w - 2, BK.y + 4, z], outPlus: [BK.x + 2, BK.y + BK.d - 4, z], outMinus: [BK.x + 2, BK.y + 4, z] };
}
const j6Of = (L) => (n) => [L.S2.x + 34.81 + (9 - n) * PITCH, L.S2.y + 1.5, L.S2.z + L.S2.pcb];
function j8Of(L) {
  const { WS } = L;
  return { x: WS.x + WS.w / 2 - WS.j8.w / 2, y: WS.y + WS.d - WS.j8.inset - WS.j8.d, w: WS.j8.w, d: WS.j8.d, face: WS.j8.face };
}
/** J8's pin at column c (0 at the header's +x end, nearer the buck) and row r. */
function j8Pin(L, c, r) {
  const J = j8Of(L);
  return [J.x + J.w - (J.w - 15 * PITCH) / 2 - c * PITCH, J.y + J.d / 2 + (r - 0.5) * PITCH, J.face];
}

/** Wire ends: [x, y, z] of each terminal. */
export function terminals(L) {
  const { BAT, XT, FUSE, BEC, S2 } = L;
  const s2 = (x, y, z) => [S2.x + x, S2.y + y, z];
  const pl = entries(L.PL);
  const mn = entries(L.MN);
  const bk = buckPads(L);
  const [t1, t2] = switchTabs(L);
  return {
    batPlus: [BAT.x + BAT.w - 14, BAT.y + BAT.d, 12],
    batMinus: [BAT.x + BAT.w - 24, BAT.y + BAT.d, 12],
    plugPlus: [XT.x - XT.plug, XT.plus, XT.zc],
    plugMinus: [XT.x - XT.plug, XT.minus, XT.zc],
    tailPlus: [XT.x + XT.depth + XT.tails, XT.plus, XT.zc],
    tailMinus: [XT.x + XT.depth + XT.tails, XT.minus, XT.zc],
    fuseIn: [FUSE.x, FUSE.y, FUSE.r],
    fuseOut: [FUSE.x + FUSE.w, FUSE.y, FUSE.r],
    // + splitter: the fuse in on the low row's middle; the switch, the buck and the divider out.
    plIn: pl[0][2], plSwitch: pl[1][2], plBuck: pl[0][3], plDivider: pl[0][4],
    mnIn: mn[0][2], mnBec: mn[1][2],
    sw1: t1, sw2: t2,
    becInPlus: [BEC.x + BEC.w - 7, BEC.y, 9], becInMinus: [BEC.x + 7, BEC.y, 9],
    // Two output pairs: red, red, black, black across the output end.
    becOut: [BEC.x + 7, BEC.x + 10, BEC.x + BEC.w - 10, BEC.x + BEC.w - 7].map((x) => [x, BEC.y + BEC.d, 9]),
    jp: junctionEntries(L.JP), jm: junctionEntries(L.JM),
    extPlus: s2(58.1 + 3, 28 + 1.75, S2.z + S2.pcb + 4),
    extMinus: s2(58.1 + 3, 28 - 1.75, S2.z + S2.pcb + 4),
    ...bk,
    diodeA: [L.DIODE.x, L.DIODE.y, 3],
    diodeK: [L.DIODE.x + L.DIODE.w, L.DIODE.y, 3],
    divIn: [L.DIV.x, L.DIV.y, L.DIV.r],
    divTap: [L.DIV.x + 1.2, L.DIV.y + L.DIV.d, L.DIV.r],
    divGnd: [L.DIV.x - 1.2, L.DIV.y + L.DIV.d, L.DIV.r],
    plug5In: [L.PLUG5.x + L.PLUG5.w, L.PLUG5.y, L.PLUG5.z + L.PLUG5.d / 2],
    plug5Out: [L.PLUG5.x, L.PLUG5.y, L.PLUG5.z + L.PLUG5.d / 2],
    j8: (name) => j8Pin(L, ...J8_PINS[name]),
    j6: j6Of(L),
    header: (col, row) => s2(7.25 + col * PITCH, [35.56, 38.1, 40.64][row], S2.z + S2.pcb + 2.5),
  };
}

const lift = (p, z) => [p[0], p[1], z];
const at = (p, dx, dy, z = p[2]) => [p[0] + dx, p[1] + dy, z];

/** The wires: step, colour, radius and the route's corners (terminal to terminal). */
export function wiresOf(L) {
  const t = terminals(L);
  const W = [];
  const add = (step, colour, r, pts, ends) => W.push({ step, colour, r, pts, ends });
  const HEAVY = 1.1; // 12 AWG
  const LEAD = 0.8; // the converter's own leads, about 16-18 AWG
  // Battery to its XT60 plug (part of the pack).
  add("battery", "red", HEAVY, [t.batPlus, at(t.batPlus, 0, 10), at(t.plugPlus, -12, 0), t.plugPlus], ["pack +", "plug +"]);
  add("battery", "black", HEAVY, [t.batMinus, at(t.batMinus, 0, 6), at(t.plugMinus, -18, 0), t.plugMinus], ["pack −", "plug −"]);
  // Inlet + through the fuse to the + splitter; inlet − to the − splitter.
  add("battery", "red", HEAVY, [t.tailPlus, t.fuseIn], ["inlet +", "fuse"]);
  add("battery", "red", HEAVY, [t.fuseOut, t.plIn], ["fuse", "+ splitter"]);
  add("battery", "black", HEAVY, [t.tailMinus, at(t.tailMinus, 14, 0), [t.tailMinus[0] + 14, t.mnIn[1], t.mnIn[2]], t.mnIn], ["inlet −", "− splitter"]);
  // Servo rail: + splitter through the rocker to the converter, − splitter to it; its two output pairs into the 221-413s, then on to EXT.
  const over = L.PL.h + 6;
  add("servo-rail", "red", HEAVY, [t.plSwitch, at(t.plSwitch, -6, 0), at(t.plSwitch, -6, 0, over), [t.sw1[0], t.plSwitch[1], over], at(t.sw1, 0, 8), t.sw1], ["+ splitter", "rocker"]);
  add("servo-rail", "red", LEAD, [t.becInPlus, at(t.becInPlus, 0, -6), [t.sw2[0], t.becInPlus[1] - 6, t.sw2[2]], at(t.sw2, 0, 6), t.sw2], ["converter IN+", "rocker"]);
  const low = L.MN.y - 6;
  add("servo-rail", "black", LEAD, [t.becInMinus, at(t.becInMinus, 0, -6, 6), [t.becInMinus[0], low, 6], [t.mnBec[0] - 8, low, 6], at(t.mnBec, -8, 0), t.mnBec], ["converter IN−", "− splitter"]);
  const [ra, rb, ba, bb] = t.becOut;
  add("servo-rail", "red", LEAD, [ra, at(ra, 0, 14), [t.jp[1][0], t.jp[1][1] - 6, t.jp[1][2]], t.jp[1]], ["converter OUT+ (1)", "+ junction"]);
  add("servo-rail", "red", LEAD, [rb, at(rb, 0, 14), [t.jp[2][0], t.jp[2][1] - 6, t.jp[2][2]], t.jp[2]], ["converter OUT+ (2)", "+ junction"]);
  add("servo-rail", "black", LEAD, [ba, at(ba, 0, 14), [t.jm[0][0], t.jm[0][1] - 6, t.jm[0][2]], t.jm[0]], ["converter OUT− (1)", "− junction"]);
  add("servo-rail", "black", LEAD, [bb, at(bb, 0, 14), [t.jm[1][0], t.jm[1][1] - 6, t.jm[1][2]], t.jm[1]], ["converter OUT− (2)", "− junction"]);
  const extUp = 16;
  add("servo-rail", "red", 0.9, [t.jp[0], at(t.jp[0], 0, -4), at(t.jp[0], 0, -4, extUp), [L.S2.x + L.S2.w + 18, t.jp[0][1] - 4, extUp], [L.S2.x + L.S2.w + 18, t.extPlus[1], extUp], at(t.extPlus, 6, 0), t.extPlus], ["+ junction", "EXT +"]);
  add("servo-rail", "black", 0.9, [t.jm[2], at(t.jm[2], 0, -7), at(t.jm[2], 0, -7, extUp + 3), [L.S2.x + L.S2.w + 22, t.jm[2][1] - 7, extUp + 3], [L.S2.x + L.S2.w + 22, t.extMinus[1], extUp], at(t.extMinus, 8, 0), t.extMinus], ["− junction", "EXT −"]);
  // Logic supply: + splitter to the buck; its IN− to J6 pin 1 and OUT− to pin 3; OUT+ through the diode to pin 17, and through the inline connector to the bridge's 5 V.
  const H = 16;
  add("logic", "red", 0.6, [t.plBuck, at(t.plBuck, -5, 0), [t.plBuck[0] - 5, t.inPlus[1], 8], at(t.inPlus, 6, 0, 8), t.inPlus], ["+ splitter", "buck IN+"]);
  add("logic", "black", 0.6, [t.inMinus, at(t.inMinus, 6, 0, H), [t.j6(1)[0], t.inMinus[1], H], [t.j6(1)[0], t.j6(1)[1] - 6, H], t.j6(1)], ["buck IN−", "J6 pin 1"]);
  add("logic", "black", 0.6, [t.outMinus, at(t.outMinus, -6, 0, H + 2), at(t.outMinus, -6, -11, H + 2), [t.j6(3)[0], t.outMinus[1] - 11, H + 2], [t.j6(3)[0], t.j6(3)[1] - 6, H + 2], t.j6(3)], ["buck OUT−", "J6 pin 3"]);
  add("logic", "red", 0.6, [t.outPlus, at(t.outPlus, -6, 0, 10), [t.outPlus[0] - 6, t.diodeA[1], 10], at(t.diodeA, -4, 0), t.diodeA], ["buck OUT+", "diode"]);
  add("logic", "red", 0.6, [t.diodeK, at(t.diodeK, 4, 0), [t.j6(17)[0], t.diodeK[1], 12], [t.j6(17)[0], t.j6(17)[1] - 6, 12], t.j6(17)], ["diode", "J6 pin 17"]);
  add("logic", "red", 0.6, [t.outPlus, at(t.outPlus, -8, 0, 8), [t.outPlus[0] - 8, t.plug5In[1], 8], t.plug5In], ["buck OUT+", "inline connector"]);
  const j5 = t.j8("5V");
  add("logic", "red", 0.6, [t.plug5Out, at(t.plug5Out, -8, 0, 14), [j5[0] + 6, t.plug5Out[1], 20], [j5[0], j5[1], 20], j5], ["inline connector", "bridge 5 V (VBUS)"]);
  // Pack sense: + splitter to the divider; its tap to J6 pin 8 (A2, GPIO28), its ground to pin 16.
  const S = 14;
  add("sense", "red", 0.5, [t.plDivider, at(t.plDivider, -4, 0), at(t.plDivider, -4, 10, S), [t.divIn[0], t.plDivider[1] + 30, S], at(t.divIn, 0, -6), t.divIn], ["+ splitter", "divider"]);
  add("sense", "white", 0.5, [t.divTap, at(t.divTap, 0, 6), [t.j6(8)[0], t.divTap[1] + 18, S], [t.j6(8)[0], t.j6(8)[1] - 6, S], t.j6(8)], ["divider tap", "J6 pin 8"]);
  add("sense", "black", 0.5, [t.divGnd, at(t.divGnd, 0, 9), [t.j6(16)[0], t.divGnd[1] + 22, S + 2], [t.j6(16)[0], t.j6(16)[1] - 6, S + 2], t.j6(16)], ["divider ground", "J6 pin 16"]);
  // Bridge link: GPIO17 (TX) -> pin 13 (GPIO21, RX), GPIO18 (RX) <- pin 14 (GPIO20, TX), GND -> pin 16.
  const linkY = 0;
  [["GPIO17", 13, "yellow"], ["GPIO18", 14, "blue"], ["GND", 16, "black"]].forEach(([pin, n, colour], i) => {
    const a = t.j8(pin);
    const b = t.j6(n);
    const z = 24 + i * 2.4;
    add("link", colour, 0.55, [a, lift(a, z), [a[0], linkY - i * 2.4, z], [b[0] - i * 0.6, linkY - i * 2.4, z], [b[0], b[1] - 4, z - 4], b], [`bridge ${pin}`, `J6 pin ${n}`]);
  });
  // One servo's lead into output 1 (leg 1's coxa): signal, power, ground rows.
  [["orange", 0], ["red", 1], ["brown", 2]].forEach(([colour, row], i) => {
    const a = t.header(0, row);
    const S0 = L.SERVO_AT;
    add("leads", colour, 0.6, [a, lift(a, a[2] + 6), [a[0] + i * 1.3, S0[1] - 30, a[2] + 6], [S0[0] + 2 + i * 1.3, S0[1] - 14, 14], [S0[0] + 2 + i * 1.3, S0[1] - 6, 14]], ["header", "servo"]);
  });
  return W;
}

export function wiringSpec(Gm) {
  const L = layoutOf(measured(Gm));
  const servoDef = Gm.parts.MG996R;
  const [lo, hi] = servoDef.bbox;
  const S0 = L.SERVO_AT;
  const m = compose(translation([S0[0] - (lo[0] + hi[0]) / 2, S0[1] - (lo[1] + hi[1]) / 2, -lo[2]]), [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]);
  const extras = (P) => {
    const items = [];
    for (const mod of modules(P, L)) items.push({ at: mod.at, back: mod.name === "bench", piece: "modules", move: [0, 0, 40], svg: mod.svg, shapes: mod.shapes.map((s) => ({ ...s, name: s.name ?? mod.name })) });
    for (const [i, w] of wiresOf(L).entries()) {
      const pts = G.fillet(w.pts, 2.8 * w.r + 1.5, 7, { P, tube: w.r });
      const pieces = tubePieces(pts, w.r, P, { maxLength: 22 });
      for (const piece of pieces)
        items.push({ at: piece.mid, piece: w.step, move: [0, 0, 26], svg: `<g class="sp-wire" data-colour="${w.colour}">${tubeSvg(piece, { tone: "lo" })}</g>`, shapes: [A.tube(piece.points, w.r, { name: `wire${i}`, limp: true })] });
      const ends = k.pointsAt([w.pts[0], w.pts[w.pts.length - 1]], P);
      items.push({ at: w.pts[0], piece: w.step, move: [0, 0, 26], svg: k.dotsSvg(ends, { size: 0.9, tone: "hi" }), shapes: [] });
    }
    return items;
  };
  const { BENCH } = L;
  const x0 = BENCH.x;
  const x1 = BENCH.x + BENCH.w;
  const y0 = BENCH.y;
  const y1 = BENCH.y + BENCH.d;
  return {
    id: "wiring",
    label: "Spooder's electronics laid out on a bench and wired: the 2S LiPo and its plug in the XT60E-M inlet, the 15 A fuse, the + and − WAGO 221-420 splitters, the KCD4 servo power switch, the 20 A servo converter with its two output pairs joined in two WAGO 221-413s, the XL4005-M logic buck with its Schottky diode and the bridge's inline 5 V connector, the pack voltage divider, the Servo 2040, the Waveshare ESP32-S3-Touch-LCD-3.5 bridge lying screen down, and one MG996R on output 1.",
    width: 640,
    height: 500,
    azimuth: 118,
    elevation: 52,
    pad: 22,
    fit: [[x0, y0, -10], [x1, y0, -10], [x0, y1, -10], [x1, y1, -10], [L.BAT.x, L.BAT.y, 65], [120, 120, 75]],
    restFit: [[x0, y0, -10], [x1, y0, -10], [x0, y1, -10], [x1, y1, -10], [L.BAT.x, L.BAT.y, 30], [120, 120, 40]],
    restPad: 10,
    steps: [
      { id: "modules", name: "The modules", move: [0, 0, 40], parts: [{ part: "MG996R", label: "MG996R", m, def: servoDef }] },
      { id: "battery", name: "Battery input", parts: [] },
      { id: "servo-rail", name: "Servo rail, 6 V", parts: [] },
      { id: "logic", name: "Logic supply, 5 V", parts: [] },
      { id: "sense", name: "Pack voltage sense", parts: [] },
      { id: "link", name: "Bridge link", parts: [] },
      { id: "leads", name: "Servo leads", parts: [] },
    ],
    extras,
  };
}
