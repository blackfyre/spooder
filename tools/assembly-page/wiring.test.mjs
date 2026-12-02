// Checks of the wiring figure's power chain: every wire runs between the
// terminals it names, as design.md's "Power chain details" wire them, at the
// mount's measured sizes.
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { layoutOf, measured, terminals, wiresOf } from "./wiring.mjs";

const HERE = dirname(fileURLToPath(import.meta.url));
const raw = JSON.parse(readFileSync(join(HERE, "../../hardware/spooder-electronics-mount/measurements.json"), "utf8"));
const M = Object.fromEntries(Object.entries(raw).map(([name, m]) => [name, m.value]));
const L = layoutOf(M);
const T = terminals(L);
const W = wiresOf(L);

// Each end's name, and where it is.
const END = {
  "pack +": T.batPlus, "pack −": T.batMinus, "plug +": T.plugPlus, "plug −": T.plugMinus,
  "inlet +": T.tailPlus, "inlet −": T.tailMinus, fuse: null, "+ splitter": null, "− splitter": null,
  rocker: null, "converter IN+": T.becInPlus, "converter IN−": T.becInMinus,
  "converter OUT+ (1)": T.becOut[0], "converter OUT+ (2)": T.becOut[1], "converter OUT− (1)": T.becOut[2], "converter OUT− (2)": T.becOut[3],
  "+ junction": null, "− junction": null, "EXT +": T.extPlus, "EXT −": T.extMinus,
  "buck IN+": T.inPlus, "buck IN−": T.inMinus, "buck OUT+": T.outPlus, "buck OUT−": T.outMinus,
  diode: null, "inline connector": null, "bridge 5 V (VBUS)": T.j8("5V"),
  divider: T.divIn, "divider tap": T.divTap, "divider ground": T.divGnd,
  "bridge GPIO17": T.j8("GPIO17"), "bridge GPIO18": T.j8("GPIO18"), "bridge GND": T.j8("GND"),
  header: null, servo: null,
};
for (const n of [1, 3, 8, 13, 14, 16, 17]) END[`J6 pin ${n}`] = T.j6(n);
const PLUS = [T.plIn, T.plSwitch, T.plBuck, T.plDivider];
const MINUS = [T.mnIn, T.mnBec];
const same = (a, b) => a.every((x, i) => Math.abs(x - b[i]) < 1e-9);
const among = (p, list) => list.some((q) => same(p, q));
const wire = (from, to) => W.find((w) => w.ends[0] === from && w.ends[1] === to);

test("every wire starts and ends at the terminal it names", () => {
  for (const w of W) {
    assert.equal(w.ends.length, 2, `${w.step}: two ends`);
    w.ends.forEach((name, i) => {
      assert.ok(name in END, `unknown end ${name}`);
      const p = i ? w.pts[w.pts.length - 1] : w.pts[0];
      if (END[name]) assert.ok(same(p, END[name]), `${w.ends.join(" → ")}: ${name} is not at its terminal`);
    });
  }
});

test("the chain: inlet + through the fuse to the + splitter, inlet − to the − splitter", () => {
  assert.ok(same(wire("inlet +", "fuse").pts.at(-1), T.fuseIn));
  assert.ok(same(wire("fuse", "+ splitter").pts[0], T.fuseOut));
  assert.ok(among(wire("fuse", "+ splitter").pts.at(-1), PLUS));
  assert.ok(among(wire("inlet −", "− splitter").pts.at(-1), MINUS));
});

test("only the inlet's negative and the converter's input end at the − splitter", () => {
  const onMinus = W.filter((w) => among(w.pts[0], MINUS) || among(w.pts.at(-1), MINUS)).map((w) => w.ends.join(" → "));
  assert.deepEqual(onMinus.sort(), ["converter IN− → − splitter", "inlet − → − splitter"]);
});

test("the + splitter feeds the rocker, the buck and the divider; the rocker feeds the converter", () => {
  const fromPlus = W.filter((w) => among(w.pts[0], PLUS)).map((w) => w.ends[1]).sort();
  assert.deepEqual(fromPlus, ["buck IN+", "divider", "rocker"]);
  const rocker = W.filter((w) => w.ends.includes("rocker"));
  assert.deepEqual(rocker.map((w) => w.ends.find((e) => e !== "rocker")).sort(), ["+ splitter", "converter IN+"]);
  assert.ok(rocker.every((w) => among(w.pts.at(-1), [T.sw1, T.sw2])));
  assert.ok(!same(rocker[0].pts.at(-1), rocker[1].pts.at(-1)), "the two wires on the rocker's two tabs");
});

test("the converter's reds go to the + junction and its blacks to the − junction, each junction on to its EXT pole", () => {
  // Both output pairs are drawn, each lead to its own entry.
  const outs = W.filter((x) => x.ends[0].startsWith("converter OUT")).map((x) => x.ends[0]).sort();
  assert.deepEqual(outs, ["converter OUT+ (1)", "converter OUT+ (2)", "converter OUT− (1)", "converter OUT− (2)"]);
  const entries = W.filter((x) => x.ends[0].startsWith("converter OUT")).map((x) => x.pts.at(-1).join());
  assert.equal(new Set(entries).size, 4);
  for (const w of W.filter((x) => x.ends[0].startsWith("converter OUT+"))) assert.ok(among(w.pts.at(-1), T.jp));
  for (const w of W.filter((x) => x.ends[0].startsWith("converter OUT−"))) assert.ok(among(w.pts.at(-1), T.jm));
  assert.ok(among(wire("+ junction", "EXT +").pts[0], T.jp));
  assert.ok(among(wire("− junction", "EXT −").pts[0], T.jm));
});

test("one ground path: the buck's negatives, the divider and the bridge on J6 logic GND, at most two wires a pin", () => {
  assert.ok(wire("buck IN−", "J6 pin 1"));
  assert.ok(wire("buck OUT−", "J6 pin 3"));
  assert.ok(wire("divider ground", "J6 pin 16"));
  assert.ok(wire("bridge GND", "J6 pin 16"));
  const perPin = {};
  for (const w of W) for (const e of w.ends) if (e.startsWith("J6 pin")) perPin[e] = (perPin[e] ?? 0) + 1;
  assert.ok(Object.values(perPin).every((n) => n <= 2), JSON.stringify(perPin));
});

test("the buck's 5 V reaches J6 pin 17 through the diode and the bridge through its inline connector; the divider's tap is on pin 8", () => {
  assert.ok(same(wire("buck OUT+", "diode").pts.at(-1), T.diodeA));
  assert.ok(same(wire("diode", "J6 pin 17").pts[0], T.diodeK));
  assert.ok(same(wire("buck OUT+", "inline connector").pts.at(-1), T.plug5In));
  assert.ok(same(wire("inline connector", "bridge 5 V (VBUS)").pts[0], T.plug5Out));
  assert.ok(wire("divider tap", "J6 pin 8"));
});

test("the bridge link is crossed: GPIO17 (TX) to pin 13 (RX), GPIO18 (RX) to pin 14 (TX)", () => {
  assert.equal(wire("bridge GPIO17", "J6 pin 13").colour, "yellow");
  assert.equal(wire("bridge GPIO18", "J6 pin 14").colour, "blue");
  assert.equal(W.filter((w) => w.step === "link").length, 3);
});

test("the modules are drawn at the measurements, and a missing one stops the figure", () => {
  assert.equal(L.BEC.d, M.SBEC_LENGTH);
  assert.equal(L.PL.w, M.WAGO_221_420_LENGTH);
  assert.equal(L.FUSE.d, M.FUSE_HOLDER_WIDTH);
  assert.equal(L.WS.w, M.WS35_GLASS_LENGTH);
  const { SBEC_LENGTH, ...rest } = M;
  assert.throws(() => measured({ measurements: rest }), /SBEC_LENGTH/);
});
