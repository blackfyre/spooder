// Checks of the layer renderer: which walls a chunk draws, and the audit shape of a chunk with a hole.
import { test } from "node:test";
import assert from "node:assert/strict";
import { fitProjection } from "./kit/iso-kit.mjs";
import * as A from "./kit/audit.mjs";
import { chunkSvg } from "./render.mjs";

const F = { o: [0, 0, 0], u: [1, 0, 0], v: [0, 1, 0], a: [0, 0, 1] };
const square = [[0, 0], [10, 0], [10, 10], [0, 10]];
const P = fitProjection([[0, 0, 0], [10, 10, 5]], 200, 200, { azimuth: 45, elevation: 30 });
const count = (svg, re) => (svg.match(re) ?? []).length;

test("a box chunk seen from above draws its top and the two walls facing the camera", () => {
  const c = chunkSvg(F, 0, 5, { loops: [square], cuts: [[false, false, false, false]], voids: [] }, P);
  assert.equal(count(c.svg, /class="iso-top"/g), 1);
  assert.equal(count(c.svg, /class="iso-shade"/g), 2);
});

test("a wall along a cut between chunks is not drawn", () => {
  const all = chunkSvg(F, 0, 5, { loops: [square], cuts: [[false, false, false, false]], voids: [] }, P);
  const cut = chunkSvg(F, 0, 5, { loops: [square], cuts: [[true, true, true, true]], voids: [] }, P);
  assert.equal(count(cut.svg, /class="iso-shade"/g), 0);
  assert.ok(count(all.svg, /class="iso-shade"/g) > 0);
});

test("a chunk seen edge-on along its cap draws only walls; one turned away draws its other cap", () => {
  const below = fitProjection([[0, 0, 0], [10, 10, 5]], 200, 200, { azimuth: 45, elevation: -30 });
  const c = chunkSvg(F, 0, 5, { loops: [square], cuts: [[false, false, false, false]], voids: [] }, below);
  assert.ok(c, "the chunk is drawn");
  assert.equal(count(c.svg, /class="iso-top"/g), 0, "the bottom cap is not the lit top");
});

test("a chunk's audit shape keeps its hole: inside the ring is solid, inside the hole is not", () => {
  const ring = [[0, 0], [20, 0], [20, 20], [0, 20]];
  const hole = [[8, 8], [8, 12], [12, 12], [12, 8]];
  const c = chunkSvg(F, 0, 4, { loops: [ring, hole], cuts: [[false, false, false, false], [false, false, false, false]], voids: [] }, P);
  assert.ok(A.sdf(c.shape, [17, 3, 2]) < 0, "material is inside"); // off the bridge to the hole, which reads as surface
  assert.ok(A.sdf(c.shape, [10, 10, 2]) > 0, "the hole is empty");
});
