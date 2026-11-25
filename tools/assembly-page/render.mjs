// Draws the layered outlines that extract.py exports, in the anatomy kit's
// style: each layer chunk is a prism along its part's print axis, its walls
// shaded by facing in the kit's four tones and its cap as the top, outlined
// where it meets the outline of the part (never along a cut between chunks).
import { iso, pathOf } from "./kit/iso-kit.mjs";
import { add3, sub3, mul3, dot3, unit3, viewOf, lightOf, bandOf } from "./kit/lathe.mjs";
import * as A from "./kit/audit.mjs";

// (u, v, a) of each print axis, as extract.py's FRAMES.
const FRAMES = { x: [[0, 1, 0], [0, 0, 1], [1, 0, 0]], y: [[0, 0, 1], [1, 0, 0], [0, 1, 0]], z: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] };

export const apply = (m, p) => [0, 1, 2].map((i) => m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3]);
export const rotate = (m, p) => [0, 1, 2].map((i) => m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2]);
export const compose = (a, b) => [0, 1, 2].map((i) => [0, 1, 2, 3].map((j) => a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + (j === 3 ? a[i][3] : 0)));
export const translation = (t) => [[1, 0, 0, t[0]], [0, 1, 0, t[1]], [0, 0, 1, t[2]]];
export function rotationZ(deg) {
  const c = Math.cos((deg * Math.PI) / 180);
  const s = Math.sin((deg * Math.PI) / 180);
  return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0]];
}

/** The world frame of a part's layer axis under the placement m. */
export function frameOf(part, m) {
  const [u, v, a] = FRAMES[part.axis];
  return { o: apply(m, [0, 0, 0]), u: unit3(rotate(m, u)), v: unit3(rotate(m, v)), a: unit3(rotate(m, a)) };
}

const at = (F, s, [x, y]) => [F.o[0] + F.a[0] * s + F.u[0] * x + F.v[0] * y, F.o[1] + F.a[1] * s + F.u[1] * x + F.v[1] * y, F.o[2] + F.a[2] * s + F.u[2] * x + F.v[2] * y];

/** One polygon of a chunk with its holes bridged in, for the audit's even-odd prism. */
function keyhole(loops) {
  let ring = loops[0].slice();
  for (const hole of loops.slice(1)) {
    // Bridge from the ring's nearest point to the hole's first point.
    let best = 0;
    let dist = Infinity;
    for (let i = 0; i < ring.length; i++) {
      const d = Math.hypot(ring[i][0] - hole[0][0], ring[i][1] - hole[0][1]);
      if (d < dist) {
        dist = d;
        best = i;
      }
    }
    ring = [...ring.slice(0, best + 1), ...hole, hole[0], ring[best], ...ring.slice(best + 1)];
  }
  return ring;
}

export const SOLID = 'class="iso-solid" data-seamless';
const round = (n) => Math.round(n * 10) / 10;
const ellipsePath = (F, s, c, r, P, steps = 28) => {
  const pts = [];
  for (let k = 0; k < steps; k++) {
    const t = (k / steps) * Math.PI * 2;
    pts.push(iso(at(F, s, [c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)]), P));
  }
  return pathOf(pts, true);
};

/**
 * The drawing of one chunk: walls, cap, the holes drawn on the cap, edges.
 * Returns { svg, centre, shape } or null when nothing of it faces the viewer.
 * The svg is the solid's paths; wrap them in a group with the classes
 * SOLID gives (figure.mjs puts them on each item's group).
 */
export function chunkSvg(F, s0, s1, chunk, P, { name, tone = "hi" } = {}) {
  const V = viewOf(P);
  const L = lightOf(P);
  const walls = [];
  const edges = [];
  const creases = [];
  const capUp = dot3(F.a, V);
  const capS = capUp > 1e-6 ? s1 : capUp < -1e-6 ? s0 : null;
  const farS = capS === s1 ? s0 : s1;
  const capNormal = capS === s1 ? F.a : mul3(F.a, -1);
  chunk.loops.forEach((loop, li) => {
    const cuts = chunk.cuts[li];
    const n = loop.length;
    const seen = [];
    const normals = [];
    for (let j = 0; j < n; j++) {
      const [x0, y0] = loop[j];
      const [x1, y1] = loop[(j + 1) % n];
      const normal = unit3(add3(mul3(F.u, y1 - y0), mul3(F.v, -(x1 - x0))));
      normals.push(normal);
      seen.push(!cuts[j] && dot3(normal, V) > 1e-6);
    }
    for (let j = 0; j < n; j++) {
      const a = loop[j];
      const b = loop[(j + 1) % n];
      if (seen[j]) {
        const quad = [at(F, s0, a), at(F, s0, b), at(F, s1, b), at(F, s1, a)];
        walls.push({ depth: dot3(mul3(add3(add3(quad[0], quad[1]), add3(quad[2], quad[3])), 0.25), V), tone: bandOf(dot3(normals[j], L)), d: pathOf(quad.map((p) => iso(p, P)), true) });
        // The far rim of a wall we see is outline.
        edges.push([iso(at(F, farS, a), P), iso(at(F, farS, b), P)]);
      }
      if (capS !== null && !cuts[j]) edges.push([iso(at(F, capS, a), P), iso(at(F, capS, b), P)]);
      // The vertical edge at vertex j+1, between walls j and j+1.
      const k = (j + 1) % n;
      if (seen[j] !== seen[k]) {
        // A silhouette corner, unless the chunk's cut is beside it (the part runs on into the next chunk).
        if (!cuts[j] && !cuts[k]) edges.push([iso(at(F, s0, b), P), iso(at(F, s1, b), P)]);
      } else if (seen[j] && seen[k] && dot3(normals[j], normals[k]) < Math.cos(0.35)) {
        creases.push([iso(at(F, s0, b), P), iso(at(F, s1, b), P)]);
      }
    }
  });
  if (!walls.length && capS === null) return null;
  // One path per tone, the tones in the depth order of their nearest walls:
  // walls of one tone never need ordering among themselves.
  walls.sort((p, q) => p.depth - q.depth);
  const byTone = new Map();
  for (const w of walls) {
    const t = Math.min(w.tone, 3);
    if (!byTone.has(t)) byTone.set(t, []);
    byTone.get(t).push(w.d);
  }
  const parts = [];
  for (const [t, ds] of byTone) parts.push(`<path class="iso-shade" data-shade="${t}" d="${ds.join("")}"/>`);
  if (capS !== null) {
    const capTone = bandOf(dot3(capNormal, L));
    const d = chunk.loops.map((loop) => pathOf(loop.map((p) => iso(at(F, capS, p), P)), true)).join("");
    parts.push(capTone >= 4 ? `<path class="iso-top" fill-rule="evenodd" d="${d}"/>` : `<path class="iso-shade" data-shade="${capTone}" fill-rule="evenodd" d="${d}"/>`);
    for (const vd of chunk.voids) {
      const hole = vd.r ? ellipsePath(F, capS, vd.c, vd.r, P) : pathOf(vd.pts.map((p) => iso(at(F, capS, p), P)), true);
      parts.push(`<path class="sp-void" d="${hole}"/>`);
    }
  }
  if (creases.length) parts.push(`<path class="iso-line iso-crease" data-tone="faint" d="${creases.map(([a, b]) => `M${round(a[0])} ${round(a[1])}L${round(b[0])} ${round(b[1])}`).join("")}"/>`);
  if (edges.length) parts.push(`<path class="iso-line iso-edge" data-tone="${tone}" d="${joinSegments(edges)}"/>`);
  const ring = chunk.loops[0];
  const cu = ring.reduce((s, p) => s + p[0], 0) / ring.length;
  const cv = ring.reduce((s, p) => s + p[1], 0) / ring.length;
  return {
    svg: parts.join(""),
    centre: at(F, (s0 + s1) / 2, [cu, cv]),
    shape: A.prism(F, keyhole(chunk.loops), s0, s1, { name }),
  };
}

/** Segments joined into polylines where they meet end to start. */
function joinSegments(segments) {
  const key = (p) => `${round(p[0])},${round(p[1])}`;
  const out = [];
  let last = null;
  for (const [a, b] of segments) {
    if (last && key(last) === key(a)) out.push(`L${round(b[0])} ${round(b[1])}`);
    else out.push(`M${round(a[0])} ${round(a[1])}L${round(b[0])} ${round(b[1])}`);
    last = b;
  }
  return out.join("");
}

/** Every world point of a placed part, for fitting the camera. */
export function pointsOf(part, m, offset = [0, 0, 0]) {
  const F = frameOf(part, m);
  const pts = [];
  for (const layer of part.layers)
    for (const chunk of layer.chunks)
      for (const p of chunk.loops[0]) for (const s of [layer.s0, layer.s1]) pts.push(add3(at(F, s, p), offset));
  return pts;
}

export function centreOf(part, m) {
  const pts = pointsOf(part, m);
  const lo = [0, 1, 2].map((i) => pts.reduce((v, p) => Math.min(v, p[i]), Infinity));
  const hi = [0, 1, 2].map((i) => pts.reduce((v, p) => Math.max(v, p[i]), -Infinity));
  return mul3(add3(lo, hi), 0.5);
}

export { add3, sub3, mul3, dot3, unit3, viewOf };
