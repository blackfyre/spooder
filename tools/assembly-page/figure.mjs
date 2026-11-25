// One figure: placed parts in steps, each part with an explode vector, drawn
// as settled, depth-keyed items for the live page.
import { fitProjection, figureSvg, iso } from "./kit/iso-kit.mjs";
import * as A from "./kit/audit.mjs";
import { chunkSvg, frameOf, pointsOf, centreOf, add3, sub3, mul3, dot3, unit3, viewOf } from "./render.mjs";

export const SPRING = { stagger: 0.06, stiffness: 46, damping: 12.5, substeps: 4 };

/**
 * spec: { id, width, height, azimuth, elevation, pad, steps: [{ id, name, parts: [{ part, m, def, move?, tone? }] }],
 *         extras?: (P) => [{ at, svg, shapes, piece, move }] }
 * Each part's move is its explode vector in world units; parts without one
 * move along their print axis, away from what earlier steps have placed.
 */
export function buildFigure(spec, { settle = true, log = () => {} } = {}) {
  const { width, height } = spec;
  const all = spec.steps.flatMap((step) => step.parts.map((p) => ({ ...p, step: step.id })));
  // Explode vectors.
  let placed = [];
  for (const step of spec.steps) {
    const here = all.filter((p) => p.step === step.id);
    const anchorPts = placed.length ? placed : here;
    const anchor = mul3(anchorPts.reduce((s, p) => add3(s, p.centre ?? (p.centre = centreOf(p.def, p.m))), [0, 0, 0]), 1 / anchorPts.length);
    for (const p of here) {
      p.centre ??= centreOf(p.def, p.m);
      if (!p.move && step.move) p.move = step.move;
      if (!p.move) {
        const a = frameOf(p.def, p.m).a;
        const side = dot3(sub3(p.centre, anchor), a);
        p.move = mul3(a, (Math.abs(side) < 1 ? 1 : Math.sign(side)) * (step.distance ?? 55));
      }
    }
    placed = placed.concat(here);
  }
  // Camera: fit the assembled and the apart poses.
  const corners = (list) => {
    const lo = [0, 1, 2].map((i) => list.reduce((m, q) => Math.min(m, q[i]), Infinity));
    const hi = [0, 1, 2].map((i) => list.reduce((m, q) => Math.max(m, q[i]), -Infinity));
    return [0, 1, 2, 3, 4, 5, 6, 7].map((k) => [k & 1 ? hi[0] : lo[0], k & 2 ? hi[1] : lo[1], k & 4 ? hi[2] : lo[2]]);
  };
  const pts = [...all.flatMap((p) => [...corners(pointsOf(p.def, p.m)), ...corners(pointsOf(p.def, p.m, p.move))]), ...(spec.fit ?? [])];
  const P = fitProjection(pts, width, height, { pad: spec.pad ?? 26, azimuth: spec.azimuth, elevation: spec.elevation ?? 30 });
  const order = spec.steps.map((s) => s.id);
  const R = A.recorder(P, { order, spring: SPRING });
  let count = 0;
  for (const p of all) {
    const F = frameOf(p.def, p.m);
    const name = R.nameFor(`${p.step}.${p.part}`);
    for (const layer of p.def.layers)
      for (const chunk of layer.chunks) {
        const c = chunkSvg(F, layer.s0, layer.s1, chunk, P, { name, tone: p.tone ?? "mid" });
        if (!c) continue;
        count++;
        R.put({ name, at: c.centre, piece: p.step, move: p.move, svg: c.svg, solid: true, part: p.label ?? p.part, accent: p.accent, shapes: [R.solid(c.shape)] });
      }
  }
  const back = [];
  for (const extra of spec.extras ? spec.extras(P, all) : []) {
    if (extra.back) {
      back.push(extra.svg);
      for (const s of extra.shapes ?? []) R.solid(s);
      continue;
    }
    R.put({ ...extra, shapes: (extra.shapes ?? []).map((s) => R.solid(s)) });
    count++;
  }
  const t0 = Date.now();
  // The states the page shows: assembled, apart, and each step flying in
  // with the earlier ones home and the later ones out.
  const states = [0, 1, ...order.flatMap((id, k) => [0.35, 0.7].map((share) => ({ label: `${id}@${share}`, shares: Object.fromEntries(order.map((o, j) => [o, j < k ? 0 : j === k ? share : 1])) })))];
  if (settle) A.settle(R, P, { states, step: spec.step ?? 0.5 });
  log(`${spec.id}: ${count} items, settled in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
  R.items.sort((a, b) => a.key - b.key);
  const V = viewOf(P);
  const o = iso([0, 0, 0], P);
  const unit = (v) => {
    const q = iso(v, P);
    return [q[0] - o[0], q[1] - o[1]];
  };
  const V0 = viewOf(P);
  const o0 = iso([0, 0, 0], P);
  const groups = R.items.map((item) => {
    const move = item.move ?? [0, 0, 0];
    const at = iso(move, P);
    const style = move.some((n) => n) ? ` style="--mx:${(at[0] - o0[0]).toFixed(2)};--my:${(at[1] - o0[1]).toFixed(2)}"` : "";
    return `<g class="it${item.solid ? " iso-solid" : ""}"${item.solid ? " data-seamless" : ""} data-piece="${item.piece}" data-k="${item.key.toFixed(3)}" data-l="${dot3(move, V0).toFixed(3)}"${style}${item.accent ? " data-accent" : ""}>${item.svg}</g>`;
  });
  // The assembled view's own frame, and each step's (the parts placed so far),
  // so the page can zoom to what is on show when nothing is out.
  const pad = spec.restPad ?? 22;
  const aspect = width / height;
  const frameOf2d = (points) => {
    const flat = points.map((q) => iso(q, P));
    let [x0, y0, x1, y1] = [flat.reduce((m, q) => Math.min(m, q[0]), Infinity) - pad, flat.reduce((m, q) => Math.min(m, q[1]), Infinity) - pad, flat.reduce((m, q) => Math.max(m, q[0]), -Infinity) + pad, flat.reduce((m, q) => Math.max(m, q[1]), -Infinity) + pad];
    // Never closer than half the full width: a single small part stays in proportion.
    const least = width * (spec.leastZoom ?? 0.5);
    if (x1 - x0 < least) [x0, x1] = [(x0 + x1) / 2 - least / 2, (x0 + x1) / 2 + least / 2];
    if ((x1 - x0) / (y1 - y0) < aspect) {
      const cx = (x0 + x1) / 2;
      const w = (y1 - y0) * aspect;
      [x0, x1] = [cx - w / 2, cx + w / 2];
    } else {
      const cy = (y0 + y1) / 2;
      const h = (x1 - x0) / aspect;
      [y0, y1] = [cy - h / 2, cy + h / 2];
    }
    return x1 - x0 >= width ? [0, 0, width, height] : [x0, y0, x1 - x0, y1 - y0].map((n) => Math.round(n * 10) / 10);
  };
  const restOf = (parts) => [...parts.flatMap((p) => corners(pointsOf(p.def, p.m))), ...(spec.restFit ?? [])];
  const vb0 = frameOf2d(restOf(all));
  const vbSteps = order.map((id, k) => {
    const upTo = all.filter((p) => order.indexOf(p.step) <= k);
    return upTo.length ? frameOf2d(restOf(upTo)) : vb0;
  });
  const svg = figureSvg({ width, height, label: spec.label, body: `${back.join("")}<g class="sp-parts">${groups.join("")}</g>` });
  return {
    svg,
    P,
    R,
    data: { id: spec.id, vb0, vbSteps, vb1: [0, 0, width, height], V, EX: unit([1, 0, 0]), EY: unit([0, 1, 0]), EZ: unit([0, 0, 1]), order, spring: SPRING },
  };
}
