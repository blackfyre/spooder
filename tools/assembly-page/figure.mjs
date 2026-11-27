// One figure: placed parts in steps, each part with an explode vector, drawn
// as settled, depth-keyed items for the live page.
import { fitProjection, figureSvg, iso } from "./kit/iso-kit.mjs";
import * as A from "./kit/audit.mjs";
import { chunkSvg, frameOf, pointsOf, dot3, viewOf } from "./render.mjs";

// The page's springs (critically damped); gate: in the explode, a step starts
// once the step after it (taking apart) or before it (putting together) is
// within this share of where it is going, so steps never cross in flight.
export const SPRING = { stiffness: 90, damping: 19, substeps: 4, gate: 0.01 };

/**
 * spec: { id, width, height, azimuth, elevation, pad, steps: [{ id, name, parts: [{ part, m, def, move?, tone? }] }],
 *         extras?: (P) => [{ at, svg, shapes, piece, move }] }
 * Each part's move is its explode vector in world units, chosen by solve.py.
 */
export function buildFigure(spec, { settle = true, log = () => {}, moves = null, plan = false } = {}) {
  const { width, height } = spec;
  const all = spec.steps.flatMap((step) => step.parts.map((p) => ({ ...p, step: step.id })));
  // Ways on: solve.py chooses each part's straight path home on the exact
  // CAD solids (build/assembly-page/moves.json); plan mode hands it the steps.
  if (plan) {
    return {
      plan: {
        order: spec.steps.map((s) => s.id),
        gap: spec.gap ?? null,
        units: all.some((p) => p.unit !== undefined),
        steps: spec.steps.map((s) => ({ id: s.id, move: s.move ?? null, fixed: Boolean(s.fixed), together: Boolean(s.together), distance: s.distance ?? null })),
        parts: all.map((p) => ({ step: p.step, source: p.part, m: p.m, move: p.move ?? null, axis: (p.check ?? p.def).axis, unit: p.unit ?? 0 })),
      },
    };
  }
  if (!moves || moves.length !== all.length) throw new Error(`${spec.id}: no ways on for its ${all.length} parts in moves.json: run mise run assembly-page`);
  all.forEach((p, i) => (p.move = moves[i]));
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
  // From spec.focusFrom on, a step frames only the parts from that step on (one
  // leg going together on a fitted robot), with the step's own parts' way in.
  const vbSteps = order.map((id, k) => {
    const from = spec.focusFrom !== undefined && k >= spec.focusFrom ? spec.focusFrom : 0;
    const upTo = all.filter((p) => order.indexOf(p.step) <= k && order.indexOf(p.step) >= from);
    if (!upTo.length) return vb0;
    const coming = from ? all.filter((p) => p.step === id).flatMap((p) => corners(pointsOf(p.def, p.m, p.move))) : [];
    return frameOf2d([...restOf(upTo), ...coming]);
  });
  const svg = figureSvg({ width, height, label: spec.label, body: `${back.join("")}<g class="sp-parts">${groups.join("")}</g>` });
  return {
    svg,
    P,
    R,
    parts: all,
    data: { id: spec.id, vb0, vbSteps, vb1: [0, 0, width, height], V, EX: unit([1, 0, 0]), EY: unit([0, 1, 0]), EZ: unit([0, 0, 1]), order, spring: SPRING },
  };
}
