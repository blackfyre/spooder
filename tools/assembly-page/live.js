// The assembly page's figures: each steps through its build, one step's
// parts flying home on a spring while the earlier steps stay assembled.
const still = matchMedia("(prefers-reduced-motion: reduce)");

for (const root of document.querySelectorAll("[data-figure]")) {
  const D = JSON.parse(root.querySelector("script[type='application/json']").textContent);
  const layer = root.querySelector(".sp-parts");
  const readout = root.querySelector("[data-readout]");
  const live = root.querySelector("[data-live]");
  const stage = root.querySelector(".sp-stage");
  const stepButtons = [...root.querySelectorAll("[data-step]")];
  const notes = [...root.querySelectorAll("[data-note]")];
  const SPRING = D.spring;
  const nodes = [...layer.querySelectorAll(".it")].map((el) => ({ el, piece: el.dataset.piece, key: Number(el.dataset.k), lift: Number(el.dataset.l ?? 0), off: false, on: false }));
  // Each item's offset at full explode is on it (--mx, --my); the share of its
  // step is one rule per step in this sheet, so a frame writes one string.
  const sheet = document.createElement("style");
  document.head.appendChild(sheet);
  const scope = `#${root.closest("section").id}`;
  let shownShares = "";
  const piece = Object.fromEntries(D.order.map((id) => [id, { x: 0, v: 0, target: 0, held: false }]));
  let order = nodes.map((_, i) => i);
  let mode = "assembled"; // assembled | apart | step
  let current = -1;
  let visible = false;
  let frame = 0;
  let last = 0;

  const svgEl = root.querySelector(".sp-stage svg");
  let shownBox = "";
  function frameView() {
    let t = 0;
    for (const node of nodes) if (!node.off) t = Math.max(t, piece[node.piece].x);
    t = Math.min(1, Math.max(0, t));
    const e = t * t * (3 - 2 * t);
    const base = mode === "step" ? D.vbSteps[current] : D.vb0;
    const box = base.map((a, i) => (a + (D.vb1[i] - a) * e).toFixed(1)).join(" ");
    if (box !== shownBox) {
      shownBox = box;
      svgEl.setAttribute("viewBox", box);
    }
  }

  function place() {
    const shares = D.order.map((id) => `${scope} .it[data-piece="${id}"]{--s:${piece[id].x.toFixed(4)}}`).join("");
    if (shares !== shownShares) {
      shownShares = shares;
      sheet.textContent = shares;
    }
    const next = order.slice().sort((a, b) => nodes[a].key + nodes[a].lift * piece[nodes[a].piece].x - (nodes[b].key + nodes[b].lift * piece[nodes[b].piece].x));
    // Move only the items that are out of place.
    let child = layer.firstElementChild;
    for (const i of next) {
      const el = nodes[i].el;
      if (el !== child) layer.insertBefore(el, child);
      else child = child.nextElementSibling;
    }
    order = next;
    frameView();
  }

  function tick(now) {
    frame = 0;
    const dt = Math.min(0.05, last ? (now - last) / 1000 : 1 / 60);
    last = now;
    let moving = release();
    for (const state of Object.values(piece)) {
      if (state.held) continue;
      for (let k = 0; k < SPRING.substeps; k++) {
        const h = dt / SPRING.substeps;
        state.v += ((state.target - state.x) * SPRING.stiffness - state.v * SPRING.damping) * h;
        state.x += state.v * h;
      }
      if (Math.abs(state.target - state.x) < 2e-4 && Math.abs(state.v) < 2e-4) {
        state.x = state.target;
        state.v = 0;
      } else moving = true;
    }
    place();
    if (moving && visible) frame = requestAnimationFrame(tick);
    else last = 0;
  }

  // The explode goes step by step, gated on progress rather than time: last
  // on, first off, each step leaving once the one after it is out; first on,
  // first back, each once the one before it is home (within SPRING.gate). So
  // no part moves through another (solve.py checks these frames).
  let sequence = null;
  let goal = 0;
  function release() {
    if (!sequence) return false;
    let waiting = false;
    for (let i = 0; i < sequence.length; i++) {
      const s = piece[sequence[i]];
      if (!s.held) continue;
      const prev = i ? piece[sequence[i - 1]] : null;
      if (!prev || (!prev.held && Math.abs(prev.x - goal) <= SPRING.gate)) {
        if (prev) {
          // The step before arrives exactly, so the next never meets it on a tight fit.
          prev.x = prev.target = goal;
          prev.v = 0;
        }
        s.held = false;
        s.target = goal;
      } else waiting = true;
    }
    return waiting;
  }

  function run() {
    if (still.matches) {
      for (const state of Object.values(piece)) {
        if (state.held) state.target = goal;
        state.held = false;
        state.x = state.target;
        state.v = 0;
      }
      place();
      return;
    }
    if (!frame && visible) frame = requestAnimationFrame(tick);
  }

  function mark() {
    for (const node of nodes) {
      const k = D.order.indexOf(node.piece);
      const off = mode === "step" && k > current;
      const on = mode === "step" && k === current;
      if (off !== node.off) {
        node.off = off;
        off ? node.el.setAttribute("data-off", "") : node.el.removeAttribute("data-off");
      }
      if (on !== node.on) {
        node.on = on;
        on ? node.el.setAttribute("data-on", "") : node.el.removeAttribute("data-on");
      }
    }
    stepButtons.forEach((b) => {
      const target = b.dataset.step;
      const active = target === mode || (mode === "step" && target === String(current));
      active ? b.setAttribute("aria-pressed", "true") : b.setAttribute("aria-pressed", "false");
    });
    notes.forEach((n) => (n.hidden = n.dataset.note !== (mode === "step" ? String(current) : mode)));
    const text =
      mode === "step" ? `STEP ${String(current + 1).padStart(2, "0")}/${String(D.order.length).padStart(2, "0")} · ${D.names[current].toUpperCase()}` : mode === "apart" ? "EXPLODED" : "ASSEMBLED";
    readout.textContent = text;
    live.textContent = mode === "step" ? `Step ${current + 1} of ${D.order.length}: ${D.names[current]}` : text.toLowerCase();
  }

  function show(next) {
    if (next === "assembled" || next === "apart") {
      goal = next === "apart" ? 1 : 0;
      mode = next;
      sequence = goal ? [...D.order].reverse() : [...D.order];
      for (const id of D.order) {
        const s = piece[id];
        s.held = s.x !== goal;
        s.target = s.x;
      }
      release();
    } else {
      const k = Number(next);
      const back = mode === "step" && k < current;
      mode = "step";
      current = k;
      sequence = null;
      D.order.forEach((id, j) => {
        const s = piece[id];
        s.held = false;
        if (j < k) {
          // Earlier steps are home before this one moves: one step in flight at a time, as solve.py checks.
          s.target = s.x = 0;
          s.v = 0;
        }
        else if (j > k) {
          s.target = 1;
          s.x = 1;
          s.v = 0;
        } else {
          if (!back && s.x < 0.5) {
            s.x = 1;
            s.v = 0;
          }
          s.target = 0;
        }
      });
    }
    mark();
    place();
    run();
  }

  stepButtons.forEach((b) => b.addEventListener("click", () => show(b.dataset.step)));
  root.querySelector("[data-prev]")?.addEventListener("click", () => show(String(mode === "step" ? Math.max(0, current - 1) : 0)));
  root.querySelector("[data-next]")?.addEventListener("click", () => show(String(mode === "step" ? Math.min(D.order.length - 1, current + 1) : 0)));
  stage.addEventListener("keydown", (e) => {
    if (e.key === "ArrowRight") show(String(mode === "step" ? Math.min(D.order.length - 1, current + 1) : 0));
    else if (e.key === "ArrowLeft") show(String(mode === "step" ? Math.max(0, current - 1) : 0));
    else if (e.key === "Escape") show("assembled");
    else if (e.key.toLowerCase() === "e") show("apart");
    else return;
    e.preventDefault();
  });
  new IntersectionObserver((entries) => {
    visible = entries.some((e) => e.isIntersecting);
    if (visible) run();
  }).observe(stage);
  show(D.start ?? "assembled");
}
