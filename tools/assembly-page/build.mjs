// Build Spooder's assembly page: docs/assembly/index.html.
//
//   uv run --locked --quiet --script tools/assembly-page/extract.py   # geometry, from the CAD sources
//   node tools/assembly-page/build.mjs --plan                          # the figures' steps and parts
//   uv run --locked --quiet --script tools/assembly-page/solve.py     # each part's way on, checked on the CAD solids
//   node tools/assembly-page/build.mjs                                 # the page
//
// The figures are drawn with the anatomy kit (kit/, MIT) from the geometry
// extract.py exports; the page follows the Blackfyre design system.
import { readFileSync, writeFileSync, mkdirSync, existsSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { ISO_CSS } from "./kit/iso-kit.mjs";
import { buildFigure } from "./figure.mjs";
import { FIGURES } from "./content.mjs";

const HERE = dirname(fileURLToPath(import.meta.url));
const ROOT = join(HERE, "..", "..");
const GEOMETRY = join(ROOT, "build/assembly-page/geometry.json");
const OUT = join(ROOT, "docs/assembly");
if (!existsSync(GEOMETRY)) {
  console.error("build/assembly-page/geometry.json is missing: run uv run --locked --quiet --script tools/assembly-page/extract.py");
  process.exit(1);
}
const G = JSON.parse(readFileSync(GEOMETRY, "utf8"));
const only = process.argv.find((a) => a.startsWith("--only="))?.slice(7);
const PLAN = join(ROOT, "build/assembly-page/plan.json");
const MOVES = join(ROOT, "build/assembly-page/moves.json");

if (process.argv.includes("--plan")) {
  const plan = Object.fromEntries(FIGURES.map((f) => {
    const spec = f.spec(G);
    return [spec.id, buildFigure(spec, { plan: true }).plan];
  }));
  writeFileSync(PLAN, JSON.stringify(plan));
  console.log("wrote build/assembly-page/plan.json");
  process.exit(0);
}
if (!existsSync(MOVES)) {
  console.error("build/assembly-page/moves.json is missing: run mise run assembly-page");
  process.exit(1);
}
const MOVED = JSON.parse(readFileSync(MOVES, "utf8"));

const escape = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);

function figureSection(f, index) {
  const spec = f.spec(G);
  const built = buildFigure(spec, { log: (m) => console.log(m), moves: MOVED[spec.id]?.moves });
  const data = { ...built.data, names: spec.steps.map((s) => s.name), start: f.start ?? "assembled" };
  const num = String(index + 1).padStart(2, "0");
  const steps = spec.steps
    .map((s, k) => `<li><button type="button" class="sp-step" data-step="${k}" aria-pressed="false"><span class="sp-num">${String(k + 1).padStart(2, "0")}</span>${escape(s.name)}</button></li>`)
    .join("");
  const notes = [
    `<div class="sp-note" data-note="assembled">${f.overview}</div>`,
    `<div class="sp-note" data-note="apart" hidden>${f.apart}</div>`,
    ...spec.steps.map((s, k) => `<div class="sp-note" data-note="${k}" hidden><h4>${String(k + 1).padStart(2, "0")} · ${escape(s.name)}</h4>${f.notes[s.id] ?? ""}</div>`),
  ].join("");
  return `
<section class="sp-section" id="${f.anchor}">
  <p class="sp-kicker">${num} · ${escape(f.kicker)}</p>
  <h2>${escape(f.title)}</h2>
  <p class="sp-lede">${f.lede}</p>
  <div class="sp-figure" data-figure>
    <script type="application/json">${JSON.stringify(data)}</script>
    <div class="sp-plate">
      <div class="sp-corners" aria-hidden="true"><span data-corner="fig">FIG ${index + 1}</span><span data-corner="title">${escape(f.short)}</span><span data-corner="hint">← → STEP · E EXPLODE · ESC ASSEMBLE</span><span data-corner="readout" data-readout></span></div>
      <div class="sp-stage" tabindex="0" role="group" aria-label="${escape(spec.label)} Use the step buttons, or the arrow keys, to go through the build.">${built.svg}</div>
      <span class="sp-live" aria-live="polite" data-live></span>
    </div>
    <div class="sp-side">
      <div class="sp-modes"><button type="button" class="sp-btn" data-step="assembled" aria-pressed="false">Assembled</button><button type="button" class="sp-btn" data-step="apart" aria-pressed="false">Exploded</button><span class="sp-arrows"><button type="button" class="sp-btn sp-icon" data-prev aria-label="Previous step">←</button><button type="button" class="sp-btn sp-icon" data-next aria-label="Next step">→</button></span></div>
      <ol class="sp-steps">${steps}</ol>
      <div class="sp-notes">${notes}</div>
    </div>
  </div>
</section>`;
}

const sections = FIGURES.filter((f) => !only || only.split(",").includes(f.anchor)).map(figureSection);
const css = readFileSync(join(HERE, "page.css"), "utf8");
const intro = readFileSync(join(HERE, "intro.html"), "utf8");
const page = `<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Build Spooder</title>
<meta name="description" content="How to assemble Spooder, a six-legged robot: one leg, the body, fitting the legs, and the wiring.">
<style>${ISO_CSS}${css}</style>
</head>
<body class="iso" data-theme="dark">
<main class="sp-page">
${intro}
${sections.join("\n")}
<footer class="sp-footer"><p>Drawn from Spooder's CAD sources: <code>hardware/spooder-assembly/geometry.py</code> places the frame and the legs, the electronics mount's <code>layout.json</code> places its parts, and each part's outline is cut from its STEP or STL file. Built by <code>tools/assembly-page/</code>; figures drawn with the anatomy kit (MIT).</p></footer>
</main>
<script>${readFileSync(join(HERE, "live.js"), "utf8")}</script>
</body>
</html>
`;
mkdirSync(OUT, { recursive: true });
writeFileSync(join(OUT, "index.html"), page);
console.log(`wrote docs/assembly/index.html (${Math.round(page.length / 1024)} KB)`);
