// The figures: which parts, in which steps, from which side.
import { compose, translation } from "./render.mjs";

const find = (leg, key) => {
  const [group, part] = key.split("/");
  const hit = leg.parts.find((p) => p.group === group && p.part === part);
  if (!hit) throw new Error(`no ${key} in leg ${leg.leg}`);
  return hit;
};

/** Fig 1: one leg, built up from its servos, in the leg's own frame (pivot at the origin, pointing +x). */
export function legSpec(G) {
  const leg = G.legs[4];
  const local = translation(leg.pivot.map((x) => -x));
  const part = (key, extra = {}) => {
    const p = find(leg, key);
    return { part: p.part, label: p.part, m: compose(local, p.m), def: G.parts[p.part], ...extra };
  };
  // Off the robot, a leg is two blocks: the coxa block (the femur servo in its
  // mount on the Coxa Bearing Side) and the tibia. The rest of the leg can only
  // go on at the robot (Fig 3): the connectors' tongues lock between the coxa
  // plates' ears, and the femur plates straddle the coxa block and the tibia.
  return {
    id: "leg",
    label: "The two blocks of one Spooder leg, built off the robot step by step: the femur servo in its mount on the Coxa Bearing Side, and the tibia, built up from its horn plate with the sprung foot, the support and the tibia servo.",
    width: 640,
    height: 470,
    azimuth: -45,
    elevation: 32,
    steps: [
      { id: "femur-servo", name: "Femur servo", parts: [part("Coxa/MG996R"), part("Coxa/Servo Mount", { accent: true, move: [0, 0, 0] })] },
      { id: "coxa-bearing", name: "Coxa bearing plate", parts: [part("Coxa/Coxa Bearing Side"), part("Coxa/Bearing Axle Mount")] },
      // The tibia is built up from its horn plate: the foot, then the support
      // down the tibia from the knee end (the servo's mount would block it),
      // then the servo in its mount (seated in it first, off the leg).
      { id: "tibia-right", name: "Tibia horn plate", parts: [part("Tibia/Tibia Right")] },
      { id: "foot", name: "Foot", together: true, parts: [part("Tibia/Foot Left", { accent: true }), part("Tibia/Foot Shaft"), part("Tibia/Foot Tip"), part("Tibia/Foot Right", { accent: true })] },
      { id: "tibia-support", name: "Tibia support", parts: [part("Tibia/Tibia Support", { accent: true })] },
      { id: "tibia-servo", name: "Tibia servo", together: true, parts: [part("Tibia/Servo Mount", { accent: true }), part("Tibia/MG996R")] },
      { id: "tibia-left", name: "Tibia bearing plate", parts: [part("Tibia/Tibia Left"), part("Tibia/Bearing Axle Mount")] },
    ],
  };
}

const IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]];
const SIDE = ["left front", "left middle", "left rear", "right rear", "right middle", "right front"];

// The electronics mount's parts, in the order they go in. The deck is built
// off the robot first as far as its screws from below need: the buck shelf
// is screwed from under it, so the Schottky diode (tied beside the servo
// converter, under the shelf), the servo converter (which the shelf stops)
// and the buck go on before the deck goes onto the frame. The XT60E-M inlet
// stands over the rear-left floor screw, so the power panel with the inlet
// and the rocker, the fuse and the inlet clamp (screwed from above, holding
// the fuse with the inlet's negative) go on once the deck is screwed down,
// and then the boards: each holder after the parts it stands over (the
// junction shelf between the two 221-413s, the + holder over the Servo 2040
// and the fuse), the bridge board last, on its holder (screwed to it off the
// robot, then the two go on together and the holder is screwed to the deck's
// three columns).
const DECK = [
  ["mount", "spacer"], ["mount", "deck"],
  ["held", "schottky"], ["held", "servo-converter"], ["mount", "buck-shelf"], ["held", "buck"],
];
const BOARDS = [
  ["mount", "power-panel"], ["held", "xt60e-inlet"], ["held", "kcd4-switch"], ["held", "fuse"], ["mount", "inlet-clamp"],
  ["held", "servo-2040"], ["held", "imu"],
  ["held", "wago-221-420-minus"], ["held", "wago-221-413-minus"], ["mount", "junction-shelf"], ["held", "wago-221-413-plus"],
  ["mount", "plus-holder"], ["held", "wago-221-420-plus"], ["held", "divider"],
  ["mount", "bridge-holder"], ["held", "ws35-board"],
];

/** The body's parts: frame, coxa servos and their mounts, axle mounts, the electronics mount. */
function bodyParts(G, defs, { boards = true, cover = true } = {}) {
  const fixed = (key) =>
    G.legs.map((leg) => {
      const p = find(leg, key);
      return { part: p.part, label: `${p.part} (leg ${leg.leg})`, m: p.m, def: defs[p.part], accent: p.part === "Servo Mount" };
    });
  // A name the mount's layout no longer has is an error, not a part left out.
  const mount = (name) => {
    const m = G.mount.find((x) => x.part === `mount/${name}`);
    if (!m) throw new Error(`the mount's layout has no printed part ${name}`);
    return m.placements.map((pm) => ({ part: m.part, label: name, m: pm, def: defs[m.part], accent: m.colour !== "black" }));
  };
  const held = (name) => {
    const h = G.held.find((x) => x.name === name);
    if (!h) throw new Error(`the mount's layout has no held part ${name}`);
    return [{ part: h.part, label: name, m: IDENTITY, def: defs[h.part] }];
  };
  const item = ([kind, name]) => (kind === "held" ? held(name) : mount(name));
  return {
    bottom: [{ part: "Frame Bottom", label: "Frame Bottom", m: IDENTITY, def: defs["Frame Bottom"] }],
    servos: [...fixed("Fixed/MG996R"), ...fixed("Fixed/Servo Mount")],
    top: [{ part: "Frame Top", label: "Frame Top", m: IDENTITY, def: defs["Frame Top"] }, ...fixed("Fixed/Bearing Axle Mount")],
    // Without the boards, the printed parts alone, in the same order.
    deck: (boards ? DECK : DECK.filter(([kind]) => kind === "mount")).flatMap(item),
    boards: (boards ? BOARDS : BOARDS.filter(([kind]) => kind === "mount")).flatMap(item),
    cover: cover ? ["cover", "bumper", "boot-plunger"].flatMap(mount) : [],
  };
}

/** Fig 2: the body, stacked up from the bottom plate. */
export function bodySpec(G) {
  const b = bodyParts(G, { ...G.parts, ...G.medium });
  return {
    id: "body",
    label: "Spooder's body, built up from the bottom: Frame Bottom, the six coxa servos in their mounts, Frame Top with the six Bearing Axle Mounts, the electronics deck with the servo converter, the buck and the power panel, the boards and splitters with their holders, and the cover with its bumpers and BOOT plunger.",
    width: 640,
    height: 600,
    azimuth: 36,
    elevation: 30,
    steps: [
      { id: "bottom", name: "Frame Bottom", move: [0, 0, -40], parts: b.bottom },
      { id: "servos", name: "Coxa servos", move: [0, 0, 70], parts: b.servos },
      { id: "top", name: "Frame Top", move: [0, 0, 120], parts: b.top },
      { id: "deck", name: "Electronics deck", move: [0, 0, 185], parts: b.deck },
      { id: "boards", name: "Boards", move: [0, 0, 280], parts: b.boards },
      { id: "cover", name: "Cover", move: [0, 0, 370], parts: b.cover },
    ],
  };
}

/** Fig 3: the six legs onto the body. */
export function legsSpec(G) {
  const defs = G.coarse;
  const b = bodyParts(G, defs, { boards: false });
  const body = [...b.bottom, ...b.servos, ...b.top, ...b.deck, ...b.boards, ...b.cover].map((p) => ({ ...p, check: G.parts[p.part] }));
  const accent = ["Servo Mount", "Femur Support", "Tibia Support", "Foot Left", "Foot Right", "Hubcap"];
  // Drawn from the coarse cut; paths are found and checked on the exact solids (solve.py).
  const placed = (leg, p) => ({ part: p.part, label: `${p.part} (leg ${leg.leg})`, m: p.m, def: defs[p.part], check: G.parts[p.part], unit: leg.leg, accent: accent.includes(p.part) });
  // One leg (the right front, nearest the viewer) is shown going on, stage by
  // stage; the other five, fitted the same way, are in place before it (they
  // fade in: moving them as units would carry the coxa link through the frame).
  const SHOWN = 5;
  const each = (keys) => keys.map((k) => placed(G.legs[SHOWN], find(G.legs[SHOWN], k)));
  const others = G.legs.filter((leg) => leg.leg !== SHOWN).flatMap((leg) => leg.parts.map((p) => placed(leg, p)));
  const COXA_BLOCK = ["Coxa/MG996R", "Coxa/Servo Mount", "Coxa/Coxa Bearing Side", "Coxa/Bearing Axle Mount"];
  const TIBIA = ["Tibia/Tibia Right", "Tibia/Foot Left", "Tibia/Foot Shaft", "Tibia/Foot Tip", "Tibia/Foot Right", "Tibia/Tibia Support", "Tibia/Servo Mount", "Tibia/MG996R", "Tibia/Tibia Left", "Tibia/Bearing Axle Mount"];
  // A leg goes together on the robot: the connectors onto the coxa servo's
  // spline and the frame's axle, the coxa block, the coxa link's other plate,
  // then the femur round the coxa block and the tibia. Blocks move as one.
  const legSteps = [
    { id: "horn-connectors", name: "Coxa horn connector", move: [0, 0, -60], parts: each(["Coxa/Coxa Horn Connector"]) },
    { id: "bearing-connectors", name: "Coxa bearing connector", move: [0, 0, 60], parts: each(["Coxa/Coxa Bearing Connector"]) },
    { id: "coxa-blocks", name: "Coxa block", together: true, distance: 35, parts: each(COXA_BLOCK) },
    { id: "coxa-horn", name: "Coxa horn plate", distance: 25, parts: each(["Coxa/Coxa Horn Side"]) },
    { id: "femur-horn", name: "Femur horn plate", distance: 22, parts: each(["Femur/Femur Horn Side"]) },
    { id: "tibias", name: "Tibia", together: true, distance: 25, parts: each(TIBIA) },
    { id: "femur-supports", name: "Femur support", distance: 18, parts: each(["Femur/Femur Support"]) },
    { id: "femur-bearing", name: "Femur bearing plate", distance: 22, parts: each(["Femur/Femur Bearing Side"]) },
    { id: "hubcaps", name: "Hubcaps", distance: 20, parts: each(["Fixed/Hubcap", "Coxa/Hubcap", "Tibia/Hubcap"]) },
  ];
  return {
    id: "legs",
    label: "Spooder's body with five legs fitted and the sixth, the right front, going together on it stage by stage: the coxa connectors onto the coxa servo's spline and the frame's axle, the coxa block, the coxa link's other plate, the femur's horn plate, the tibia, the femur support, the femur's bearing plate and the hubcaps.",
    width: 640,
    height: 520,
    // Fitted legs on either side: parts leaving along a plate normal go short,
    // and a step that leaves the way an earlier one did goes only gap further.
    gap: 10,
    azimuth: 36,
    elevation: 30,
    step: 0.6,
    focusFrom: 2,
    leastZoom: 0.32,
    steps: [
      { id: "body", name: "Body", move: [0, 0, 0], parts: body },
      { id: "other-legs", name: "Five legs fitted", move: [0, 0, 0], parts: others },
      ...legSteps,
    ],
  };
}
