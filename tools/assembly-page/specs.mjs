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
  return {
    id: "leg",
    label: "One leg of Spooder, exploded step by step: the femur servo in its mount between the coxa plates, the tibia servo between the tibia plates with the sprung foot, and the femur plates joining the two servos' horns and bearings.",
    width: 640,
    height: 470,
    azimuth: -45,
    elevation: 32,
    steps: [
      { id: "femur-servo", name: "Femur servo", parts: [part("Coxa/MG996R"), part("Coxa/Servo Mount", { accent: true, move: [0, 0, 0] })] },
      { id: "coxa-plates", name: "Coxa plates", parts: [part("Coxa/Coxa Horn Side"), part("Coxa/Coxa Bearing Side"), part("Coxa/Bearing Axle Mount")] },
      { id: "coxa-connectors", name: "Coxa connectors", parts: [part("Coxa/Coxa Horn Connector"), part("Coxa/Coxa Bearing Connector")] },
      { id: "tibia-servo", name: "Tibia servo", parts: [part("Tibia/MG996R"), part("Tibia/Servo Mount", { accent: true, move: [0, 0, 0] })] },
      { id: "tibia-plates", name: "Tibia plates", parts: [part("Tibia/Tibia Right"), part("Tibia/Tibia Left"), part("Tibia/Tibia Support", { accent: true }), part("Tibia/Bearing Axle Mount")] },
      { id: "foot", name: "Foot", parts: [part("Tibia/Foot Left", { accent: true }), part("Tibia/Foot Right", { accent: true }), part("Tibia/Foot Shaft"), part("Tibia/Foot Tip")] },
      { id: "femur", name: "Femur", distance: 85, parts: [part("Femur/Femur Horn Side"), part("Femur/Femur Support", { accent: true }), part("Femur/Femur Bearing Side"), part("Coxa/Hubcap", { accent: true }), part("Tibia/Hubcap", { accent: true })] },
    ],
  };
}

const IDENTITY = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]];
const SIDE = ["left front", "left middle", "left rear", "right rear", "right middle", "right front"];

/** The body's parts: frame, coxa servos and their mounts, axle mounts, the electronics mount. */
function bodyParts(G, defs, { boards = true, cover = true } = {}) {
  const fixed = (key) =>
    G.legs.map((leg) => {
      const p = find(leg, key);
      return { part: p.part, label: `${p.part} (leg ${leg.leg})`, m: p.m, def: defs[p.part], accent: p.part === "Servo Mount" };
    });
  const mount = (names) =>
    G.mount
      .filter((m) => names.includes(m.part))
      .flatMap((m) => m.placements.map((pm, k) => ({ part: m.part, label: m.part.slice(6), m: pm, def: defs[m.part], accent: m.colour !== "black" })));
  const held = (names) => G.held.filter((h) => names.includes(h.name)).map((h) => ({ part: h.part, label: h.name, m: IDENTITY, def: defs[h.part] }));
  return {
    bottom: [{ part: "Frame Bottom", label: "Frame Bottom", m: IDENTITY, def: defs["Frame Bottom"] }],
    servos: [...fixed("Fixed/MG996R"), ...fixed("Fixed/Servo Mount")],
    top: [{ part: "Frame Top", label: "Frame Top", m: IDENTITY, def: defs["Frame Top"] }, ...fixed("Fixed/Bearing Axle Mount")],
    deck: mount(["mount/deck", "mount/spacer", "mount/lm2596-standoff", "mount/imu-pad", "mount/t-display-holder", "mount/intake-fan-holder", "mount/exhaust-fan-holder-left", "mount/exhaust-fan-holder-right"]),
    boards: boards ? held(["servo 2040", "szbk07", "lm2596", "t-display", "xt60", "fuse holder", "schottky diode", "exhaust fan", "intake fan"]) : [],
    cover: cover ? mount(["mount/cover", "mount/bumper"]) : [],
  };
}

/** Fig 2: the body, stacked up from the bottom plate. */
export function bodySpec(G) {
  const b = bodyParts(G, { ...G.parts, ...G.medium });
  return {
    id: "body",
    label: "Spooder's body, built up from the bottom: Frame Bottom, the six coxa servos in their mounts, Frame Top with the six Bearing Axle Mounts, the electronics deck with its holders, the boards, and the cover with its bumpers.",
    width: 640,
    height: 600,
    azimuth: 36,
    elevation: 30,
    steps: [
      { id: "bottom", name: "Frame Bottom", move: [0, 0, -40], parts: b.bottom },
      { id: "servos", name: "Coxa servos", move: [0, 0, 70], parts: b.servos },
      { id: "top", name: "Frame Top", move: [0, 0, 120], parts: b.top },
      { id: "deck", name: "Electronics deck", move: [0, 0, 185], parts: b.deck },
      { id: "boards", name: "Boards", move: [0, 0, 255], parts: b.boards },
      { id: "cover", name: "Cover", move: [0, 0, 340], parts: b.cover },
    ],
  };
}

/** Fig 3: the six legs onto the body. */
export function legsSpec(G) {
  const defs = G.coarse;
  const b = bodyParts(G, defs, { boards: false });
  const body = [...b.bottom, ...b.servos, ...b.top, ...b.deck, ...b.cover];
  const legSteps = G.legs.map((leg) => {
    const r = Math.hypot(leg.pivot[0], leg.pivot[1]);
    const out = [(leg.pivot[0] / r) * 120, (leg.pivot[1] / r) * 120, 70];
    const parts = leg.parts
      .filter((p) => p.group !== "Fixed" || p.part === "Hubcap")
      .map((p) => ({ part: p.part, label: `${p.part} (leg ${leg.leg})`, m: p.m, def: defs[p.part], accent: ["Servo Mount", "Femur Support", "Tibia Support", "Foot Left", "Foot Right", "Hubcap"].includes(p.part) }));
    return { id: `leg${leg.leg}`, name: `Leg ${leg.leg + 1}, ${SIDE[leg.leg]}`, move: out, parts };
  });
  return {
    id: "legs",
    label: "Spooder's body with its six legs going on, one by one: each leg's coxa connectors drop over its coxa servo's horn under the frame and the frame's axle above it, and a hubcap closes the axle.",
    width: 640,
    height: 520,
    azimuth: 36,
    elevation: 30,
    step: 0.6,
    steps: [{ id: "body", name: "Body", move: [0, 0, 0], parts: body }, ...legSteps],
  };
}
