/**
 * Conflict: two connected cars approach one junction on crossing lanes, and
 * the square where the lanes overlap is the conflict zone. The ego car carries
 * a broadcast, rings of radio round its mast. The pointer picks the car that
 * goes first: it eases into the zone while the other eases up to its stop line
 * and yields, staggered from the car picked. The slider is the yield margin,
 * how far short of the zone the yielding car holds, in world units.
 *
 * The pattern: one of two. Tweens, a stagger by distance, and a hit test on
 * the ground plane, which never moves, split by which lane the pointer is
 * nearer.
 */
const {
  Cam, facing, fit, hull, open, poly, prism, proj, ringAt, rings, rrect, run, seg, unproj,
  tween, tset, tval, tdone, mk, solid, put, pointer, register, disposer,
} = HL;

const RW = 9, ZH = 7.5, LEN = 11, WID = 5.5, X0 = -50, X1 = 22, KH = 2, PB = 4;
const REST = [-29, -37], GO = -2, STEP = 50, ROOF = 10.2, MAST = 13.8;
// kerb blocks in the four quadrants: the back one before the cars, the rest after
const BACK = [X0 + 2, X0 + 2, -RW, -RW];
const NEAR = [[X0 + 2, RW, -RW, X1 - 2], [RW, X0 + 2, X1 - 2, -RW], [RW, RW, X1 - 2, X1 - 2]];

/** A car's local point (s along its heading, t across it) in world x, y: car 0 drives along +x, car 1 along +y. */
const wxy = (k, p, s, t) => (k ? [t, p + s] : [p + s, t]);
/** A car's local rectangle as a world footprint x0, y0, x1, y1. */
const rect = (k, p, s0, s1, t0, t1) => (k ? [t0, p + s0, t1, p + s1] : [p + s0, t0, p + s1, t1]);

function mount({ stage, svg, read }, value) {
  const bag = disposer();
  let margin = value, act = -1, nearer = -1;

  const C = Cam(45, 0.5, 2.8);
  fit(C, [[X0, X0, -PB], [X1, X1, -PB], [X1, X0, -PB], [X0, X1, -PB], [X0, X0, KH], [REST[0] - 16, -11, MAST], [-11, REST[1] - 16, MAST]], 200, 166);
  const P = proj(C), front = facing(C);

  const g = mk("g", {}, svg);
  const [pr, pi] = rings(X0, X0, X1, X1, 8, 2.2);
  put(solid(g), prism(P, front, pr, pi, -PB, 0));
  const [br, bi] = rings(...BACK, 4, 1.4);
  put(solid(g), prism(P, front, br, bi, 0, KH));

  // the conflict zone on the road, and the two stop lines it is held back from
  const sq = (h) => poly([P(-h, -h, 0), P(h, -h, 0), P(h, h, 0), P(-h, h, 0)]);
  mk("path", { d: sq(ZH), class: "nf" }, g);
  mk("path", { d: sq(ZH - 2), class: "nf lo" }, g);
  const stops = mk("path", { class: "nf lo" }, g);
  const drawStops = () => {
    const L = -(ZH + 1 + margin), e = RW - 0.8;
    stops.setAttribute("d", seg(P(L, -e, 0), P(L, e, 0)) + seg(P(-e, L, 0), P(e, L, 0)));
  };
  drawStops();

  const layer = mk("g", {}, g);
  const cars = [0, 1].map((k) => {
    const cg = mk("g", {}, layer);
    const c = {
      k, g: cg, tw: tween(REST[k]), drawn: NaN,
      wheels: mk("path", {}, cg), body: solid(cg), cab: solid(cg),
      mast: mk("path", { class: "nf" }, cg), tip: mk("circle", { r: 1, class: "dot m" }, cg),
      waves: k === 0 ? [0, 1, 2].map(() => mk("path", { class: "nf hi" }, cg)) : null,
    };
    return c;
  });

  for (const q of NEAR) { const [r, i] = rings(...q, 4, 1.4); put(solid(g), prism(P, front, r, i, 0, KH)); }

  function drawCar(c, p) {
    const k = c.k, w = (s, t, z) => P(...wxy(k, p, s, t), z);
    // the two wheels on the side that faces the viewer; the body, painted after, covers their tops
    c.wheels.setAttribute("d", [-7, 7].map((s0) => poly(Array.from({ length: 14 }, (_, i) => {
      const a = (i / 14) * 2 * Math.PI;
      return w(s0 + 2.4 * Math.cos(a), WID, 2.4 + 2.4 * Math.sin(a));
    }))).join(""));
    const [r, i] = rings(...rect(k, p, -LEN, LEN, -WID, WID), 3, 1);
    put(c.body, prism(P, front, r, i, 2.2, 6.4));
    // the cabin: a foot wider than its roof, the windscreen sloping back
    const foot = rrect(...rect(k, p, -8.5, 4.5, -4.8, 4.8), 2.4, 4);
    const top = rrect(...rect(k, p, -7, 0, -3.9, 3.9), 1.8, 4);
    const inner = rrect(...rect(k, p, -6.2, -0.8, -3.1, 3.1), 1, 4);
    put(c.cab, { sil: poly(hull(ringAt(P, foot, 6.4).concat(ringAt(P, top, ROOF)))), crease: open(ringAt(P, run(inner, front), ROOF)) });
    c.mast.setAttribute("d", seg(w(-5, 0, ROOF), w(-5, 0, MAST)));
    const tp = w(-5, 0, MAST);
    c.tip.setAttribute("cx", tp[0]); c.tip.setAttribute("cy", tp[1]);
    if (c.waves) {
      const [mx, my] = wxy(k, p, -5, 0);
      c.waves.forEach((el, n) => {
        const R = 4 + n * 3.6, z = MAST + 0.4 + n * 0.5;
        el.setAttribute("d", poly(Array.from({ length: 28 }, (_, j) => {
          const a = (j / 28) * 2 * Math.PI;
          return P(mx + R * Math.cos(a), my + R * Math.sin(a), z);
        })));
      });
    }
  }

  const B = register(stage, (_dt, now) => {
    let moving = false;
    for (const c of cars) {
      const p = tval(c.tw, now);
      if (p !== c.drawn) { c.drawn = p; drawCar(c, p); }
      if (!tdone(c.tw, now)) moving = true;
    }
    // the car nearer the viewer is painted last
    const n = cars[0].drawn >= cars[1].drawn ? 0 : 1;
    if (n !== nearer) { nearer = n; layer.append(cars[n].g); }
    return moving;
  });
  bag.add(B.unregister);

  const yieldAt = () => -(ZH + 1 + margin + LEN + 0.8);
  /** Car a goes first and the other yields (-1 sends both back); the stagger spreads from the car picked, or the one let go. */
  function setActive(a, force) {
    if (a === act && !force) return;
    const now = performance.now(), from = a >= 0 ? a : act;
    act = a;
    cars.forEach((c, i) => {
      tset(c.tw, a < 0 ? REST[i] : i === a ? GO : yieldAt(), now, Math.abs(i - from) * STEP);
      c.body.sil.classList.toggle("hi", i === a);
      c.cab.sil.classList.toggle("hi", i === a);
    });
    cars[0].waves.forEach((el) => { el.classList.toggle("hi", a !== 1); el.classList.toggle("lo", a === 1); });
    read.textContent = a < 0 ? "rest" : (a ? "b" : "a") + " first";
    B.wake();
  }

  /** Which lane the pointer is over, read on the ground plane, which never moves; -1 off the junction. */
  function hit(p) {
    const [u, v] = unproj(C, p[0], p[1], 0);
    if (u < X0 - 6 || v < X0 - 6 || u > X1 + 6 || v > X1 + 6) return -1;
    return Math.abs(v) <= Math.abs(u) ? 0 : 1;
  }

  bag.add(pointer(stage, { move: (p) => setActive(hit(p)), leave: () => setActive(-1) }));
  bag.add(() => svg.replaceChildren());
  read.textContent = "rest";

  return {
    set: (v) => { margin = v; drawStops(); if (act >= 0) setActive(act, true); },
    destroy: bag.dispose,
  };
}

hairline({
  name: "conflict",
  means: "Two connected cars meet at one conflict zone: the one under the pointer goes first, the other yields at its line.",
  rules: [1, 2, 5, 8],
  range: [1.5, 4, 7],
  tour: [[137, 135], [282, 140], null],
  mount,
});
