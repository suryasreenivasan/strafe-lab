/* Motion: turns a plan into timed paths that respect the robot's limits, then simulates a
   mecanum robot following them. No drawing and no page access in this file. */
(function (root) {
  'use strict';
  const L = root.StrafeLab = root.StrafeLab || {};
  const { DEG, wrap, shortTurn, bezier, direction, arcTable, robotCorners, outsideField, hitsRect } = L.geo;
  const AUTO_SECONDS = 30;
  const SPACING = 0.5;      // inches between samples along a path
  const MARGIN = 0.97;      // plan to 97% of the acceleration limits, so rounding never exceeds them
  const SMOOTH = 2 * DEG;   // a bigger kink than this at a drive-through join forces a stop
  const DT = 0.01, LAG = 0.1; // simulation step and drivetrain response time, seconds

  /** Share of full wheel speed a robot-frame velocity needs; above 1 is impossible.
      Forward, strafe and turning all draw on the same four wheels, so they add up. */
  function wheelLoad(robot, vf, vs, w) {
    return Math.abs(vf) / robot.vForward + Math.abs(vs) / robot.vStrafe + Math.abs(w) / (robot.turnRate * DEG);
  }

  /** Sample one drive step evenly by arc length. */
  function sampleDrive(step, from, index) {
    const pts = [from, ...step.ctrl, { x: step.x, y: step.y }];
    const table = arcTable(pts), len = table.length;
    const h0 = from.h * DEG, h1 = step.h * DEG, turn = shortTurn(h0, h1);
    const n = len < 0.01 ? 0 : Math.max(20, Math.ceil(len / SPACING));
    const out = [];
    let phi = 0, th = 0;
    for (let i = 0; i <= n; i++) {
      const u = n ? i / n : 1, t = n ? table.tAt(u * len) : 1, p = bezier(pts, t);
      const dir = len < 0.01 ? h1 : direction(pts, t);
      phi = i ? phi + wrap(dir - phi) : dir;
      // Pedro's linear interpolation: shortest way round, by fraction of path length.
      const want = step.mode === 'tangent' ? phi : step.mode === 'reverse' ? phi + Math.PI
        : step.mode === 'constant' ? h1 : h0 + turn * u;
      th = i ? th + wrap(want - th) : want;
      out.push({ x: p.x, y: p.y, th, phi, s: u * len, step: index });
    }
    // Curvature and turn per inch, from differences between neighbours.
    for (let i = 0; i <= n; i++) {
      const a = out[Math.max(0, i - 1)], b = out[Math.min(n, i + 1)], ds = b.s - a.s || 1;
      out[i].k = (b.phi - a.phi) / ds;
      out[i].dth = (b.th - a.th) / ds;
    }
    return { samples: out, length: len, pts, startHeading: out[0].th, endHeading: out[n].th };
  }

  /** Give every sample of a chain a speed and a time: a speed cap, then a forward and a backward pass. */
  function profile(samples, robot) {
    const share = robot.cruise / 100 * MARGIN; // the rest is headroom for the follower's corrections
    const A = robot.accel * share, AT = robot.turnAccel * DEG * share, n = samples.length;
    const cap = samples.map(p => {
      const d = p.phi - p.th;
      const v = robot.cruise / 100 / wheelLoad(robot, Math.cos(d), Math.sin(d), p.dth);
      return Math.min(v, Math.sqrt(0.7 * A / Math.max(1e-9, Math.abs(p.k)))); // cornering
    });
    cap[0] = cap[n - 1] = 0;
    for (let i = 1; i < n; i++) if (samples[i].s === samples[i - 1].s) { // a join between two drives
      const a = samples[i - 1], b = samples[i];
      if (Math.abs(wrap(b.phi - a.phi)) > SMOOTH || Math.abs(wrap(b.th - a.th)) > SMOOTH) cap[i] = cap[i - 1] = b.sharp = 0;
      else cap[i] = cap[i - 1] = Math.min(cap[i], cap[i - 1]);
    }
    const v = cap.slice();
    const step = (from, to) => { // fastest speed at `to` that can be reached from `from`
      const p = samples[from], q = samples[to], ds = Math.abs(q.s - p.s);
      if (ds === 0) return Math.min(v[to], v[from]);
      const k = Math.max(Math.abs(p.k), Math.abs(q.k)), w = Math.max(Math.abs(p.dth), Math.abs(q.dth));
      let best = v[from];
      for (let pass = 0; pass < 2; pass++) { // acceleration left over after cornering
        const side = k * Math.max(best, v[from]) ** 2;
        const a = Math.min(Math.sqrt(Math.max(0.09 * A * A, A * A - side * side)), w > 0 ? AT / w : Infinity);
        best = Math.min(v[to], Math.sqrt(v[from] ** 2 + 2 * a * ds));
      }
      return best;
    };
    for (let i = 1; i < n; i++) v[i] = step(i - 1, i);
    for (let i = n - 2; i >= 0; i--) v[i] = step(i + 1, i);
    let t = 0;
    samples.forEach((p, i) => {
      if (i) { const ds = p.s - samples[i - 1].s; if (ds > 0) t += 2 * ds / (v[i] + v[i - 1]); }
      p.v = v[i]; p.t = t;
    });
    return t;
  }

  /** Plan -> list of blocks: {kind: 'path', samples} or {kind: 'hold', pose}. */
  function build(plan) {
    const blocks = [], drives = {}, notes = [];
    let at = { x: plan.start.x, y: plan.start.y, h: plan.start.h }, chain = null, t = 0;
    const close = () => {
      if (!chain) return;
      chain.duration = profile(chain.samples, plan.robot);
      chain.t0 = t; t += chain.duration;
      for (let i = 1; i < chain.samples.length; i++) if (chain.samples[i].sharp === 0) {
        notes.push({ level: 'info', step: chain.samples[i - 1].step, text: 'has a sharp join after it, so the robot stops there anyway. Smooth the join to drive through.' });
      }
      blocks.push(chain); chain = null;
    };
    plan.steps.forEach((s, i) => {
      if (s.type !== 'drive') {
        close();
        blocks.push({ kind: 'hold', step: i, pose: { x: at.x, y: at.y, th: at.h * DEG }, duration: s.ms / 1000, t0: t });
        t += s.ms / 1000;
        return;
      }
      const d = drives[i] = sampleDrive(s, at, i);
      if (d.length < 0.01) notes.push({ level: 'warn', step: i, text: 'has no length. Move its end point, or delete it.' });
      const jump = Math.abs(wrap(d.startHeading - at.h * DEG)) / DEG;
      if (jump > 15) notes.push({ level: 'warn', step: i, text: `starts with a sudden ${Math.round(jump)}° heading change. The robot will turn while it drives.` });
      if (s.mode === 'linear' && Math.abs(Math.abs(wrap(s.h * DEG - at.h * DEG)) - Math.PI) < 0.5 * DEG) {
        notes.push({ level: 'info', step: i, text: 'turns exactly halfway round, so the direction is a coin toss. Change the heading by a few degrees to choose.' });
      }
      const offset = chain ? chain.samples[chain.samples.length - 1].s : 0;
      if (!chain) chain = { kind: 'path', samples: [], first: i };
      for (const p of d.samples) { p.s += offset; chain.samples.push(p); }
      chain.last = i;
      at = { x: s.x, y: s.y, h: d.endHeading / DEG };
      const next = plan.steps[i + 1];
      if (s.stop || !next || next.type !== 'drive') close();
    });
    close();
    return { blocks, drives, notes, planned: t, end: at };
  }

  /** Where the plan wants the robot `t` seconds into a path block. */
  function reference(block, t) {
    const a = block.samples, n = a.length;
    if (t >= block.duration || n < 2) { const p = a[n - 1]; return { x: p.x, y: p.y, th: p.th, vx: 0, vy: 0, w: 0, step: p.step }; }
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (a[m].t <= t) lo = m; else hi = m; }
    const p = a[lo], q = a[hi], T = q.t - p.t || 1e-9, u = t - p.t, ds = q.s - p.s;
    const v = p.v + (q.v - p.v) * u / T, f = ds ? (p.v * u + (q.v - p.v) * u * u / T / 2) / ds : 1;
    const phi = p.phi + wrap(q.phi - p.phi) * f, th = p.th + wrap(q.th - p.th) * f;
    return { x: p.x + (q.x - p.x) * f, y: p.y + (q.y - p.y) * f, th, vx: v * Math.cos(phi), vy: v * Math.sin(phi), w: v * (p.dth + (q.dth - p.dth) * f), step: q.step };
  }

  function rng(seed) { // mulberry32
    let a = seed >>> 0;
    return () => { a = (a + 0x6D2B79F5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  }

  /** Drive the simulated robot along the route. Returns a log with one entry per DT. */
  function simulate(plan, route) {
    const R = plan.robot, F = plan.follower, rand = rng(F.seed), log = [], late = [], spans = [];
    const s = { x: plan.start.x, y: plan.start.y, th: plan.start.h * DEG, vx: 0, vy: 0, w: 0 };
    const push = { x: 0, y: 0, w: 0 };
    let t = 0, maxErr = 0, sum = 0;
    const record = ref => {
      const err = Math.hypot(ref.x - s.x, ref.y - s.y);
      maxErr = Math.max(maxErr, err); sum += err * err;
      log.push({ t, x: s.x, y: s.y, th: s.th, vx: s.vx, vy: s.vy, w: s.w, rx: ref.x, ry: ref.y, rth: ref.th, err, step: ref.step });
    };
    const tick = ref => {
      // Follower: planned velocity plus corrections for position and velocity error.
      let cx = ref.vx + F.kP * (ref.x - s.x) + F.kD * (ref.vx - s.vx);
      let cy = ref.vy + F.kP * (ref.y - s.y) + F.kD * (ref.vy - s.vy);
      let cw = ref.w + F.kPh * wrap(ref.th - s.th) + F.kDh * (ref.w - s.w);
      const load = (vx, vy, w) => { const c = Math.cos(s.th), n = Math.sin(s.th); return wheelLoad(R, vx * c + vy * n, vy * c - vx * n, w); };
      const over = load(cx, cy, cw);
      if (over > 1) { cx /= over; cy /= over; cw /= over; }
      // Drivetrain: speed moves toward the command with a lag, within the acceleration limits.
      let ax = (cx - s.vx) / LAG, ay = (cy - s.vy) / LAG;
      const a = Math.hypot(ax, ay), max = R.turnAccel * DEG;
      if (a > R.accel) { ax *= R.accel / a; ay *= R.accel / a; }
      const aw = Math.max(-max, Math.min(max, (cw - s.w) / LAG));
      if (F.push > 0) { // a slowly changing random shove
        const keep = Math.exp(-DT / 0.4), kick = Math.sqrt(1 - keep * keep) * F.push * 1.7;
        push.x = push.x * keep + kick * (rand() * 2 - 1);
        push.y = push.y * keep + kick * (rand() * 2 - 1);
        push.w = push.w * keep + kick * (rand() * 2 - 1) * 0.06;
      }
      // The command is always within the wheel limit. The robot itself can be over it for a moment while it
      // turns (sideways is slower than forward), because it can only brake as hard as its grip allows.
      s.vx += (ax + push.x) * DT; s.vy += (ay + push.y) * DT; s.w += (aw + push.w) * DT;
      s.x += s.vx * DT; s.y += s.vy * DT; s.th += s.w * DT;
      t += DT;
      record(ref);
    };
    record({ x: s.x, y: s.y, th: s.th, step: 0 });
    for (const b of route.blocks) {
      const t0 = t;
      if (b.kind === 'hold') {
        const ref = { x: b.pose.x, y: b.pose.y, th: b.pose.th, vx: 0, vy: 0, w: 0, step: b.step };
        for (let i = Math.round(b.duration / DT); i > 0; i--) tick(ref);
        spans.push({ step: b.step, t0, t1: t });
        continue;
      }
      for (let u = DT; u < b.duration + DT; u += DT) tick(reference(b, u));
      const end = reference(b, Infinity);
      let extra = 0; // like a real follower, wait until close enough before moving on
      const off = () => Math.hypot(end.x - s.x, end.y - s.y) > 1 || Math.abs(wrap(end.th - s.th)) > 3 * DEG || Math.hypot(s.vx, s.vy) > 4;
      while (off() && extra < 1.5) { tick(end); extra += DT; }
      if (off()) late.push(b.last);
      for (let i = b.first; i <= b.last; i++) { // split the chain at the planned join times
        const own = b.samples.filter(p => p.step === i);
        spans.push({ step: i, t0: t0 + own[0].t, t1: i === b.last ? t : t0 + own[own.length - 1].t });
      }
    }
    return { log, spans, time: t, maxErr, rmsErr: Math.sqrt(sum / log.length), late };
  }

  /** Everything worth telling the user, in step order. `step` is an index, or -1 for the start or whole routine. */
  function check(plan, route, sim, season) {
    const out = [], seen = new Set(), R = plan.robot;
    const add = (level, step, text, t) => { const key = step + text; if (!seen.has(key)) { seen.add(key); out.push({ level, step, text, t }); } };
    const solids = (plan.season === 'biobuzz' ? L.biobuzz.elements(plan.field).solids : []).concat(plan.obstacles);
    const look = (x, y, th, tol) => {
      const c = robotCorners(x, y, th, R.length, R.width);
      const o = solids.find(q => hitsRect(c, q));
      return { wall: outsideField(c, plan.field, tol), hit: o && (o.name || 'an obstacle') };
    };
    const bad = new Set();
    const s = look(plan.start.x, plan.start.y, plan.start.h * DEG, 0.1);
    if (s.wall) { add('bad', -1, 'Start: the robot is partly outside the field.'); bad.add('-1w'); }
    if (s.hit) { add('bad', -1, `Start: the robot overlaps ${s.hit}.`); bad.add('-1h'); }
    for (const b of route.blocks) if (b.kind === 'path') for (const p of b.samples) {
      const r = look(p.x, p.y, p.th, 0.1);
      if (r.wall && !bad.has(p.step + 'w')) { bad.add(p.step + 'w'); add('bad', p.step, 'leaves the field.'); }
      if (r.hit && !bad.has(p.step + 'h')) { bad.add(p.step + 'h'); add('bad', p.step, `hits ${r.hit}.`); }
    }
    // Then the simulated robot, for trouble the plan alone doesn't show.
    const near = (i, k) => bad.has(i + k) || bad.has((i - 1) + k) || (i === 0 && bad.has('-1' + k));
    for (let i = 0; i < sim.log.length; i += 3) {
      const e = sim.log[i], r = look(e.x, e.y, e.th, 0.25);
      if (r.wall && !near(e.step, 'w')) { bad.add(e.step + 'w'); add('bad', e.step, 'is planned inside the field, but the simulated robot drifts over the edge.', e.t); }
      if (r.hit && !near(e.step, 'h')) { bad.add(e.step + 'h'); add('bad', e.step, `is planned clear, but the simulated robot drifts into ${r.hit}.`, e.t); }
    }
    if (season) for (const w of season.warnings) add(w.level, w.step, w.text);
    for (const n of route.notes) add(n.level, n.step, n.text);
    for (const i of sim.late) add('warn', i, 'never settles close enough to its end point. Check the follower gains.');
    if (sim.time > AUTO_SECONDS) add('bad', -1, `The routine takes ${sim.time.toFixed(1)} s, ${(sim.time - AUTO_SECONDS).toFixed(1)} s over the 30 s autonomous period.`);
    const rank = { bad: 0, warn: 1, info: 2 };
    return out.sort((a, b) => rank[a.level] - rank[b.level] || a.step - b.step);
  }

  function run(plan) {
    const route = build(plan), sim = simulate(plan, route);
    const outline = (x, y, th) => robotCorners(x, y, th, plan.robot.length, plan.robot.width);
    const season = plan.season === 'biobuzz' ? L.biobuzz.rules(plan, route, sim, outline) : null;
    return { route, sim, season, warnings: check(plan, route, sim, season) };
  }

  /** Move a drive's first control point so it leaves in the direction the previous drive arrives. */
  function smoothJoin(plan, index) {
    const a = plan.steps[index], b = plan.steps[index + 1];
    if (!a || !b || a.type !== 'drive' || b.type !== 'drive') return false;
    let from = plan.start;
    for (let i = 0; i < index; i++) if (plan.steps[i].type === 'drive') from = plan.steps[i];
    const phi = direction([from, ...a.ctrl, a], 1);
    const reach = b.ctrl.length ? Math.hypot(b.ctrl[0].x - a.x, b.ctrl[0].y - a.y) : Math.hypot(b.x - a.x, b.y - a.y) / 2;
    const S = plan.field, dx = Math.cos(phi), dy = Math.sin(phi);
    let d = Math.max(4, reach); // shorten to stay on the field, keeping the direction exact
    if (dx > 1e-9) d = Math.min(d, (S - a.x) / dx); if (dx < -1e-9) d = Math.min(d, -a.x / dx);
    if (dy > 1e-9) d = Math.min(d, (S - a.y) / dy); if (dy < -1e-9) d = Math.min(d, -a.y / dy);
    const c = { x: L.plan.round(a.x + d * dx), y: L.plan.round(a.y + d * dy) };
    if (d < 1) return false;
    if (b.ctrl.length) b.ctrl[0] = c; else b.ctrl.push(c);
    a.stop = false;
    return true;
  }

  L.motion = { AUTO_SECONDS, DT, wheelLoad, build, profile, reference, simulate, check, run, smoothJoin };
})(globalThis);
