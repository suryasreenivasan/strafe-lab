/* Runs in any browser: open dev/tests.html, or use `python dev/test.py`. */
(function () {
  'use strict';
  const { geo, plan: P, motion: M, exporter: X } = StrafeLab, { DEG } = geo, out = [];
  let failed = 0;
  const ok = (name, pass, detail) => { if (!pass) failed++; out.push(`${pass ? 'ok  ' : 'FAIL'} ${name}${detail ? '  (' + detail + ')' : ''}`); };
  const only = decodeURIComponent(location.hash.slice(1)); // '#limits' runs one group
  const test = (name, f) => {
    if (only && only !== name) return;
    const t = performance.now();
    try { f(); } catch (e) { ok(name, false, e.stack); }
    out.push(`     [${name}: ${Math.round(performance.now() - t)} ms]`);
  };
  let seed = 7;
  const rnd = (a, b) => { seed = (seed * 48271) % 2147483647; return a + (b - a) * seed / 2147483647; };
  const pt = () => ({ x: P.round(rnd(12, 132)), y: P.round(rnd(12, 132)) });
  function randomPlan() {
    const p = P.blank();
    p.start = Object.assign(pt(), { h: P.round(rnd(-179, 180)) });
    const n = 1 + Math.floor(rnd(0, 7));
    for (let i = 0; i < n; i++) {
      const kind = rnd(0, 1);
      if (kind < 0.12) p.steps.push({ type: 'wait', ms: 300 });
      else if (kind < 0.25) p.steps.push({ type: 'action', name: 'Do "it" \\u00' + i, ms: i % 2 ? 0 : 400 });
      else p.steps.push(Object.assign({ type: 'drive' }, pt(), { ctrl: Array.from({ length: Math.floor(rnd(0, 4.99)) }, pt),
        mode: P.MODES[Math.floor(rnd(0, 3.999))], h: P.round(rnd(-179, 180)), stop: rnd(0, 1) < 0.6 }));
    }
    p.obstacles.push(Object.assign(pt(), { w: 10, h: 6 }));
    Object.assign(p.robot, { vForward: rnd(30, 90), vStrafe: rnd(20, 60), accel: rnd(20, 120), cruise: rnd(50, 100), turnAccel: rnd(200, 1500) });
    return P.clean(p);
  }
  const plans = Array.from({ length: 150 }, randomPlan).concat([P.sample()]);

  test('arc length', () => {
    ok('arc length of a 3-4-5 line is 5', Math.abs(geo.arcTable([{ x: 0, y: 0 }, { x: 3, y: 4 }]).length - 5) < 1e-9);
    // y = x^2 from 0 to 1 as a quadratic Bezier; exact length = sqrt(5)/2 + asinh(2)/4
    const parabola = [{ x: 0, y: 0 }, { x: 0.5, y: 0 }, { x: 1, y: 1 }], exact = Math.sqrt(5) / 2 + Math.asinh(2) / 4;
    ok('arc length of a parabola matches the exact formula', Math.abs(geo.arcTable(parabola).length - exact) < 1e-9);
    let worst = 0, spacing = 0;
    for (let i = 0; i < 40; i++) {
      const pts = [pt(), pt(), pt(), pt()], table = geo.arcTable(pts), N = 20000;
      let sum = 0, a = pts[0];
      for (let k = 1; k <= N; k++) { const b = geo.bezier(pts, k / N); sum += Math.hypot(b.x - a.x, b.y - a.y); a = b; }
      worst = Math.max(worst, Math.abs(sum - table.length));
      const half = table.tAt(table.length / 2), M2 = 5000;
      let h = 0; a = pts[0];
      for (let k = 1; k <= M2; k++) { const b = geo.bezier(pts, half * k / M2); h += Math.hypot(b.x - a.x, b.y - a.y); a = b; }
      spacing = Math.max(spacing, Math.abs(h - table.length / 2));
    }
    ok('arc length of 40 random curves matches brute force within 0.01 in', worst < 0.01, 'worst ' + worst.toExponential(1));
    ok('halfway by length is really halfway within 0.01 in', spacing < 0.01, 'worst ' + spacing.toExponential(1));
  });

  test('limits', () => {
    let over = 0, ticks = 0, calm = 0, sampleLoad = 0, load = 0, acc = 0, turn = 0, ends = 0, order = true, finite = true, simLoad = 0, simAcc = 0, simTurn = 0;
    for (const p of plans) {
      const r = M.build(p), R = p.robot;
      for (const b of r.blocks) if (b.kind === 'path') {
        const a = b.samples;
        ends = Math.max(ends, a[0].v, a[a.length - 1].v);
        a.forEach((q, i) => {
          if (!isFinite(q.v) || !isFinite(q.t)) finite = false;
          const d = q.phi - q.th;
          load = Math.max(load, M.wheelLoad(R, q.v * Math.cos(d), q.v * Math.sin(d), q.v * q.dth) / (R.cruise / 100));
          if (!i) return;
          const o = a[i - 1], ds = q.s - o.s;
          if (q.t < o.t) order = false;
          if (ds <= 0) return;
          const at = (q.v ** 2 - o.v ** 2) / 2 / ds;
          acc = Math.max(acc, Math.hypot(at, q.k * q.v ** 2) / R.accel, Math.hypot(at, o.k * o.v ** 2) / R.accel);
          turn = Math.max(turn, Math.abs(at) * Math.abs(q.dth) / (R.turnAccel * DEG));
        });
      }
      const sudden = r.notes.some(n => n.text.includes('sudden')), sim = M.simulate(p, r).log;
      if (!sudden) calm++;
      sim.forEach((e, i) => {
        const c = Math.cos(e.th), s = Math.sin(e.th);
        if (!isFinite(e.x + e.y + e.th)) finite = false;
        const now = M.wheelLoad(R, e.vx * c + e.vy * s, e.vy * c - e.vx * s, e.w);
        if (!sudden) { simLoad = Math.max(simLoad, now); ticks++; if (now > 1.02) over++; }
        if (p === plans[plans.length - 1]) sampleLoad = Math.max(sampleLoad, now);
        if (i) { const o = sim[i - 1]; simAcc = Math.max(simAcc, Math.hypot(e.vx - o.vx, e.vy - o.vy) / M.DT / R.accel); simTurn = Math.max(simTurn, Math.abs(e.w - o.w) / M.DT / (R.turnAccel * DEG)); }
      });
    }
    const pc = v => 'peak ' + (100 * v).toFixed(2) + '%';
    ok('151 plans: every speed and time is a finite number, times never go back', finite && order);
    ok('planned speed never exceeds the wheel limit', load <= 1 + 1e-9, pc(load));
    ok('planned acceleration (with cornering) never exceeds the limit', acc <= 1, pc(acc));
    ok('planned turning acceleration from speeding up never exceeds the limit', turn <= 1, pc(turn));
    ok('every path starts and ends stopped', ends === 0);
    ok('simulated acceleration never exceeds the limit', simAcc <= 1 + 1e-6 && simTurn <= 1 + 1e-6, pc(Math.max(simAcc, simTurn)));
    ok('simulated robot stays within its wheel limit on the sample', sampleLoad <= 1.02, pc(sampleLoad));
    ok('on random plans without sudden heading changes it is over the wheel limit less than 2% of the time', over / ticks < 0.02, `${calm} plans, ${(100 * over / ticks).toFixed(2)}% of the time, ${pc(simLoad)}`);
  });

  test('timing', () => {
    // 60 in straight ahead: a trapezoid with a known duration.
    const p = P.blank(); p.start = { x: 40, y: 20, h: 90 }; p.robot.cruise = 100; p.robot.vForward = 50; p.robot.accel = 50;
    p.steps = [{ id: 's1', type: 'drive', x: 40, y: 80, ctrl: [], mode: 'constant', h: 90, stop: true }];
    const a = 50 * 0.97, exact = 60 / 50 + 50 / a, fwd = M.build(p).planned;
    ok('time for a straight line matches the trapezoid formula', Math.abs(fwd - exact) < 0.03, `${fwd.toFixed(3)} s, exact ${exact.toFixed(3)} s`);
    p.robot.vStrafe = 25; p.start.h = p.steps[0].h = 0;
    const side = 60 / 25 + 25 / a;
    ok('the same line sideways takes the time its slower speed predicts', Math.abs(M.build(p).planned - side) < 0.03, `exact ${side.toFixed(3)} s`);
  });

  test('follower', () => {
    const p = P.sample(), clean = M.run(p);
    ok('sample has no warnings and fits in 30 s', clean.warnings.length === 0 && clean.sim.time < 30, `${clean.sim.time.toFixed(1)} s, ` + JSON.stringify(clean.warnings));
    ok('sample tracks within 3 in', clean.sim.maxErr < 3, 'max ' + clean.sim.maxErr.toFixed(2) + ' in');
    const join = clean.route.blocks.find(b => b.kind === 'path' && b.first !== b.last);
    ok('drive-through join keeps moving', join && Math.min(...join.samples.slice(5, -5).map(q => q.v)) > 5);
    p.follower.push = 15;
    const rough = M.run(p);
    ok('disturbance makes tracking worse, and repeats for one seed', rough.sim.maxErr > clean.sim.maxErr && rough.sim.maxErr === M.run(p).sim.maxErr, 'max ' + rough.sim.maxErr.toFixed(2) + ' in');
    const worst = Math.max(...[1, 2, 3, 4, 5, 6, 7, 8].map(n => { p.follower.seed = n; return M.run(p).sim.maxErr; }));
    ok('even the strongest pushes keep the robot within 15 in', worst < 15, 'worst of 8 patterns ' + worst.toFixed(2) + ' in');
    p.follower.seed = 1;
    p.follower.push = 0; p.follower.kP = 0;
    ok('no position gain tracks worse', M.run(p).sim.rmsErr > clean.sim.rmsErr);
  });

  test('warnings', () => {
    const has = (p, word) => M.run(p).warnings.some(w => w.text.includes(word));
    let p = P.sample(); p.steps[1].x = 4;
    ok('warns when the robot leaves the field', has(p, 'leaves the field'));
    p = P.sample(); p.obstacles.push({ id: 'o9', x: 30, y: 62, w: 6, h: 6 });
    ok('warns when the robot hits an obstacle', has(p, 'hits an obstacle'));
    p = P.sample(); p.steps[0].ms = 20000;
    ok('warns when over 30 s', has(p, 'over the 30 s'));
    const sq = geo.robotCorners(50, 50, 45 * DEG, 10, 10);
    ok('a turned robot reaches further, but not into its bounding-box corners',
      geo.hitsRect(sq, { x: 56, y: 49, w: 5, h: 2 }) && !geo.hitsRect(sq, { x: 55, y: 55, w: 5, h: 5 }));
    let smooth = 0, tried = 0;
    for (const q of plans) q.steps.forEach((s, i) => {
      const c = JSON.parse(JSON.stringify(q));
      if (!M.smoothJoin(c, i)) return;
      tried++;
      const a = M.build(c).drives, d = Math.abs(geo.wrap(geo.direction(a[i].pts, 1) - geo.direction(a[i + 1].pts, 0)));
      if (d < 0.5 * DEG) smooth++;
    });
    ok('smooth join lines up the two directions', tried > 20 && smooth === tried, `${smooth} of ${tried}`);
  });

  test('mirror', () => {
    for (const how of ['rotate', 'reflect']) {
      ok(`${how} twice returns the original plan`, plans.every(p => JSON.stringify(M && P.mirror(P.mirror(p, how), how)) === JSON.stringify(p)));
      let worst = 0;
      for (const p of plans) worst = Math.max(worst, Math.abs(M.build(p).planned - M.build(P.mirror(p, how)).planned));
      ok(`${how} keeps the planned time`, worst < 0.02, 'worst ' + worst.toExponential(1) + ' s');
    }
    const s = P.mirror(P.sample(), 'rotate');
    ok('blue mode moves the start (57.8, 8.85, 90) to (83.7, 132.65, -90)', s.start.x === 83.7 && s.start.y === 132.65 && s.start.h === -90 && s.alliance === 'blue');
  });

  test('biobuzz', () => {
    const E = L => StrafeLab.biobuzz.elements(L), e = E(141.5), n = k => e.balls.filter(b => b.kind === k).length;
    ok('40 pollen: 16 in flowers, 8 in gardens, 16 preloaded', e.flowers.reduce((a, f) => a + f.pollen, 0) === 16 && n('pollen') === 8 && n('preload') === 16);
    ok('4 flowers, 4 hive cells (2 up), 6 nectar in the hives', e.flowers.length === 4 && e.cells.length === 4 && e.cells.filter(c => c.up).length === 2 && n('nectar') === 6);
    const near = (a, b) => Math.abs(a - b) < 1e-9;
    ok('the field is the same turned 180 degrees', ['solids', 'zones', 'cells'].every(k => e[k].filter(o => o.side === 'red').every(o => e[k].some(q => q.side === 'blue' && near(q.x, 141.5 - o.x - o.w) && near(q.y, 141.5 - o.y - o.h)))));
    const rails = e.solids.filter(o => o.kind === 'rail').sort((a, b) => a.x - b.x);
    ok('hive frame is 49.46 by 38.95 in', near(rails[1].x + rails[1].w - rails[0].x, 49.46) && near(rails[0].h, 38.95));
    const go = (start, steps, side) => { const p = P.blank(); p.start = start; p.steps = steps.map((s, i) => Object.assign({ id: 's' + i, type: 'drive', ctrl: [], mode: 'constant', h: 90, stop: true }, s)); if (side) p.alliance = side; return M.run(p); };
    const says = (r, t) => r.warnings.some(w => w.text.includes(t));
    ok('driving under a hive is allowed', !says(go({ x: 58.5, y: 8.85, h: 90 }, [{ x: 58.5, y: 110 }]), 'hits'));
    ok('driving into the frame rail is caught', says(go({ x: 45, y: 8.85, h: 90 }, [{ x: 45, y: 110 }]), 'hits the HIVE frame'));
    ok('driving into a flower is caught', says(go({ x: 20, y: 8.85, h: 90 }, [{ x: 12, y: 47 }]), 'hits a FLOWER'));
    ok('crossing the middle is flagged for red, and the same place is fine for blue', says(go({ x: 57, y: 8.85, h: 90 }, [{ x: 90, y: 20 }]), 'blue half') && !says(go({ x: 100, y: 132.6, h: -90 }, [{ x: 90, y: 20, h: -90 }], 'blue'), 'half'));
    ok('illegal starts are flagged', says(go({ x: 40, y: 30, h: 90 }, []), 'touch the field wall') && says(go({ x: 8.85, y: 106, h: 90 }, []), 'loading zone') && says(go({ x: 70, y: 8.85, h: 90 }, []), 'fully on the red half'));
    const red = M.run(P.sample()), blue = M.run(P.mirror(P.sample()));
    ok('sample is clean, leaves and parks on both alliances', [red, blue].every(r => r.warnings.length === 0 && r.season.leave && r.season.park), JSON.stringify([red.warnings, blue.warnings]));
    ok('both alliances take the same time', Math.abs(red.sim.time - blue.sim.time) < 0.05);
    const plain = Object.assign(P.blank(), { season: 'none', start: { x: 40, y: 30, h: 90 } });
    ok('a plain field has no season rules', M.run(plain).season === null && M.run(plain).warnings.length === 0);
  });

  test('files', () => {
    ok('save then load gives the same plan', plans.every(p => JSON.stringify(P.clean(JSON.parse(JSON.stringify(p)))) === JSON.stringify(p)));
    let threw = 0;
    for (const bad of [null, 5, {}, { start: 1 }, { start: {}, steps: [], version: 9 }]) try { P.clean(bad); } catch (e) { threw++; }
    const old = P.clean({ version: 1, field: 144, start: { x: 56, y: 10, h: 90 }, steps: [], obstacles: [{ id: 'o1', x: 50, y: 58, w: 44, h: 28 }, { id: 'o2', x: 5, y: 5, w: 9, h: 9 }] });
    ok('older plans open on the BIOBUZZ field, without the stand-in box', old.season === 'biobuzz' && old.field === 144 && old.obstacles.length === 1 && old.obstacles[0].x === 5);
    ok('files that are not plans are refused', threw === 5);
    const odd = P.clean({ start: { x: 'a', y: 1e99, h: null }, steps: [null, { type: 'drive', x: NaN, ctrl: 'no' }, { type: 'boom' }, { type: 'wait', ms: -5 }], obstacles: [null, {}], robot: { accel: -1 } });
    ok('damaged values are repaired', odd.steps.length === 2 && odd.obstacles.length === 1 && odd.robot.accel === 5 && isFinite(M.run(odd).sim.time));
    const h = new P.History({ a: 1 }); h.push({ a: 2 }); h.push({ a: 3 });
    ok('undo, redo and branching', h.undo().a === 2 && h.undo().a === 1 && !h.canUndo && h.redo().a === 2 && h.push({ a: 9 }) && !h.canRedo && h.undo().a === 2);
  });

  // Read the Java back and rebuild the geometry from it.
  function readJava(java) {
    const pose = {}, drives = [];
    for (const m of java.matchAll(/Pose (\w+) = poses\.of\((\S+), (\S+), (\S+)\);/g)) pose[m[1]] = { x: +m[2], y: +m[3], h: +m[4] };
    for (const m of java.matchAll(/(line|curve)\(([^()]+)\)\.(\w+)\(([^()]*)\)/g)) drives.push({ shape: m[1], pts: m[2].split(', ').map(n => pose[n]), mode: m[3], args: m[4] && m[3] !== 'heading' ? m[4].split(', ').map(n => pose[n]) : [] });
    return { pose, drives };
  }
  test('export', () => {
    let worst = 0, count = true, heads = 0, order = true;
    for (const p of plans) {
      const java = X.toJava(p), r = readJava(java), route = M.build(p), want = p.steps.map((s, i) => [s, i]).filter(([s]) => s.type === 'drive');
      if (r.drives.length !== want.length) { count = false; continue; }
      want.forEach(([s, i], k) => {
        const d = r.drives[k], info = route.drives[i];
        if (d.pts.length !== info.pts.length || d.mode !== { tangent: 'tangent', reverse: s.ctrl.length ? 'heading' : 'reverseTangent', constant: 'constant', linear: 'linear' }[s.mode]) count = false;
        d.pts.forEach((q, j) => { worst = Math.max(worst, Math.abs(q.x - info.pts[j].x), Math.abs(q.y - info.pts[j].y)); });
        const a = d.args, off = (x, y) => Math.abs(geo.wrapDeg(x - y));
        if (s.mode === 'constant') heads = Math.max(heads, off(a[0].h, s.h));
        if (s.mode === 'linear') heads = Math.max(heads, off(a[1].h, s.h), off(a[0].h, info.startHeading / DEG));
      });
      const waits = [...java.matchAll(/waitMs\((\d+)\)/g)].map(m => +m[1]);
      if (JSON.stringify(waits) !== JSON.stringify(p.steps.filter(s => s.type !== 'drive' && s.ms > 0).map(s => s.ms))) order = false;
    }
    ok('Java has every drive, with the right shape and heading mode', count);
    ok('Java points match the plan within 0.001 in', worst <= 0.001, 'worst ' + worst);
    ok('Java headings match the plan within 0.001 deg', heads <= 0.00101, 'worst ' + heads.toExponential(1));
    ok('Java waits match the plan, in order', order);
    ok('odd names stay valid Java', X.className({ name: '2 fast "auto" \u00e9', alliance: 'blue' }) === 'Auto2FastAutoEBlue' && !X.toJava(Object.assign(P.sample(), { name: 'x"\\u000a*/' })).includes('\\'));
    ok('a bad factory name is replaced', X.toJava(P.sample(), { factory: 'x(); evil' }).includes('Constants.createfollower(hardwareMap)'));
  });

  // For dev/java_check.py: Java files, and the poses the planner expects along each single-drive path.
  const forJava = only && only !== 'export' ? [] : plans.slice(0, 24).concat([P.sample(), P.blank()]).map((p, n) => {
    p = Object.assign({}, p, { name: n === 24 ? p.name : 'Case ' + n });
    const route = M.build(p), expect = [];
    let k = 0;
    p.steps.forEach((s, i) => {
      if (s.type !== 'drive') return;
      k++;
      const joined = q => q && q.type === 'drive' && !q.stop;
      if (joined(p.steps[i - 1]) || (joined(s) && (p.steps[i + 1] || {}).type === 'drive')) return;
      const all = route.drives[i].samples, N = all.length - 1;
      expect.push({ method: 'drive' + k, length: route.drives[i].length, at: [0, 0.25, 0.5, 0.75, 1].map(u => { const q = all[Math.round(u * N)]; return [Math.round(u * N) / N, q.x, q.y, geo.wrap(q.th)]; }) });
    });
    return { cls: X.className(p), java: X.toJava(p), expect };
  });
  document.getElementById('java').textContent = JSON.stringify(forJava);
  out.push('', failed ? failed + ' FAILED' : 'ALL TESTS PASSED');
  document.getElementById('out').textContent = out.join('\n');
})();
