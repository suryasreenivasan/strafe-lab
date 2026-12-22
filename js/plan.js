/* The plan (what gets saved as JSON): sample, checking loaded files, mirroring, undo history.
   Units: inches, degrees, milliseconds. Pedro coordinates: origin bottom-left, 0 deg = +x, counterclockwise. */
(function (root) {
  'use strict';
  const L = root.StrafeLab = root.StrafeLab || {};
  const { wrapDeg } = L.geo;
  const round = v => { const r = Math.round(v * 1000) / 1000; return r === 0 ? 0 : r; };

  // [min, max, default]. Speeds are the tuned values in the team's public Constants.java.
  const LIMITS = {
    robot: {
      length: [6, 24, 17.7], width: [6, 24, 17.7], vForward: [5, 120, 59.6], vStrafe: [5, 120, 47.7],
      accel: [5, 200, 55], turnRate: [30, 720, 260], turnAccel: [60, 3000, 900], cruise: [20, 100, 85],
    },
    follower: { kP: [0, 25, 6], kD: [0, 3, 0.2], kPh: [0, 25, 8], kDh: [0, 3, 0.1], push: [0, 15, 0], seed: [1, 9999, 1] },
  };
  const MODES = ['tangent', 'reverse', 'constant', 'linear'];
  const MAX_STEPS = 60, MAX_CTRL = 4, MAX_OBSTACLES = 30;

  function defaults(group) {
    const o = {};
    for (const k in LIMITS[group]) o[k] = LIMITS[group][k][2];
    return o;
  }
  /** Empty plan. `season` is 'biobuzz' (field elements and AUTO rules) or 'none' (a plain field). */
  function blank() {
    return { version: 1, name: 'My Auto', alliance: 'red', season: 'biobuzz', field: 141.5, robot: defaults('robot'), follower: defaults('follower'),
      start: { x: 57.8, y: 8.85, h: 90 }, steps: [], obstacles: [] };
  }
  /** Red, starting in front of the HIVE: shoot the preload, empty both red FLOWERS, park. */
  function sample() {
    const p = blank();
    p.name = 'Two Flower Sample';
    p.steps = [
      { id: 's1', type: 'action', name: 'Shoot preload', ms: 2500 },
      { id: 's2', type: 'drive', x: 15.5, y: 47.2, ctrl: [{ x: 50, y: 30 }, { x: 36, y: 47.2 }], mode: 'linear', h: 180, stop: true },
      { id: 's3', type: 'action', name: 'Intake flower', ms: 1500 },
      { id: 's4', type: 'drive', x: 57.8, y: 10, ctrl: [{ x: 34, y: 46 }, { x: 48, y: 26 }], mode: 'linear', h: 90, stop: true },
      { id: 's5', type: 'action', name: 'Shoot', ms: 2500 },
      { id: 's6', type: 'drive', x: 32, y: 60, ctrl: [{ x: 52, y: 24 }, { x: 32, y: 34 }], mode: 'constant', h: 90, stop: false },
      { id: 's7', type: 'drive', x: 47.2, y: 126, ctrl: [{ x: 32, y: 112 }, { x: 47.2, y: 114 }], mode: 'constant', h: 90, stop: true },
      { id: 's8', type: 'action', name: 'Intake flower', ms: 1500 },
      { id: 's9', type: 'drive', x: 60, y: 124, ctrl: [], mode: 'constant', h: 90, stop: true },
      { id: 's10', type: 'action', name: 'Shoot', ms: 2500 },
      { id: 's11', type: 'drive', x: 14, y: 106, ctrl: [{ x: 42, y: 106 }], mode: 'constant', h: 90, stop: true },
    ];
    return p;
  }

  const num = (v, lo, hi, d) => (typeof v === 'number' && isFinite(v) ? Math.min(hi, Math.max(lo, v)) : d);
  const text = (v, d) => (typeof v === 'string' && v.trim() ? v.replace(/\s+/g, ' ').trim().slice(0, 40) : d);

  /** Turn anything parsed from JSON into a safe, complete plan. Throws if it isn't a plan at all. */
  function clean(raw) {
    upgrade(raw);
    if (!raw || typeof raw !== 'object' || !raw.start || !Array.isArray(raw.steps)) throw new Error('This file is not a Strafe Lab plan.');
    if (raw.version !== undefined && raw.version !== 1) throw new Error('This plan was saved by a newer version of Strafe Lab.');
    const p = blank();
    p.name = text(raw.name, p.name);
    p.alliance = raw.alliance === 'blue' ? 'blue' : 'red';
    p.season = raw.season === 'none' ? 'none' : 'biobuzz';
    p.field = num(raw.field, 100, 160, raw.season === undefined ? 144 : p.field);
    for (const g of ['robot', 'follower']) {
      for (const k in LIMITS[g]) p[g][k] = num(raw[g] && raw[g][k], LIMITS[g][k][0], LIMITS[g][k][1], LIMITS[g][k][2]);
    }
    p.follower.seed = Math.round(p.follower.seed);
    const pt = (o, d) => ({ x: round(num(o && o.x, 0, p.field, d.x)), y: round(num(o && o.y, 0, p.field, d.y)) });
    const mid = { x: p.field / 2, y: p.field / 2 };
    p.start = Object.assign(pt(raw.start, p.start), { h: round(wrapDeg(num(raw.start.h, -1e6, 1e6, 90))) });
    let n = 0;
    p.steps = raw.steps.slice(0, MAX_STEPS).filter(s => s && ['drive', 'wait', 'action'].includes(s.type)).map(s => {
      const id = 's' + (++n);
      if (s.type === 'wait') return { id, type: 'wait', ms: Math.round(num(s.ms, 0, 30000, 500)) };
      if (s.type === 'action') return { id, type: 'action', name: text(s.name, 'Action'), ms: Math.round(num(s.ms, 0, 30000, 500)) };
      return Object.assign({ id, type: 'drive' }, pt(s, mid), {
        ctrl: (Array.isArray(s.ctrl) ? s.ctrl : []).slice(0, MAX_CTRL).map(c => pt(c, mid)),
        mode: MODES.includes(s.mode) ? s.mode : 'tangent', h: round(wrapDeg(num(s.h, -1e6, 1e6, 0))), stop: s.stop !== false,
      });
    });
    p.obstacles = (Array.isArray(raw.obstacles) ? raw.obstacles : []).slice(0, MAX_OBSTACLES).filter(o => o && typeof o === 'object').map((o, i) =>
      Object.assign({ id: 'o' + (i + 1) }, pt(o, mid), { w: round(num(o.w, 1, p.field, 12)), h: round(num(o.h, 1, p.field, 12)) }));
    return p;
  }

  /** Plans saved before BIOBUZZ support had a box standing in for the centre structure. The real HIVE replaces it. */
  function upgrade(raw) {
    if (raw && raw.season === undefined && Array.isArray(raw.obstacles)) {
      raw.obstacles = raw.obstacles.filter(o => !(o && o.x === 50 && o.y === 58 && o.w === 44 && o.h === 28));
    }
    return raw;
  }

  /** The same routine for the other alliance.
      'rotate' turns the field 180 deg about its centre, which is how BIOBUZZ is laid out; 'reflect' flips it left to right. Doing either twice undoes it. */
  function mirror(plan, how) {
    const p = JSON.parse(JSON.stringify(plan)), S = p.field, rot = how !== 'reflect';
    const move = o => { o.x = round(S - o.x); if (rot) o.y = round(S - o.y); };
    const turn = o => { o.h = round(wrapDeg(rot ? o.h + 180 : 180 - o.h)); };
    move(p.start); turn(p.start);
    for (const s of p.steps) if (s.type === 'drive') { move(s); s.ctrl.forEach(move); turn(s); }
    for (const o of p.obstacles) { o.x = round(S - o.x - o.w); if (rot) o.y = round(S - o.y - o.h); }
    p.alliance = p.alliance === 'red' ? 'blue' : 'red';
    return p;
  }

  /** Undo and redo over JSON snapshots. */
  class History {
    constructor(plan) { this.stack = [JSON.stringify(plan)]; this.at = 0; }
    push(plan) {
      const s = JSON.stringify(plan);
      if (s === this.stack[this.at]) return false;
      this.stack.length = this.at + 1;
      this.stack.push(s);
      if (this.stack.length > 200) this.stack.shift();
      this.at = this.stack.length - 1;
      return true;
    }
    get canUndo() { return this.at > 0; }
    get canRedo() { return this.at < this.stack.length - 1; }
    undo() { if (this.canUndo) this.at--; return JSON.parse(this.stack[this.at]); }
    redo() { if (this.canRedo) this.at++; return JSON.parse(this.stack[this.at]); }
  }

  L.plan = { LIMITS, MODES, MAX_STEPS, MAX_CTRL, MAX_OBSTACLES, upgrade, blank, sample, clean, mirror, History, round, defaults };
})(globalThis);
