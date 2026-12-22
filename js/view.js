/* Draws the field, plan and robot on a canvas. Reads state, never changes it. */
(function (root) {
  'use strict';
  const L = root.StrafeLab, { DEG, robotCorners } = L.geo;

  class View {
    constructor(canvas) { this.c = canvas; this.g = canvas.getContext('2d'); this.size = 144; this.colors = {}; this.readColors(); }
    readColors() {
      const s = getComputedStyle(document.documentElement);
      for (const k of ['bg', 'ink', 'soft', 'mat', 'mat2', 'seam', 'plan', 'real', 'robot', 'red', 'blue', 'block', 'bad', 'pick']) this.colors[k] = s.getPropertyValue('--' + k).trim();
    }
    resize() {
      const w = Math.max(1, this.c.clientWidth), h = Math.max(1, this.c.clientHeight), d = root.devicePixelRatio || 1;
      if (this.c.width !== Math.round(w * d) || this.c.height !== Math.round(h * d)) { this.c.width = Math.round(w * d); this.c.height = Math.round(h * d); }
      this.d = d; this.w = w; this.pad = w < 480 ? 18 : 24; this.k = (Math.min(w, h) - this.pad - 6) / this.size;
    }
    sx(x) { return this.pad + x * this.k; }
    sy(y) { return 6 + (this.size - y) * this.k; }
    toField(px, py) { return { x: (px - this.pad) / this.k, y: this.size - (py - 6) / this.k }; }

    poly(pts, close) {
      const g = this.g; g.beginPath();
      pts.forEach((p, i) => (i ? g.lineTo(this.sx(p.x), this.sy(p.y)) : g.moveTo(this.sx(p.x), this.sy(p.y))));
      if (close) g.closePath();
    }
    /** Handle that sets a heading: a short arm from the point. */
    armEnd(p, h) { const r = 34 / this.k; return { x: p.x + r * Math.cos(h * DEG), y: p.y + r * Math.sin(h * DEG) }; }

    draw(st) {
      this.size = st.plan.field; this.resize();
      const g = this.g, C = this.colors, S = this.size, k = this.k, side = C[st.plan.alliance];
      g.setTransform(this.d, 0, 0, this.d, 0, 0);
      g.clearRect(0, 0, this.w, this.c.clientHeight);
      g.lineJoin = g.lineCap = 'round';
      // Six by six floor tiles with a ruler along two sides.
      const tile = S / 6;
      for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
        g.fillStyle = (i + j) % 2 ? C.mat : C.mat2;
        g.fillRect(this.sx(i * tile), this.sy((j + 1) * tile), tile * k + .5, tile * k + .5);
      }
      g.strokeStyle = C.seam; g.lineWidth = 1; g.beginPath();
      for (let i = 1; i < 6; i++) { g.moveTo(this.sx(i * tile), this.sy(0)); g.lineTo(this.sx(i * tile), this.sy(S)); g.moveTo(this.sx(0), this.sy(i * tile)); g.lineTo(this.sx(S), this.sy(i * tile)); }
      g.stroke();
      g.strokeStyle = C.soft; g.lineWidth = 2; g.strokeRect(this.sx(0), this.sy(S), S * k, S * k);
      g.fillStyle = C.soft; g.font = '11px ui-monospace, Consolas, monospace';
      for (let v = 0; v <= S; v += 24) {
        g.textAlign = v === 0 ? 'left' : v > S - 6 ? 'right' : 'center'; g.textBaseline = 'top'; g.fillText(v, this.sx(v), this.sy(0) + 5);
        g.textAlign = 'right'; g.textBaseline = v > S - 6 ? 'top' : v === 0 ? 'bottom' : 'middle'; g.fillText(v, this.pad - 4, this.sy(v));
      }
      g.save(); g.beginPath(); g.rect(this.sx(0) - 14, 0, S * k + 20, S * k + 18); g.clip();

      for (const o of st.plan.obstacles) this.obstacle(o, st.sel && st.sel.id === o.id);
      if (st.draft) this.obstacle(st.draft, true);

      const { route, sim } = st.result;
      // Where the robot stops, faintly.
      g.lineWidth = 1;
      const R = st.plan.robot;
      for (const b of route.blocks) if (b.kind === 'path') { const p = b.samples[b.samples.length - 1]; this.poly(robotCorners(p.x, p.y, p.th, R.length, R.width), true); g.strokeStyle = C.seam; g.stroke(); }
      // Simulated track up to now is solid, the rest is thin.
      const cut = Math.max(1, Math.min(sim.log.length, Math.round(st.time / L.motion.DT) + 1));
      g.strokeStyle = C.real; g.globalAlpha = .4; g.lineWidth = 1.5; this.poly(sim.log.filter((e, i) => i % 3 === 0 || i === sim.log.length - 1)); g.stroke(); g.globalAlpha = 1;
      if (cut > 2) { g.lineWidth = 3.5; this.poly(sim.log.slice(0, cut).filter((e, i) => i % 2 === 0 || i === cut - 1)); g.stroke(); }
      for (const i in route.drives) {
        const on = st.sel && st.plan.steps[i] && st.sel.id === st.plan.steps[i].id;
        g.setLineDash([6, 5]); g.strokeStyle = on ? C.pick : C.plan; g.lineWidth = on ? 3 : 1.8;
        this.poly(route.drives[i].samples); g.stroke(); g.setLineDash([]);
      }
      this.robot(sim.log[cut - 1], R, side);
      this.handles(st, side);
      g.restore();
    }

    obstacle(o, on) {
      const g = this.g, C = this.colors, x = this.sx(o.x), y = this.sy(o.y + o.h), w = o.w * this.k, h = o.h * this.k;
      g.save(); g.beginPath(); g.rect(x, y, w, h);
      g.fillStyle = C.block; g.globalAlpha = .3; g.fill(); g.globalAlpha = .7; g.clip();
      g.strokeStyle = C.block; g.lineWidth = 1; g.beginPath();
      for (let i = -h; i < w; i += 9) { g.moveTo(x + i, y + h); g.lineTo(x + i + h, y); }
      g.stroke(); g.restore();
      g.strokeStyle = on ? C.pick : C.block; g.lineWidth = on ? 2.5 : 1.5; g.strokeRect(x, y, w, h);
      if (on) this.dot(o.x + o.w, o.y, 6, C.pick, true);
    }
    robot(e, R, side) {
      const g = this.g, C = this.colors, k = this.k;
      g.save(); g.translate(this.sx(e.x), this.sy(e.y)); g.rotate(-e.th);
      const l = R.length * k, w = R.width * k, wl = l * .26, ww = w * .13;
      g.fillStyle = C.robot; g.globalAlpha = .85; g.beginPath(); g.roundRect(-l / 2, -w / 2, l, w, 3); g.fill(); g.globalAlpha = 1;
      g.strokeStyle = side; g.lineWidth = 2.5; g.stroke();
      g.fillStyle = C.soft;
      for (const a of [-1, 1]) for (const b of [-1, 1]) g.fillRect(a * (l / 2 - wl / 2 - 2) - wl / 2, b * (w / 2 - ww / 2 - 2) - ww / 2, wl, ww);
      g.fillStyle = side; g.beginPath(); g.moveTo(l * .36, 0); g.lineTo(l * .1, -w * .16); g.lineTo(l * .1, w * .16); g.fill();
      g.restore();
    }
    dot(x, y, r, color, square) {
      const g = this.g; g.beginPath();
      if (square) g.rect(this.sx(x) - r, this.sy(y) - r, 2 * r, 2 * r); else g.arc(this.sx(x), this.sy(y), r, 0, 7);
      g.fillStyle = color; g.fill(); g.strokeStyle = this.colors.robot; g.lineWidth = 1.5; g.stroke();
    }
    handles(st, side) {
      const g = this.g, C = this.colors, sel = st.sel;
      let n = 0;
      st.plan.steps.forEach((s, i) => {
        n++;
        if (s.type !== 'drive') return;
        const on = sel && sel.id === s.id, from = st.result.route.drives[i].pts[0];
        if (on && s.ctrl.length) {
          g.strokeStyle = C.pick; g.lineWidth = 1; this.poly([from, ...s.ctrl, s]); g.stroke();
          s.ctrl.forEach((c, j) => this.dot(c.x, c.y, sel.ctrl === j ? 8 : 6, C.pick, true));
        }
        this.dot(s.x, s.y, on && sel.ctrl == null ? 10 : 8, on ? C.pick : C.plan);
        g.fillStyle = C.robot; g.font = '600 10px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(n, this.sx(s.x), this.sy(s.y) + .5);
      });
      const p = st.plan.start;
      this.dot(p.x, p.y, 8, sel && sel.id === 'start' ? C.pick : side);
      g.fillStyle = C.robot; g.font = '600 10px system-ui'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('S', this.sx(p.x), this.sy(p.y) + .5);
      const h = L.app.headingTarget(sel);
      if (h) { const a = this.armEnd(h, h.h); g.strokeStyle = C.pick; g.lineWidth = 2; this.poly([h, a]); g.stroke(); this.dot(a.x, a.y, 7, C.robot); g.strokeStyle = C.pick; g.lineWidth = 2.5; g.stroke(); }
    }
  }
  L.View = View;
})(globalThis);
