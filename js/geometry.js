/* Curves, angles and rectangles. No drawing and no page access in this file. */
(function (root) {
  'use strict';
  const L = root.StrafeLab = root.StrafeLab || {};
  const DEG = Math.PI / 180;

  /** Wrap an angle in radians to (-PI, PI]. */
  function wrap(a) {
    a = a % (2 * Math.PI);
    if (a > Math.PI) a -= 2 * Math.PI;
    if (a <= -Math.PI) a += 2 * Math.PI;
    return a;
  }
  /** Turn from a to b exactly as Pedro computes it. A half turn is a tie, and Pedro breaks it clockwise. */
  function shortTurn(a, b) {
    const full = 2 * Math.PI, norm = v => { v %= full; return v < 0 ? v + full : v; };
    const d = norm(norm(b) - norm(a));
    return d >= Math.PI ? d - full : d;
  }
  function wrapDeg(d) {
    d = d % 360;
    if (d > 180) d -= 360;
    if (d <= -180) d += 360;
    return d === 0 ? 0 : d; // no negative zero
  }

  /** Point on a Bezier curve of any degree (de Casteljau, in place on a scratch copy). */
  const X = new Float64Array(16), Y = new Float64Array(16);
  function bezier(pts, t) {
    const n = pts.length;
    for (let i = 0; i < n; i++) { X[i] = pts[i].x; Y[i] = pts[i].y; }
    for (let m = n - 1; m > 0; m--) for (let i = 0; i < m; i++) { X[i] += (X[i + 1] - X[i]) * t; Y[i] += (Y[i + 1] - Y[i]) * t; }
    return { x: X[0], y: Y[0] };
  }
  /** Control points of the derivative curve. */
  function hodograph(pts) {
    const n = pts.length - 1, d = [];
    for (let i = 0; i < n; i++) d.push({ x: n * (pts[i + 1].x - pts[i].x), y: n * (pts[i + 1].y - pts[i].y) });
    return d;
  }
  const derivative = (pts, t) => bezier(hodograph(pts), t);
  /** Direction of travel in radians. Looks slightly inside the curve where the derivative vanishes. */
  function direction(pts, t) {
    let d = derivative(pts, t);
    if (Math.hypot(d.x, d.y) < 1e-6) d = derivative(pts, t < 0.5 ? t + 1e-3 : t - 1e-3);
    return Math.atan2(d.y, d.x);
  }

  // 5-point Gauss-Legendre nodes and weights on [-1, 1].
  const GX = [0, 0.5384693101056831, -0.5384693101056831, 0.9061798459386640, -0.9061798459386640];
  const GW = [0.5688888888888889, 0.4786286704993665, 0.4786286704993665, 0.2369268850561891, 0.2369268850561891];
  function lengthBetween(hodo, a, b) {
    let sum = 0;
    for (let k = 0; k < 5; k++) {
      const d = bezier(hodo, (a + b) / 2 + (b - a) / 2 * GX[k]);
      sum += GW[k] * Math.hypot(d.x, d.y);
    }
    return sum * (b - a) / 2;
  }
  /** Table of arc length against t, plus a function that finds t for a given length. */
  function arcTable(pts, n) {
    n = n || 64;
    const s = [0], hodo = hodograph(pts);
    for (let i = 0; i < n; i++) s.push(s[i] + lengthBetween(hodo, i / n, (i + 1) / n));
    const length = s[n];
    function tAt(want) {
      if (want <= 0) return 0;
      if (want >= length) return 1;
      let lo = 0, hi = n;
      while (hi - lo > 1) { const m = (lo + hi) >> 1; if (s[m] <= want) lo = m; else hi = m; }
      let t = (lo + (want - s[lo]) / (s[hi] - s[lo] || 1)) / n;
      for (let k = 0; k < 3; k++) { // Newton steps, usually one or two
        const d = bezier(hodo, t), speed = Math.hypot(d.x, d.y);
        if (speed < 1e-6) break;
        const miss = s[lo] + lengthBetween(hodo, lo / n, t) - want;
        t = Math.min(hi / n, Math.max(lo / n, t - miss / speed));
        if (Math.abs(miss) < 1e-7) break;
      }
      return t;
    }
    return { length, tAt };
  }

  /** Corners of a robot `length` long (along its heading) and `width` wide. */
  function robotCorners(x, y, h, length, width) {
    const c = Math.cos(h), s = Math.sin(h), a = length / 2, b = width / 2;
    return [[a, b], [a, -b], [-a, -b], [-a, b]].map(([f, l]) => ({ x: x + f * c - l * s, y: y + f * s + l * c }));
  }
  function outsideField(corners, size, tol) {
    return corners.some(p => p.x < -tol || p.y < -tol || p.x > size + tol || p.y > size + tol);
  }
  /** Separating-axis test: robot corners against an axis-aligned rectangle {x, y, w, h}. */
  function hitsRect(corners, r) {
    const rect = [{ x: r.x, y: r.y }, { x: r.x + r.w, y: r.y }, { x: r.x + r.w, y: r.y + r.h }, { x: r.x, y: r.y + r.h }];
    const ax = { x: corners[1].x - corners[0].x, y: corners[1].y - corners[0].y };
    for (const axis of [{ x: 1, y: 0 }, { x: 0, y: 1 }, ax, { x: -ax.y, y: ax.x }]) {
      const span = ps => {
        const d = ps.map(p => p.x * axis.x + p.y * axis.y);
        return [Math.min(...d), Math.max(...d)];
      };
      const [a0, a1] = span(corners), [b0, b1] = span(rect);
      if (a1 <= b0 || b1 <= a0) return false;
    }
    return true;
  }

  L.geo = { DEG, wrap, wrapDeg, shortTurn, bezier, derivative, direction, arcTable, robotCorners, outsideField, hitsRect };
})(globalThis);
