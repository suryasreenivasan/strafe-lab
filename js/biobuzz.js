/* The BIOBUZZ (2026-27) field: where things are, what blocks a robot, and the AUTO rules worth checking.
   From the Competition Manual, version TU14: sections 9.3, 9.6, 9.7, 10.3.1, 10.5.4 and rules G304 and G402.
   Positions without a printed dimension are measured from Figures 9-2 and 10-2, so allow about an inch.
   The field looks the same turned 180 degrees: everything is written for red, and blue is red rotated. */
(function (root) {
  'use strict';
  const L = root.StrafeLab = root.StrafeLab || {};
  const FIELD = 141.5;      // inches between the walls
  const POLLEN = 2.8, NECTAR = 3.6; // ball diameters
  const FRAME = { width: 49.46, depth: 38.95, rail: 2 }; // rail thickness is an estimate
  const FLOWER = { deep: 5.2, wide: 6.3 };

  function elements(S) {
    const c = S / 2, out = { solids: [], zones: [], cells: [], balls: [], flowers: [] };
    for (const side of ['red', 'blue']) {
      const blue = side === 'blue';
      const box = (x, y, w, h, more) => Object.assign(blue ? { x: S - x - w, y: S - y - h, w, h } : { x, y, w, h }, { side }, more);
      const ball = (x, y, kind) => out.balls.push({ x: blue ? S - x : x, y: blue ? S - y : y, kind, side });

      // Robots can drive under the HIVE (its lowest point is 30.6 in up), but not through the frame's two floor rails.
      out.solids.push(box(c - FRAME.width / 2, c - FRAME.depth / 2, FRAME.rail, FRAME.depth, { name: 'the HIVE frame', kind: 'rail' }));
      // Two FLOWERS each: one on the alliance wall, one on the end wall past the HIVE. Both sit on a tile seam.
      const seam = S / 3;
      out.solids.push(box(0, seam - FLOWER.wide / 2, FLOWER.deep, FLOWER.wide, { name: 'a FLOWER', kind: 'flower' }));
      out.solids.push(box(seam - FLOWER.wide / 2, S - FLOWER.deep, FLOWER.wide, FLOWER.deep, { name: 'a FLOWER', kind: 'flower' }));
      for (const [x, y] of [[2.6, seam], [seam, S - 2.6]]) out.flowers.push({ x: blue ? S - x : x, y: blue ? S - y : y, side, pollen: 4 });

      out.zones.push(box(0, S * 2 / 3, 11, 23, { name: 'Loading zone', kind: 'loading' }));
      out.zones.push(box(0, 0, 23, 2, { name: 'Garden', kind: 'garden' }));

      // HIVE seen from above: the CELL pointing at the end-wall FLOWER starts down, the other starts up with 3 NECTAR.
      out.cells.push(box(c - 12.75 - 10, c + 7, 20, 17.8, { up: false }));
      out.cells.push(box(c - 12.75 - 10, c - 20, 20, 18, { up: true }));
      for (let i = 0; i < 3; i++) ball(c - 20.6 + i * NECTAR, c - 9.5, 'nectar');

      for (let i = 0; i < 4; i++) ball(POLLEN * (i + 0.5), POLLEN / 2, 'pollen');           // GARDEN, from the corner
      for (let i = 0; i < 8; i++) ball(-1.9, S * 2 / 3 + 2 + i * POLLEN, 'preload');        // 4 for each robot, by the wall
    }
    return out;
  }

  const inside = (corners, S, blue) => corners.every(p => (blue ? p.x >= S / 2 - 0.1 : p.x <= S / 2 + 0.1));
  const gap = (corners, S) => Math.min(...corners.map(p => Math.min(p.x, p.y, S - p.x, S - p.y)));

  /** AUTO rules a path planner can see. `outline(x, y, th)` gives the robot's corners. */
  function rules(plan, route, sim, outline) {
    const S = plan.field, blue = plan.alliance === 'blue', out = [], own = blue ? 'blue' : 'red';
    const loading = elements(S).zones.find(z => z.kind === 'loading' && z.side === own);
    const start = outline(plan.start.x, plan.start.y, plan.start.h * L.geo.DEG);
    if (!inside(start, S, blue)) out.push({ level: 'warn', step: -1, text: `Start: the robot must be fully on the ${own} half (rule G304).` });
    if (gap(start, S) > 0.5) out.push({ level: 'warn', step: -1, text: 'Start: the robot must touch the field wall (rule G304).' });
    if (L.geo.hitsRect(start, loading)) out.push({ level: 'warn', step: -1, text: 'Start: the robot can’t start in the loading zone (rule G304).' });
    const crossed = new Set();
    for (const b of route.blocks) if (b.kind === 'path') for (const p of b.samples) {
      if (!crossed.has(p.step) && !inside(outline(p.x, p.y, p.th), S, blue)) {
        crossed.add(p.step);
        out.push({ level: 'warn', step: p.step, text: `crosses onto the ${blue ? 'red' : 'blue'} half. Getting in their way during AUTO is a major foul (rule G402).` });
      }
    }
    // LEAVE and PARK are judged at the end of AUTO.
    const e = sim.log[Math.min(sim.log.length - 1, Math.round(L.motion.AUTO_SECONDS / L.motion.DT))], end = outline(e.x, e.y, e.th);
    return { warnings: out, leave: gap(end, S) > 0.1, park: L.geo.hitsRect(end, loading) };
  }

  L.biobuzz = { FIELD, POLLEN, NECTAR, elements, rules };
})(globalThis);
