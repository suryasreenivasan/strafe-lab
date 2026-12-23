/* The page: editing, playback, panels and files. The maths lives in the other files. */
(function () {
  'use strict';
  const L = StrafeLab, P = L.plan, M = L.motion, $ = id => document.getElementById(id);
  const KEY = 'strafe-lab-plan', FIELD_NOTE = 'BIOBUZZ positions come from the Competition Manual (TU14) and its figures, so allow about an inch. Only the two hive frame rails and the flowers block the robot: it can drive under the hives. Balls are shown where the match starts and don’t move.';
  const store = { get(k) { try { return localStorage.getItem(k); } catch (e) { return null; } }, set(k, v) { try { localStorage.setItem(k, v); } catch (e) { /* private mode */ } } };

  let plan = P.sample();
  try { const saved = store.get(KEY); if (saved) plan = P.clean(JSON.parse(saved)); } catch (e) { /* fall back to the sample */ }
  const history = new P.History(plan);
  const st = { plan, result: M.run(plan), sel: null, tool: 'select', time: 0, playing: false, draft: null };
  let tab = 'steps', dirty = true, last = 0;

  const app = L.app = {
    st,
    /** The object whose heading the round handle sets, if the selection has one. */
    headingTarget(sel) {
      if (!sel || sel.ctrl != null) return null;
      if (sel.id === 'start') return st.plan.start;
      const s = step(sel.id);
      return s && s.type === 'drive' && (s.mode === 'constant' || s.mode === 'linear') ? s : null;
    },
    seek, draw: () => { view.draw(st); dirty = false; },
  };
  const view = new L.View($('field'));

  const step = id => st.plan.steps.find(s => s.id === id);
  const indexOf = id => st.plan.steps.findIndex(s => s.id === id);
  const say = t => { $('live').textContent = ''; requestAnimationFrame(() => { $('live').textContent = t; }); };
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  function freshId(letter, list) { let n = 1; while (list.some(o => o.id === letter + n)) n++; return letter + n; }
  function h(tag, props, ...kids) {
    const e = document.createElement(tag);
    for (const k in props) {
      if (k.startsWith('on')) e.addEventListener(k.slice(2), props[k]);
      else if (k in e && k !== 'list') e[k] = props[k]; else e.setAttribute(k, props[k]);
    }
    e.append(...kids.filter(x => x != null));
    return e;
  }

  // ---------- changing the plan ----------
  function refresh() { // recompute without touching history; used while dragging
    st.result = M.run(st.plan);
    st.time = Math.min(st.time, st.result.sim.time);
    summary(); dirty = true;
  }
  function commit() {
    history.push(st.plan);
    store.set(KEY, JSON.stringify(st.plan));
    refresh(); panel(); buttons();
  }
  function replace(next, message) {
    st.plan = next;
    if (st.sel && st.sel.id !== 'start' && !step(st.sel.id) && !next.obstacles.some(o => o.id === st.sel.id)) st.sel = null;
    if (st.sel && st.sel.ctrl != null && !(step(st.sel.id) && step(st.sel.id).ctrl[st.sel.ctrl])) st.sel.ctrl = null;
    commit();
    if (message) say(message);
  }
  function travel(dir) {
    if (dir < 0 ? !history.canUndo : !history.canRedo) return;
    replace(dir < 0 ? history.undo() : history.redo(), dir < 0 ? 'Undone' : 'Redone');
  }
  function select(sel) {
    st.sel = sel; dirty = true;
    const isObstacle = sel && st.plan.obstacles.some(o => o.id === sel.id);
    if (sel && (isObstacle ? tab !== 'field' : tab !== 'steps')) tab = isObstacle ? 'field' : 'steps';
    panel();
    const on = $('panel').querySelector('.on');
    const side = document.querySelector('aside');
    if (on && side.scrollHeight > side.clientHeight + 2) { // scroll the panel only, never the page
      const a = on.getBoundingClientRect(), b = side.getBoundingClientRect();
      if (a.bottom > b.bottom - 8) side.scrollTop += Math.min(a.bottom - b.bottom + 14, a.top - b.top - 14);
      else if (a.top < b.top + 8) side.scrollTop += a.top - b.top - 14;
    }
  }
  function insert(s) {
    if (st.plan.steps.length >= P.MAX_STEPS) return say('A plan can have at most ' + P.MAX_STEPS + ' steps.');
    s.id = freshId('s', st.plan.steps);
    const i = st.sel ? indexOf(st.sel.id) : -1;
    st.plan.steps.splice(i < 0 ? (st.sel && st.sel.id === 'start' ? 0 : st.plan.steps.length) : i + 1, 0, s);
    st.sel = { id: s.id, ctrl: null }; tab = 'steps';
    commit(); select(st.sel); say(describe(s) + ' added');
  }
  function endBefore(i) { // position where step i begins
    let at = st.plan.start;
    for (let k = 0; k < i; k++) if (st.plan.steps[k].type === 'drive') at = st.plan.steps[k];
    return at;
  }
  function headingBefore(i) {
    while (--i >= 0) if (st.plan.steps[i].type === 'drive') return P.round(L.geo.wrapDeg(st.result.route.drives[i].endHeading / L.geo.DEG));
    return st.plan.start.h;
  }
  function addDrive(p, curved) {
    let i = st.sel ? indexOf(st.sel.id) + 1 : st.plan.steps.length;
    if (st.sel && st.sel.id !== 'start' && i === 0) i = st.plan.steps.length; // an obstacle was selected
    if (i === st.plan.steps.length && st.sel && indexOf(st.sel.id) < 0 && st.sel.id !== 'start') st.sel = null;
    const a = endBefore(i), ctrl = [];
    if (curved) ctrl.push(inField({ x: (a.x + p.x) / 2 - (p.y - a.y) * .3, y: (a.y + p.y) / 2 + (p.x - a.x) * .3 }));
    insert({ type: 'drive', x: p.x, y: p.y, ctrl, mode: 'constant', h: headingBefore(i), stop: true });
  }
  function remove() {
    const s = st.sel;
    if (!s || s.id === 'start') return;
    const i = indexOf(s.id);
    if (i >= 0) {
      if (s.ctrl != null) { st.plan.steps[i].ctrl.splice(s.ctrl, 1); st.sel = { id: s.id, ctrl: null }; }
      else { st.plan.steps.splice(i, 1); const n = st.plan.steps[Math.min(i, st.plan.steps.length - 1)]; st.sel = n ? { id: n.id, ctrl: null } : null; }
    } else { st.plan.obstacles = st.plan.obstacles.filter(o => o.id !== s.id); st.sel = null; }
    commit(); say('Removed');
  }
  function move(dir) {
    const i = indexOf(st.sel.id), j = i + dir, a = st.plan.steps;
    if (j < 0 || j >= a.length) return;
    [a[i], a[j]] = [a[j], a[i]]; commit(); say('Moved to position ' + (j + 1));
  }

  // ---------- words ----------
  function describe(s) {
    if (s.type === 'wait') return 'Wait';
    if (s.type === 'action') return s.name;
    return (s.ctrl.length ? 'Curve' : 'Line') + ` to ${s.x}, ${s.y}`;
  }
  const secs = v => v.toFixed(1) + ' s';

  function summary() {
    const { sim, route, warnings } = st.result, over = sim.time > M.AUTO_SECONDS;
    $('total').textContent = secs(sim.time); $('total').className = over ? 'bad' : '';
    $('planned').textContent = secs(route.planned);
    $('error').textContent = sim.maxErr.toFixed(1) + ' in';
    const list = $('warnings');
    list.replaceChildren(...(warnings.length ? warnings.map(w => {
      const s = st.plan.steps[w.step];
      return h('li', { className: w.level }, h('button', { onclick: () => { if (s) select({ id: s.id, ctrl: null }); if (w.t != null) seek(w.t); else if (s) { const sp = sim.spans.find(x => x.step === w.step); if (sp) seek(sp.t0); } } },
        h('b', {}, { bad: 'Problem: ', warn: 'Check: ', info: 'Note: ' }[w.level]), s ? `step ${w.step + 1} (${describe(s)}) ${w.text}` : w.text));
    }) : [h('li', { className: 'fine' }, st.plan.steps.length ? 'No problems found. The robot stays on the field and clear of obstacles.' : 'Pick + Line or + Curve, then click the field to add the first drive.')]));
    const se = st.result.season, tell = (id, done, yes, no) => { $(id).textContent = (done ? '✓ ' : '– ') + (done ? yes : no); $(id).className = done ? 'done' : ''; };
    $('points').hidden = !se;
    if (se) { tell('leave', se.leave, 'Leaves the wall, 3 pts', 'Doesn’t leave the wall'); tell('park', se.park, 'Parks in the loading zone, 5 pts', 'Doesn’t end parked'); }
    const end = Math.max(M.AUTO_SECONDS, sim.time);
    $('scrub').max = sim.time > 0 ? end : M.AUTO_SECONDS;
    $('blocks').replaceChildren(...sim.spans.map(b => {
      const s = st.plan.steps[b.step], i = h('i', { className: (s.type === 'drive' ? '' : 'still') + (st.sel && st.sel.id === s.id ? ' on' : '') });
      i.style.left = 100 * b.t0 / end + '%'; i.style.width = 100 * (b.t1 - b.t0) / end + '%';
      return i;
    }), ...(over ? [Object.assign(h('b', {}), { style: `left:${100 * M.AUTO_SECONDS / end}%` })] : []));
    clock();
  }
  function clock() {
    const { sim } = st.result, e = sim.log[Math.min(sim.log.length - 1, Math.round(st.time / M.DT))];
    $('clock').textContent = secs(st.time);
    $('scrub').value = st.time;
    $('scrub').setAttribute('aria-valuetext', secs(st.time));
    $('readout').textContent = `x ${e.x.toFixed(1)}  y ${e.y.toFixed(1)}  ${L.geo.wrapDeg(e.th / L.geo.DEG).toFixed(0)}°  off by ${e.err.toFixed(1)} in`;
  }
  function buttons() {
    $('undo').disabled = !history.canUndo; $('redo').disabled = !history.canRedo;
    if (document.activeElement !== $('name')) $('name').value = st.plan.name;
    for (const c of ['red', 'blue']) $(c).setAttribute('aria-pressed', st.plan.alliance === c);
    $('addAction').disabled = $('addWait').disabled = st.plan.steps.length >= P.MAX_STEPS;
  }

  // ---------- side panel ----------
  /** Number box that writes obj[key] when the value is committed. */
  function number(label, obj, key, lo, hi, stepBy, cls) {
    const input = h('input', { type: 'number', value: obj[key], min: lo, max: hi, step: stepBy || 0.5, 'data-key': label + key, inputMode: 'decimal' });
    input.addEventListener('change', () => {
      const v = parseFloat(input.value);
      if (isFinite(v)) obj[key] = P.round(clamp(v, lo, hi));
      input.value = obj[key]; commit();
    });
    return h('label', { className: cls || '' }, label, input);
  }
  function panel() {
    const box = $('panel'), active = document.activeElement, key = box.contains(active) && active.dataset.key;
    box.setAttribute('aria-labelledby', 'tab-' + tab);
    for (const b of document.querySelectorAll('[role=tab]')) { const on = b.id === 'tab-' + tab; b.setAttribute('aria-selected', on); b.tabIndex = on ? 0 : -1; }
    box.replaceChildren(...{ steps: stepsPanel, robot: () => sliders('robot'), follower: () => sliders('follower'), field: fieldPanel }[tab]().filter(Boolean));
    if (key) { const again = [...box.querySelectorAll('[data-key]')].find(e => e.dataset.key === key && !e.disabled) || box.querySelector('.on > button'); if (again) again.focus({ preventScroll: true }); }
  }
  function row(id, n, what, time, edit) {
    const on = st.sel && st.sel.id === id;
    return h('li', { className: 'step' + (on ? ' on' : '') },
      h('button', { 'data-key': 'row' + id, 'aria-expanded': String(!!on), onclick: () => select(on ? null : { id, ctrl: null }) },
        h('span', { className: 'n' }, n), h('span', { className: 'what' }, what), h('span', { className: 't' }, time)),
      on ? h('div', { className: 'edit' }, ...edit()) : null);
  }
  function stepsPanel() {
    const S = st.plan.field, start = st.plan.start;
    const items = [row('start', 'S', `Start at ${start.x}, ${start.y}`, `${start.h}°`, () => [
      h('div', { className: 'fields' }, number('X (in)', start, 'x', 0, S), number('Y (in)', start, 'y', 0, S), number('Heading (°)', start, 'h', -180, 180, 5))])];
    st.plan.steps.forEach((s, i) => {
      const span = st.result.sim.spans.find(x => x.step === i);
      items.push(row(s.id, i + 1, describe(s), span ? secs(span.t1 - span.t0) : '', () => [...stepFields(s, i), h('div', { className: 'small' },
        h('button', { 'data-key': 'up', disabled: i === 0, onclick: () => move(-1) }, 'Move up'),
        h('button', { 'data-key': 'down', disabled: i === st.plan.steps.length - 1, onclick: () => move(1) }, 'Move down'),
        h('button', { 'data-key': 'del', onclick: () => { st.sel.ctrl = null; remove(); } }, 'Delete'))]));
    });
    return [h('ol', { className: 'steps' }, ...items)];
  }
  function stepFields(s, i) {
    const S = st.plan.field;
    if (s.type !== 'drive') {
      const ms = number(s.type === 'wait' ? 'Wait (ms)' : 'Time it takes (ms)', s, 'ms', 0, 30000, 50, s.type === 'wait' ? '' : '');
      if (s.type === 'wait') return [h('div', { className: 'fields' }, ms)];
      return [h('div', { className: 'fields' }, h('label', { className: 'wide' }, 'Action name', h('input', { value: s.name, maxLength: 40, 'data-key': 'aname', onchange: e => { s.name = e.target.value.replace(/\s+/g, ' ').trim() || 'Action'; commit(); } })), ms)];
    }
    const labels = { tangent: 'Follow the path', reverse: 'Follow it backwards', constant: 'Constant', linear: 'Turn gradually' };
    const mode = h('select', { 'data-key': 'mode', onchange: e => { s.mode = e.target.value; commit(); } }, ...P.MODES.map(m => h('option', { value: m, selected: m === s.mode }, labels[m])));
    const angle = s.mode === 'constant' || s.mode === 'linear';
    const next = st.plan.steps[i + 1], joins = next && next.type === 'drive';
    return [
      h('div', { className: 'fields' }, number('End X (in)', s, 'x', 0, S), number('End Y (in)', s, 'y', 0, S),
        angle ? number(s.mode === 'linear' ? 'End heading (°)' : 'Heading (°)', s, 'h', -180, 180, 5) : null,
        h('label', { className: 'wide' }, 'Heading', mode)),
      ...s.ctrl.map((c, j) => h('div', { className: 'ctrl' }, 'Control ' + (j + 1), ...['x', 'y'].map(k => {
        const f = number('', c, k, 0, S), input = f.querySelector('input');
        input.setAttribute('aria-label', `Control ${j + 1} ${k}`); input.dataset.key = 'c' + j + k; input.style.width = '100%';
        return input;
      }), h('button', { 'aria-label': 'Remove control point ' + (j + 1), 'data-key': 'cx' + j, onclick: () => { s.ctrl.splice(j, 1); st.sel = { id: s.id, ctrl: null }; commit(); } }, 'Remove'))),
      joins ? h('label', { className: 'check' }, h('input', { type: 'checkbox', checked: !s.stop, 'data-key': 'stop', onchange: e => { s.stop = !e.target.checked; commit(); } }), 'Drive through to the next step without stopping') : null,
      h('div', { className: 'small' },
        h('button', { 'data-key': 'addc', disabled: s.ctrl.length >= P.MAX_CTRL, onclick: () => {
          const a = s.ctrl[s.ctrl.length - 1] || endBefore(i);
          s.ctrl.push(inField({ x: (a.x + s.x) / 2, y: (a.y + s.y) / 2 })); st.sel = { id: s.id, ctrl: s.ctrl.length - 1 }; commit();
        } }, 'Add control point'),
        joins ? h('button', { 'data-key': 'smooth', title: 'Line up the next step with this one, so the robot can drive through', onclick: () => { if (M.smoothJoin(st.plan, i)) { commit(); say('Join smoothed'); } else say('There is no room to smooth this join.'); } }, 'Smooth the join') : null),
    ];
  }
  const TEXT = {
    robot: { note: 'Starting values are the tuned speeds from the Firebytes 32734 code. Use your own from Pedro’s tuners.',
      length: 'Length (in)', width: 'Width (in)', vForward: 'Top speed forward (in/s)', vStrafe: 'Top speed sideways (in/s)', accel: 'Acceleration (in/s²)', turnRate: 'Turning speed (°/s)', turnAccel: 'Turning acceleration (°/s²)', cruise: 'Share of these limits the plan uses (%)' },
    follower: { note: 'The follower corrects the robot toward the plan. These gains belong to this simulation; they are not Pedro’s, so don’t copy them to your robot.',
      kP: 'Position gain (kP)', kD: 'Speed gain (kD)', kPh: 'Heading gain (kP)', kDh: 'Turning speed gain (kD)', push: 'Random pushes (in/s²)', seed: 'Push pattern' },
  };
  function sliders(group) {
    const obj = st.plan[group], T = TEXT[group];
    return [h('p', { className: 'note' }, T.note), ...Object.keys(P.LIMITS[group]).map(k => {
      const [lo, hi] = P.LIMITS[group][k], stepBy = hi - lo > 500 ? (k === 'seed' ? 1 : 10) : hi - lo > 50 || k === 'length' || k === 'width' ? (hi - lo > 50 ? 1 : 0.1) : 0.1;
      const box = h('input', { type: 'number', min: lo, max: hi, step: 'any', value: obj[k], 'aria-label': T[k], 'data-key': k + 'n' });
      const range = h('input', { type: 'range', min: lo, max: hi, step: stepBy, value: obj[k], 'aria-label': T[k] + ' slider', 'data-key': k + 'r' });
      range.addEventListener('input', () => { obj[k] = parseFloat(range.value); box.value = obj[k]; refresh(); });
      range.addEventListener('change', commit);
      box.addEventListener('change', () => { const v = parseFloat(box.value); if (isFinite(v)) obj[k] = k === 'seed' ? Math.round(clamp(v, lo, hi)) : clamp(v, lo, hi); commit(); });
      return h('div', { className: 'slider' }, h('span', {}, T[k]), box, range);
    }), h('button', { 'data-key': 'reset', onclick: () => { st.plan[group] = P.defaults(group); commit(); } }, 'Reset to starting values')];
  }
  function fieldPanel() {
    const S = st.plan.field;
    return [
      h('p', { className: 'note' }, 'Origin is the bottom-left corner. 0° faces right and angles go counterclockwise, as in Pedro Pathing. The field is nominally 144 in, but about 141.5 in between the walls.'),
      h('label', { className: 'check' }, h('input', { type: 'checkbox', checked: st.plan.season === 'biobuzz', 'data-key': 'season', onchange: e => { st.plan.season = e.target.checked ? 'biobuzz' : 'none'; commit(); } }), 'BIOBUZZ field and AUTO rules (2026-27)'),
      st.plan.season === 'biobuzz' ? h('p', { className: 'note', style: 'margin-top:8px' }, FIELD_NOTE) : null,
      h('div', { className: 'fields', style: 'margin-bottom:14px' }, h('label', {}, 'Field size (in)', h('input', { type: 'number', min: 100, max: 160, step: 0.5, value: S, 'data-key': 'size', onchange: e => {
        const v = parseFloat(e.target.value); if (isFinite(v)) { const p = JSON.parse(JSON.stringify(st.plan)); p.field = clamp(v, 100, 160); replace(withIds(P.clean(p), st.plan)); } else e.target.value = S; } }))),
      h('ol', { className: 'steps' }, ...st.plan.obstacles.map((o, i) => row(o.id, i + 1, `Obstacle at ${o.x}, ${o.y}`, `${o.w} × ${o.h}`, () => [
        h('div', { className: 'fields' }, number('Left X (in)', o, 'x', 0, S), number('Bottom Y (in)', o, 'y', 0, S), h('span', {}), number('Width (in)', o, 'w', 1, S), number('Height (in)', o, 'h', 1, S)),
        h('div', { className: 'small' }, h('button', { 'data-key': 'del', onclick: remove }, 'Delete'))]))),
      h('div', { className: 'small', style: 'margin-top:10px' }, h('button', { 'data-key': 'addo', disabled: st.plan.obstacles.length >= P.MAX_OBSTACLES, onclick: () => addObstacle({ x: S / 2 - 6, y: S / 2 - 6, w: 12, h: 12 }) }, 'Add obstacle')),
    ];
  }
  const withIds = (p, old) => { p.steps.forEach((s, i) => { s.id = old.steps[i].id; }); p.obstacles.forEach((o, i) => { o.id = old.obstacles[i].id; }); return p; };
  function addObstacle(o) {
    if (st.plan.obstacles.length >= P.MAX_OBSTACLES) return say('That is the most obstacles a plan can have.');
    o.id = freshId('o', st.plan.obstacles); st.plan.obstacles.push(o); st.sel = { id: o.id, ctrl: null }; tab = 'field'; commit(); say('Obstacle added');
  }

  // ---------- pointer editing ----------
  const canvas = $('field');
  const inField = p => ({ x: P.round(clamp(p.x, 0, st.plan.field)), y: P.round(clamp(p.y, 0, st.plan.field)) });
  const snap = (p, free) => inField(free ? p : { x: Math.round(p.x * 2) / 2, y: Math.round(p.y * 2) / 2 });
  let drag = null;
  function at(e) { const r = canvas.getBoundingClientRect(); return view.toField(e.clientX - r.left, e.clientY - r.top); }
  function hit(p, touch) {
    const reach = (touch ? 22 : 13) / view.k, near = q => Math.hypot(q.x - p.x, q.y - p.y);
    const all = [], head = app.headingTarget(st.sel);
    if (head) all.push({ d: near(view.armEnd(head, head.h)) - 2 / view.k, kind: 'heading', obj: head, sel: st.sel });
    for (const s of st.plan.steps) if (s.type === 'drive') {
      const on = st.sel && st.sel.id === s.id;
      all.push({ d: near(s) - (on ? 1 / view.k : 0), kind: 'point', obj: s, sel: { id: s.id, ctrl: null } });
      if (on) s.ctrl.forEach((c, j) => all.push({ d: near(c) - 1 / view.k, kind: 'point', obj: c, sel: { id: s.id, ctrl: j } }));
    }
    all.push({ d: near(st.plan.start), kind: 'point', obj: st.plan.start, sel: { id: 'start', ctrl: null } });
    const picked = st.sel && st.plan.obstacles.find(o => o.id === st.sel.id);
    if (picked) all.push({ d: near({ x: picked.x + picked.w, y: picked.y }) - 1 / view.k, kind: 'corner', obj: picked, sel: st.sel });
    const best = all.sort((a, b) => a.d - b.d)[0];
    if (best.d < reach) return best;
    let line = null; // the nearest path
    for (const i in st.result.route.drives) for (const q of st.result.route.drives[i].samples) { const d = near(q); if (d < reach * .7 && (!line || d < line.d)) line = { d, kind: 'none', sel: { id: st.plan.steps[i].id, ctrl: null } }; }
    if (line) return line;
    const o = st.plan.obstacles.slice().reverse().find(q => p.x >= q.x && p.x <= q.x + q.w && p.y >= q.y && p.y <= q.y + q.h);
    return o ? { kind: 'obstacle', obj: o, sel: { id: o.id, ctrl: null } } : null;
  }
  canvas.addEventListener('pointerdown', e => {
    if (e.button || drag) return;
    const p = at(e), S = st.plan.field;
    canvas.focus({ preventScroll: true });
    if (st.tool === 'line' || st.tool === 'curve') { if (p.x >= 0 && p.y >= 0 && p.x <= S && p.y <= S) addDrive(snap(p, e.shiftKey), st.tool === 'curve'); return; }
    canvas.setPointerCapture(e.pointerId);
    if (st.tool === 'obstacle') { drag = { kind: 'draw', from: snap(p), id: e.pointerId }; return; }
    const t = hit(p, e.pointerType === 'touch');
    select(t ? t.sel : null);
    if (t && t.kind !== 'none') drag = Object.assign({}, t, { id: e.pointerId, off: t.kind === 'heading' ? null : { x: t.obj.x - p.x, y: t.obj.y - p.y } });
  });
  canvas.addEventListener('pointermove', e => {
    if (!drag || e.pointerId !== drag.id) { if (!e.buttons) canvas.style.cursor = st.tool !== 'select' ? 'crosshair' : (hit(at(e)) ? 'grab' : 'default'); return; }
    const p = at(e), S = st.plan.field;
    if (drag.kind === 'draw') {
      const q = snap(p), a = drag.from;
      st.draft = { x: Math.min(a.x, q.x), y: Math.min(a.y, q.y), w: Math.abs(q.x - a.x), h: Math.abs(q.y - a.y) }; dirty = true; return;
    }
    drag.moved = true;
    if (drag.kind === 'heading') {
      const d = Math.atan2(p.y - drag.obj.y, p.x - drag.obj.x) / L.geo.DEG;
      drag.obj.h = L.geo.wrapDeg(e.shiftKey ? Math.round(d) : Math.round(d / 5) * 5);
    } else if (drag.kind === 'corner') {
      const q = snap(p, e.shiftKey), top = drag.obj.y + drag.obj.h;
      drag.obj.w = P.round(Math.max(1, q.x - drag.obj.x)); drag.obj.y = P.round(Math.min(q.y, top - 1)); drag.obj.h = P.round(top - drag.obj.y);
    } else {
      const q = snap({ x: p.x + drag.off.x, y: p.y + drag.off.y }, e.shiftKey);
      if (drag.kind === 'obstacle') { q.x = Math.min(q.x, Math.max(0, S - drag.obj.w)); q.y = Math.min(q.y, Math.max(0, S - drag.obj.h)); }
      drag.obj.x = q.x; drag.obj.y = q.y;
    }
    if (!drag.wait) { drag.wait = true; requestAnimationFrame(() => { if (drag) drag.wait = false; refresh(); }); }
  });
  function drop(e) {
    if (!drag || e.pointerId !== drag.id) return;
    const d = drag, box = st.draft; drag = null; st.draft = null; dirty = true;
    if (d.kind === 'draw') { if (e.type === 'pointerup' && box && box.w >= 1 && box.h >= 1) { addObstacle(box); tool('select'); } } else if (d.moved) commit();
  }
  canvas.addEventListener('pointerup', drop);
  canvas.addEventListener('pointercancel', drop);

  function tool(name) {
    st.tool = name;
    for (const b of document.querySelectorAll('[data-tool]')) b.setAttribute('aria-pressed', b.dataset.tool === name);
    $('hint').textContent = { select: '', line: 'Click the field to place the end point', curve: 'Click the field to place the end point', obstacle: 'Drag a rectangle on the field' }[name];
    canvas.style.cursor = name === 'select' ? 'default' : 'crosshair';
  }

  // ---------- keyboard ----------
  canvas.addEventListener('keydown', e => {
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    const k = e.key, arrows = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
    if (arrows[k]) {
      const s = st.sel; if (!s) return;
      const d = step(s.id), o = s.id === 'start' ? st.plan.start : d ? (d.type !== 'drive' ? null : s.ctrl != null ? d.ctrl[s.ctrl] : d) : st.plan.obstacles.find(q => q.id === s.id);
      if (!o) return;
      e.preventDefault();
      const n = e.shiftKey ? 6 : 1, q = inField({ x: o.x + arrows[k][0] * n, y: o.y + arrows[k][1] * n });
      o.x = q.x; o.y = q.y; commit(); say(`${o.x}, ${o.y}`);
    } else if (k === '[' || k === ']') {
      const o = app.headingTarget(st.sel); if (o) { o.h = L.geo.wrapDeg(o.h + (k === '[' ? 5 : -5)); commit(); say(o.h + ' degrees'); }
    } else if (k === 'n' || k === 'p') {
      const all = [{ id: 'start', ctrl: null, text: 'Start' }];
      st.plan.steps.forEach((s, i) => { all.push({ id: s.id, ctrl: null, text: `Step ${i + 1}, ${describe(s)}` }); if (s.type === 'drive') s.ctrl.forEach((c, j) => all.push({ id: s.id, ctrl: j, text: `Step ${i + 1}, control point ${j + 1} at ${c.x}, ${c.y}` })); });
      st.plan.obstacles.forEach((o, i) => all.push({ id: o.id, ctrl: null, text: `Obstacle ${i + 1} at ${o.x}, ${o.y}` }));
      const i = st.sel ? all.findIndex(a => a.id === st.sel.id && a.ctrl === st.sel.ctrl) : (k === 'n' ? -1 : 0), t = all[(i + (k === 'n' ? 1 : -1) + all.length) % all.length];
      select({ id: t.id, ctrl: t.ctrl }); summary(); say(t.text);
    } else if (k === 'Delete' || k === 'Backspace') { e.preventDefault(); remove(); }
    else if (k === ' ') { e.preventDefault(); play(); }
    else if (k === 'Escape') { if (st.tool !== 'select') tool('select'); else select(null); }
    else if ({ v: 1, l: 1, c: 1, o: 1 }[k]) tool({ v: 'select', l: 'line', c: 'curve', o: 'obstacle' }[k]);
  });
  // Phone menu. On wide screens the button is hidden and the menu's contents are part of the header.
  const menu = on => { $('menu').classList.toggle('open', on); $('menuButton').setAttribute('aria-expanded', on); };
  $('menuButton').onclick = () => menu(!$('menu').classList.contains('open'));
  document.addEventListener('click', e => { if (!e.target.closest('#menuButton')) menu(false); });
  document.addEventListener('keydown', e => {
    if (e.key === 'Escape' && $('menu').classList.contains('open')) { menu(false); $('menuButton').focus(); }
  });
  document.addEventListener('keydown', e => {
    if (!(e.ctrlKey || e.metaKey) || document.querySelector('dialog[open]')) return;
    const k = e.key.toLowerCase(), typing = e.target.matches('input:not([type=range]):not([type=checkbox])');
    if (k === 's') { e.preventDefault(); save(); }
    if (typing) return; // leave text undo to the browser
    if (k === 'z') { e.preventDefault(); travel(e.shiftKey ? 1 : -1); }
    if (k === 'y') { e.preventDefault(); travel(1); }
  });

  // ---------- playback ----------
  function seek(t) { st.time = clamp(t, 0, st.result.sim.time); dirty = true; clock(); }
  function play(on) {
    st.playing = on === undefined ? !st.playing : on;
    if (st.playing && st.time >= st.result.sim.time - 0.01) st.time = 0;
    $('play').textContent = st.playing ? 'Pause' : 'Play';
  }
  function frame(now) {
    const dt = Math.min(0.1, (now - last) / 1000); last = now;
    if (st.playing) { seek(st.time + dt * parseFloat($('speed').value)); if (st.time >= st.result.sim.time) play(false); }
    if (dirty) app.draw();
    requestAnimationFrame(frame);
  }
  $('play').onclick = () => play();
  $('scrub').addEventListener('input', () => { play(false); seek(parseFloat($('scrub').value)); });

  // ---------- files and dialogs ----------
  function download(name, text, type) {
    const url = URL.createObjectURL(new Blob([text], { type })), a = h('a', { href: url, download: name });
    document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 5000);
  }
  function save() { download(L.exporter.className(st.plan) + '.json', JSON.stringify(st.plan, null, 2), 'application/json'); say('Plan saved'); }
  const alertBar = t => { const li = h('li', { className: 'bad' }, h('button', { onclick: () => summary() }, h('b', {}, 'Problem: '), t)); $('warnings').prepend(li); say(t); };
  $('save').onclick = save;
  $('open').onclick = () => $('file').click();
  $('file').onchange = async () => {
    const f = $('file').files[0]; $('file').value = '';
    if (!f) return;
    try {
      if (f.size > 1e6) throw new Error('This file is too big to be a plan.');
      let raw; try { raw = JSON.parse(await f.text()); } catch (e) { throw new Error('This file is not valid JSON.'); }
      const next = P.clean(raw); st.sel = null; st.time = 0; replace(next, 'Plan opened');
    } catch (e) { alertBar(`${f.name} was not opened. ${e.message}`); }
  };
  $('undo').onclick = () => travel(-1);
  $('redo').onclick = () => travel(1);
  $('name').onchange = () => { st.plan.name = $('name').value.replace(/\s+/g, ' ').trim() || 'My Auto'; $('name').value = st.plan.name; commit(); };
  $('addAction').onclick = () => insert({ type: 'action', name: 'Action', ms: 1000 });
  $('addWait').onclick = () => insert({ type: 'wait', ms: 500 });
  $('tools').addEventListener('click', e => { const b = e.target.closest('[data-tool]'); if (b) tool(b.dataset.tool); });
  for (const d of document.querySelectorAll('dialog')) d.addEventListener('click', e => { if (e.target === d || e.target.closest('[data-close]')) d.close(); });
  // Alliance mode: the routine moves to the other side. BIOBUZZ has rotational symmetry; on a plain field, ask.
  const flip = how => { $('mirrorBox').close(); st.sel = st.sel && { id: st.sel.id, ctrl: st.sel.ctrl }; const p = P.mirror(st.plan, how); replace(p, `Now the ${p.alliance} alliance`); };
  for (const c of ['red', 'blue']) $(c).onclick = () => { if (st.plan.alliance === c) return; if (st.plan.season === 'biobuzz') flip('rotate'); else $('mirrorBox').showModal(); };
  $('rotate').onclick = () => flip('rotate');
  $('reflect').onclick = () => flip('reflect');
  $('new').onclick = () => $('newBox').showModal();
  const fresh = p => { $('newBox').close(); if (st.plan.alliance === 'blue') p = P.mirror(p); st.sel = null; st.time = 0; play(false); replace(p, 'New plan'); };
  $('blank').onclick = () => fresh(P.blank());
  $('sample').onclick = () => fresh(P.sample());

  const factory = $('factory');
  factory.value = store.get('strafe-lab-factory') || 'Constants.createfollower';
  const java = () => { $('java').textContent = L.exporter.toJava(st.plan, { factory: factory.value }); };
  factory.oninput = () => { const good = L.exporter.FACTORY.test(factory.value.trim()); factory.setAttribute('aria-invalid', !good); if (good) store.set('strafe-lab-factory', factory.value.trim()); java(); };
  $('export').onclick = () => { java(); $('copy').textContent = 'Copy'; $('exportBox').showModal(); $('java').scrollTop = 0; };
  $('copy').onclick = async () => {
    try { await navigator.clipboard.writeText($('java').textContent); $('copy').textContent = 'Copied'; }
    catch (e) { const r = document.createRange(); r.selectNodeContents($('java')); getSelection().removeAllRanges(); getSelection().addRange(r); $('copy').textContent = 'Press Ctrl+C'; }
  };
  $('download').onclick = () => download(L.exporter.className(st.plan) + '.java', $('java').textContent, 'text/x-java');

  const tabs = [...document.querySelectorAll('[role=tab]')];
  tabs.forEach((b, i) => {
    b.onclick = () => { tab = b.id.slice(4); panel(); };
    b.onkeydown = e => { const d = { ArrowRight: 1, ArrowLeft: -1 }[e.key]; if (d) { const n = tabs[(i + d + tabs.length) % tabs.length]; n.click(); n.focus(); } };
  });
  const darkQuery = matchMedia('(prefers-color-scheme: dark)');
  $('theme').onclick = () => {
    const now = document.documentElement.dataset.theme || (darkQuery.matches ? 'dark' : 'light'), next = now === 'dark' ? 'light' : 'dark';
    document.documentElement.dataset.theme = next; store.set('strafe-lab-theme', next); view.readColors(); dirty = true;
  };
  darkQuery.addEventListener('change', () => { view.readColors(); dirty = true; });
  new ResizeObserver(() => { dirty = true; }).observe($('wrap'));

  buttons(); summary(); panel(); tool('select');
  requestAnimationFrame(t => { last = t; frame(t); });
})();
