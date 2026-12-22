/* Plan -> Java for Pedro Pathing 3 with the Ivy command library (checked against 3.0.2 and Ivy 1.1.1). */
(function (root) {
  'use strict';
  const L = root.StrafeLab = root.StrafeLab || {};
  const { wrapDeg } = L.geo, round = L.plan.round;

  // Plain ASCII without quotes or backslashes: safe in Java strings and comments.
  const plain = s => s.normalize('NFKD').replace(/[^\x20-\x7e]/g, '').replace(/["\\]/g, '').replace(/\*\//g, '').trim();
  function camel(s, fallback) {
    const words = plain(s).split(/[^A-Za-z0-9]+/).filter(Boolean);
    return words.map(w => w[0].toUpperCase() + w.slice(1)).join('') || fallback;
  }
  function className(plan) {
    let n = camel(plan.name, 'My') + (plan.alliance === 'blue' ? 'Blue' : 'Red');
    return /^[0-9]/.test(n) ? 'Auto' + n : n;
  }
  const FACTORY = /^[A-Za-z_]\w*(\.[A-Za-z_]\w*)*$/;

  // In Pedro 3.0.2, .reverseTangent() reads a curve's direction at the wrong place: reverse() drops the
  // "geometric" flag, so it gets the fraction of length instead of t. Straight lines are not affected.
  const BACKWARDS = `
    /** Rear of the robot leads along a curve. Used because reverseTangent() is off on curves in Pedro 3.0.2. */
    private static final Interpolator BACKWARDS =
            Interpolator.geometric((curve, t) -> curve.tangent(t).theta() + Math.PI);
`;

  /** options.factory: the team's method that builds a Follower, for example "Constants.createfollower". */
  function toJava(plan, options) {
    let factory = (options && options.factory || '').trim();
    if (!FACTORY.test(factory)) factory = 'Constants.createfollower';
    const route = L.motion.build(plan), poses = [], methods = [], routine = [], actions = new Map();
    const pose = (name, x, y, h, note) => poses.push(`    private final Pose ${name} = poses.of(${round(x)}, ${round(y)}, ${round(wrapDeg(h))});${note ? ' // ' + note : ''}`);
    pose('startPose', plan.start.x, plan.start.y, plan.start.h);
    let at = 'startPose', group = [], drive = 0, names = [], backwards = false;
    plan.steps.forEach((s, i) => {
      if (s.type === 'drive') {
        const n = ++drive, end = 'pose' + n, info = route.drives[i], ctrl = s.ctrl.map((c, k) => {
          const name = `control${n}${'abcd'[k]}`;
          pose(name, c.x, c.y, 0, 'control point, heading unused');
          return name;
        });
        pose(end, s.x, s.y, info.endHeading / L.geo.DEG);
        const shape = ctrl.length ? `curve(${[at, ...ctrl, end].join(', ')})` : `line(${at}, ${end})`;
        const heading = { tangent: '.tangent()', reverse: ctrl.length ? '.heading(BACKWARDS)' : '.reverseTangent()', constant: `.constant(${end})`, linear: `.linear(${at}, ${end})` }[s.mode];
        if (heading.includes('BACKWARDS')) backwards = true;
        group.push(shape + heading); names.push(n);
        at = end;
        const next = plan.steps[i + 1];
        if (!s.stop && next && next.type === 'drive') return;
        const name = 'drive' + names.join('_');
        methods.push(group.length === 1
          ? `    private Path ${name}() {\n        return ${group[0]};\n    }`
          : `    /** Drives through ${group.length - 1 === 1 ? 'the join' : 'the joins'} without stopping. */\n    private Path ${name}() {\n        return path(\n                ${group.join(',\n                ')});\n    }`);
        routine.push(`follow(follower, ${name}())`);
        group = []; names = [];
        return;
      }
      const hold = `race(waitMs(${s.ms}), hold(follower, ${at}))`;
      if (s.type === 'action') {
        const name = 'do' + camel(s.name, 'Action');
        if (!actions.has(name)) actions.set(name, plain(s.name) || 'Action');
        routine.push(name + '()');
        if (s.ms > 0) routine.push(hold + ` // time for: ${plain(s.name) || 'action'}`);
      } else if (s.ms > 0) routine.push(hold);
    });
    for (const [name, label] of actions) {
      methods.push(`    /** TODO: make the robot do "${label}". Right now it does nothing. */\n    private Command ${name}() {\n        return instant(() -> { });\n    }`);
    }
    // The comma goes before any trailing comment.
    const list = routine.map((r, i) => {
      if (i === routine.length - 1) return '                ' + r;
      const c = r.indexOf(' // ');
      return '                ' + (c < 0 ? r + ',' : r.slice(0, c) + ',' + r.slice(c));
    }).join('\n');
    const cls = className(plan), title = plain(plan.name) || 'My Auto', side = plan.alliance === 'blue' ? 'Blue' : 'Red';
    return `package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
${backwards ? 'import com.pedropathing.paths.interpolator.Interpolator;\n' : ''}import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.*;

/**
 * ${title} (${side}), planned in Strafe Lab.
 *
 * NOT TESTED ON A ROBOT. Run it first with the robot on blocks, then at low power on the
 * field with someone ready to press STOP. Times in the planner are estimates.
 *
 * Written for Pedro Pathing 3 and Ivy. Coordinates are in inches from the bottom-left corner of a
 * ${plan.field} in field; 0 degrees faces +x and angles go counterclockwise.
 */
@Autonomous(name = "${title} (${side})")
public class ${cls} extends OpMode {
    private Follower follower;
    private final PoseFactory poses = PoseFactory.degrees();

${poses.join('\n')}
${backwards ? BACKWARDS : ''}
${methods.join('\n\n')}${methods.length ? '\n\n' : ''}    private Command routine() {
        return sequential(${list ? '\n' + list + '\n        ' : ''});
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = ${factory}(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(routine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
`;
  }
  L.exporter = { toJava, className, FACTORY };
})(globalThis);
