# Strafe Lab

Plan an FTC autonomous routine in your browser, watch a simulated mecanum robot try to drive it, and export Java for [Pedro Pathing](https://pedropathing.com) 3.

[![Trailer preview: a simulated robot follows its path, a curve is dragged into shape, and a warning appears when the path hits an obstacle](docs/trailer-preview.webp)](https://suryasreenivasan.github.io/#trailer-strafe-lab)

[▶ Watch the trailer with sound](https://suryasreenivasan.github.io/#trailer-strafe-lab)

**[Open Strafe Lab](https://suryasreenivasan.github.io/strafe-lab/)**

Made for FTC team 32734 (Firebytes). It needs no install, no account and no build step. To run your own copy, open `index.html`.

## What it does

- **Draw** a routine on a 144 × 144 in field with lines and Bezier curves. Add waits and named actions, and choose how the robot faces on each drive: along the path, backwards along it, constant, or turning gradually.
- **Simulate** a robot with your size, speeds and acceleration. You see the planned path and the path it really takes, with the total time against the 30 s autonomous period.
- **Catch problems early.** It warns when the robot leaves the field, hits an obstacle you drew, runs over time, turns suddenly, or never settles at a stop.
- **Export** an OpMode for Pedro Pathing 3 and the Ivy command library, with an empty method for each action.
- **Mirror** for the other alliance (rotate 180° or flip), undo and redo, save and open as JSON. Your plan also stays in the browser between visits.

![Editing a drive in light mode](docs/editor.png)

### Keyboard

Click or tab to the field first. Everything can also be typed into the step list.

| Key | Does |
| --- | --- |
| `N` / `P` | Next or previous point |
| Arrows, `Shift`+arrows | Move it 1 in or 6 in |
| `[` / `]` | Turn it 5° |
| `Delete` | Remove it |
| `V` `L` `C` `O` | Select, line, curve, obstacle tool |
| `Space` | Play or pause |
| `Ctrl`+`Z`, `Ctrl`+`Shift`+`Z`, `Ctrl`+`S` | Undo, redo, save |

Dragging snaps to half an inch. Hold `Shift` to place points freely.

## Before you run the Java

**The exported code has not been tested on a robot.** It compiles against the real libraries, but that says nothing about your robot. Try it on blocks first, then at low power with someone ready to press STOP.

- It is written for Pedro 3.0.2 and Ivy 1.1.1, the versions in the [team's code](https://github.com/suryasreenivasan/Firebytes32734). Pedro 2 uses different classes and will not compile.
- It expects your `Constants` class in `org.firstinspires.ftc.teamcode.pedro`. You can change the method that builds the Follower in the export window.
- Actions do nothing until you fill them in.

Checking the export against the library showed that `.reverseTangent()` points the robot the wrong way on curves in Pedro 3.0.2 (straight lines are fine). `Interpolator.reverse()` loses the flag that says the heading depends on the curve, so Pedro reads the direction at the wrong place. In one test curve that was 80° off. The export uses its own backwards heading on curves to avoid this.

## How it works

1. **Curves.** Each drive is measured by arc length (`js/geometry.js`) and sampled every half inch or less.
2. **Speed.** Forward, strafe and turning all share the same four wheels, so their shares of top speed must add up to 1 or less. That is why a mecanum robot is slower sideways and slower still when it turns at the same time. A forward and a backward pass then keep acceleration, including cornering, within its limit (`js/motion.js`).
3. **Following.** Every 10 ms the follower compares the robot with the plan and corrects its speed. The drivetrain answers late and can only accelerate so hard, so the robot drifts off the plan and has to recover.
4. **Checking.** The robot's turned outline is tested against the walls and obstacles, for both the plan and the simulated run.

By default the plan uses 85% of the robot's limits. Try 100% in the Robot tab: the follower has nothing left to correct with, and the path error grows.

## Honest limits

This is a simplified model. Use it to compare ideas and catch mistakes, not to predict your score.

- Its follower tracks a timed plan. Pedro follows the path itself with its own braking model, so real timing and corner cutting will differ. The gains here are not Pedro's; don't copy them to a robot.
- It has no wheel slip model, battery sag, uneven weight, odometry error, or contact. Hitting a wall gives a warning, but the simulated robot drives on through it.
- Obstacles are upright rectangles, and other robots don't move.
- At a sharp corner the plan always stops, even if you ask to drive through. Pedro may cut the corner instead.
- The limit on turning acceleration covers speeding up and slowing down, not a curve that tightens at a steady speed.
- The starting speeds are the team's tuned values. Acceleration, turning speed and robot size are estimates, so measure yours.
- The field is a plain grid. Season elements aren't included, so draw the ones you need as obstacles.

## Tests

```
python dev/test.py          # maths, limits, mirroring, files, export (needs Edge or Chrome)
python dev/java_check.py    # the same, plus the Java against the real Pedro libraries (needs a JDK)
```

You can also open `dev/tests.html` in any browser. The tests use 150 random plans plus the sample:

- arc length matches an exact formula and brute force
- planned speed and acceleration never exceed the limits
- mirroring twice gives back the identical plan
- the exported Java, read back in, matches the plan

`java_check.py` compiles 26 exported OpModes against Pedro 3.0.2 and Ivy 1.1.1 and compares 42 of the paths Pedro builds with the ones drawn here. The largest differences were under 0.001 in and 0.05°. The FTC SDK only runs on Android, so empty stand-ins replace its classes.

## Licence

[MIT](LICENSE). Not affiliated with FIRST or Pedro Pathing.
