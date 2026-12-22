# Strafe Lab

Plan a BIOBUZZ (FTC 2026-27) autonomous routine for red or blue in your browser, watch a simulated mecanum robot try to drive it, and export Java for [Pedro Pathing](https://pedropathing.com) 3.

[![Trailer preview: a simulated robot follows its path, a curve is dragged into shape, and a warning appears when the path hits an obstacle](docs/trailer-preview.webp)](https://suryasreenivasan.github.io/#trailer-strafe-lab)

[▶ Watch the trailer with sound](https://suryasreenivasan.github.io/#trailer-strafe-lab)

The trailer was made before the BIOBUZZ field was added, so it shows a plain field.

**[Open Strafe Lab](https://suryasreenivasan.github.io/strafe-lab/)**

Made for FTC team 32734 (Firebytes). It needs no install, no account and no build step. To run your own copy, open `index.html`.

## What it does

- **Draw** a routine on the BIOBUZZ field with lines and Bezier curves. Add waits and named actions, and choose how the robot faces on each drive: along the path, backwards along it, constant, or turning gradually.
- **Simulate** a robot with your size, speeds and acceleration. You see the planned path and the path it really takes, with the total time against the 30 s autonomous period.
- **Switch between Red and Blue.** The routine moves to the other side of the field, turned 180° like the field itself, and the exported class is named to match. Switching back returns the original plan.
- **Catch problems early.** It warns when the robot leaves the field, hits the hive frame, a flower or an obstacle you drew, runs over time, turns suddenly, or never settles at a stop.
- **Export** an OpMode for Pedro Pathing 3 and the Ivy command library, with an empty method for each action.
- **Undo and redo, save and open** as JSON. Your plan also stays in the browser between visits.

![Editing a drive in light mode](docs/editor.png)

### The BIOBUZZ field

- Both hives, with the cell that starts tipped up and its 3 nectar
- The four flowers on the walls, with 4 pollen in each
- The starting pollen along the walls: 4 in each garden, and the 8 preloads beside each loading zone (4 per robot)
- The loading zones, the gardens and the line between the two halves

It also checks the AUTO rules a path can break: starting off your own half, away from the wall or in the loading zone (G304), and crossing onto the other alliance's half (G402). It shows whether the routine ends with the LEAVE (3) and PARK (5) points.

Positions come from the [Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/manual), version TU14. Where it prints no dimension they are measured from its figures, so allow about an inch. The official CAD is the authority. For a plain field, untick BIOBUZZ in the Field tab.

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
- Balls are drawn where the match starts. They don't move, get collected or score, so the points shown are only LEAVE and PARK.
- The robot may drive under the hives (their lowest point is 30.6 in up). Only the frame's two floor rails and the flowers block it, and the slanted legs above the rails are not checked. A tall robot needs more care there.
- Rule checks cover only what a path shows. Read the manual for the rest.

## Tests

```
python dev/test.py          # maths, limits, alliances, field, files, export (needs Edge or Chrome)
python dev/java_check.py    # the same, plus the Java against the real Pedro libraries (needs a JDK)
```

You can also open `dev/tests.html` in any browser. The tests use 150 random plans plus the sample:

- arc length matches an exact formula and brute force
- planned speed and acceleration never exceed the limits
- switching alliance twice gives back the identical plan
- the field has the manual's ball counts and looks the same turned 180°
- the exported Java, read back in, matches the plan

`java_check.py` compiles 26 exported OpModes against Pedro 3.0.2 and Ivy 1.1.1 and compares 42 of the paths Pedro builds with the ones drawn here. The largest differences were under 0.001 in and 0.05°. The FTC SDK only runs on Android, so empty stand-ins replace its classes.

## Licence

[MIT](LICENSE). Not affiliated with FIRST or Pedro Pathing.
