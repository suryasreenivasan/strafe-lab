"""Compile the exported Java against the real Pedro Pathing 3.0.2 and Ivy 1.1.1 libraries, run it, and
compare the paths Pedro builds with the ones the planner drew. Runs the ordinary tests as well.

    python dev/java_check.py [cache-folder]      needs a JDK (17 or newer) and, the first time, internet

The libraries come from Maven Central. The FTC SDK is Android-only, so the few SDK classes the export uses
are replaced by empty stand-ins; this checks syntax, types and geometry, not behaviour on a robot.
"""
import concurrent.futures
import json
import math
import pathlib
import subprocess
import sys
import tempfile
import urllib.request
import zipfile

import test

MAVEN = "https://repo1.maven.org/maven2/com/pedropathing/"
LIBS = ["core/3.0.2/core-3.0.2.jar", "ivy/core/1.1.1/core-1.1.1.jar", "ivy/pedro/1.1.1/pedro-1.1.1.aar"]
STUBS = {
    "com/qualcomm/robotcore/eventloop/opmode/Autonomous.java": "public @interface Autonomous { String name() default \"\"; }",
    "com/qualcomm/robotcore/eventloop/opmode/OpMode.java":
        "public abstract class OpMode { public com.qualcomm.robotcore.hardware.HardwareMap hardwareMap;"
        " public abstract void init(); public void start() {} public abstract void loop(); }",
    "com/qualcomm/robotcore/hardware/HardwareMap.java": "public class HardwareMap {}",
    "org/firstinspires/ftc/teamcode/pedro/Constants.java":
        "public class Constants { public static com.pedropathing.follower.Follower createfollower("
        "com.qualcomm.robotcore.hardware.HardwareMap h) { return null; } }",
}
PROBE = """
import java.lang.reflect.*;
import com.pedropathing.paths.Path;
import com.pedropathing.math.Pose;
public class Probe {
    public static void main(String[] args) throws Exception {
        for (String cls : args) {
            Object auto = Class.forName("org.firstinspires.ftc.teamcode.auto." + cls).getDeclaredConstructor().newInstance();
            // A blank Follower: enough to build the commands, which only keep a reference to it.
            Field u = sun.misc.Unsafe.class.getDeclaredField("theUnsafe"), f = auto.getClass().getDeclaredField("follower");
            u.setAccessible(true); f.setAccessible(true);
            f.set(auto, ((sun.misc.Unsafe) u.get(null)).allocateInstance(f.getType()));
            Method routine = auto.getClass().getDeclaredMethod("routine");
            routine.setAccessible(true);
            if (routine.invoke(auto) == null) throw new Exception("no routine");
            for (Method m : auto.getClass().getDeclaredMethods()) {
                if (m.getReturnType() != Path.class) continue;
                m.setAccessible(true);
                Path p = (Path) m.invoke(auto);
                p.getSegments();
                if (m.getName().contains("_")) continue;
                StringBuilder b = new StringBuilder(cls + " " + m.getName());
                for (int i = 0; i <= 2000; i++) {
                    Pose q = p.get(i / 2000.0);
                    b.append(' ').append(q.x()).append(' ').append(q.y()).append(' ').append(q.heading());
                }
                System.out.println(b);
            }
        }
    }
}
"""


def fetch(lib, folder):
    out = folder / lib.replace("/", "_")
    if not out.exists():
        out.write_bytes(urllib.request.urlopen(MAVEN + lib, timeout=60).read())
    if out.suffix == ".aar":  # an Android archive: the classes are a jar inside it
        jar = out.with_suffix(".jar")
        jar.write_bytes(zipfile.ZipFile(out).read("classes.jar"))
        return jar
    return out


def main():
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        work = pathlib.Path(tmp)
        cache = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else work
        cache.mkdir(parents=True, exist_ok=True)
        with concurrent.futures.ThreadPoolExecutor() as pool:
            page = pool.submit(test.run_page)
            jars = list(pool.map(lambda lib: fetch(lib, cache), LIBS))
            report, java = page.result()
            cases = json.loads(java)
        print(report, end="\n\n")  # the same browser run also did the ordinary tests
        src = work / "src"
        for name, body in STUBS.items():
            f = src / name
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text(f"package {'.'.join(name.split('/')[:-1])};\n{body}\n")
        (src / "Probe.java").write_text(PROBE)
        auto = src / "org/firstinspires/ftc/teamcode/auto"
        auto.mkdir(parents=True)
        for c in cases:
            (auto / (c["cls"] + ".java")).write_text(c["java"], encoding="ascii")
        sep = ";" if sys.platform == "win32" else ":"
        cp = sep.join(map(str, jars))
        built = subprocess.run(["javac", "-nowarn", "-cp", cp, "-d", str(work / "classes"), *map(str, src.rglob("*.java"))], capture_output=True, text=True)
        if built.returncode:
            sys.exit("COMPILE FAILED\n" + built.stderr[:4000])
        ran = subprocess.run(["java", "-cp", cp + sep + str(work / "classes"), "Probe", *[c["cls"] for c in cases]], capture_output=True, text=True)
        if ran.returncode:
            sys.exit("RUN FAILED\n" + ran.stderr[:4000])
    pedro = {}
    for line in ran.stdout.splitlines():
        cls, method, *nums = line.split()
        v = list(map(float, nums))
        pedro[cls, method] = [v[i:i + 3] for i in range(0, len(v), 3)]
    worst_d = worst_h = 0
    paths = 0
    gaps = []
    for c in cases:
        for e in c["expect"]:
            pts, run = pedro[c["cls"], e["method"]], [0]
            for a, b in zip(pts, pts[1:]):
                run.append(run[-1] + math.dist(a[:2], b[:2]))
            paths += 1
            for u, x, y, th in e["at"]:
                want = u * run[-1]  # walk Pedro's path to the same distance
                i = max(1, next((k for k, r in enumerate(run) if r >= want), len(run) - 1))
                f = (want - run[i - 1]) / ((run[i] - run[i - 1]) or 1)
                a, b = pts[i - 1], pts[i]
                worst_d = max(worst_d, math.hypot(a[0] + (b[0] - a[0]) * f - x, a[1] + (b[1] - a[1]) * f - y))
                turn = math.remainder(b[2] - a[2], math.tau)
                gap = abs(math.degrees(math.remainder(a[2] + turn * f - th, math.tau)))
                worst_h = max(worst_h, gap)
                gaps.append((gap, c['cls'], e['method'], u, round(math.degrees(th), 1), round(math.degrees(b[2]), 1)))
    print(f"{len(cases)} exported OpModes compiled against Pedro 3.0.2 and Ivy 1.1.1")
    print(f"{paths} paths compared at 5 places each: worst position gap {worst_d:.4f} in, worst heading gap {worst_h:.3f} deg")
    if worst_h >= 1:
        print("largest gaps:", *sorted(gaps, reverse=True)[:6], sep="\n  ")
    good = "ALL TESTS PASSED" in report and paths > 20 and worst_d < 0.05 and worst_h < 1
    print("JAVA CHECK PASSED" if good else "JAVA CHECK FAILED")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
