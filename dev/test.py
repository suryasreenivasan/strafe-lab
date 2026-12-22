"""Run the tests from the command line (Python plus Edge or Chrome; no Node needed).

    python dev/test.py [group]      exit code 0 means every test passed
"""
import html
import os
import pathlib
import re
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
BROWSERS = [os.environ.get("BROWSER", ""), r"C:\Program Files\Google\Chrome\Application\chrome.exe",
            r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe", "/usr/bin/google-chrome", "/usr/bin/chromium",
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]


def run_page(group=""):
    """Open dev/tests.html headlessly (one group, or all) and return (report, java cases as JSON text)."""
    exe = next((b for b in BROWSERS if b and pathlib.Path(b).exists()), None)
    if not exe:
        sys.exit("No Chrome or Edge found. Open dev/tests.html in any browser instead.")
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as profile:
        dom = subprocess.run([exe, "--headless", "--disable-gpu", "--no-first-run", f"--user-data-dir={profile}",
                              "--dump-dom", (HERE / "tests.html").as_uri() + "#" + group.replace(" ", "%20")], capture_output=True, timeout=120).stdout.decode("utf-8", "replace")
    def block(name):
        m = re.search(rf'<pre id="{name}"[^>]*>(.*?)</pre>', dom, re.S)
        return html.unescape(m.group(1)) if m else "no output from the browser"
    return block("out"), block("java")


if __name__ == "__main__":
    report, _ = run_page(sys.argv[1] if len(sys.argv) > 1 else "")
    sys.stdout.reconfigure(encoding="utf-8")
    print(report)
    sys.exit(0 if "ALL TESTS PASSED" in report and "ok  " in report else 1)
