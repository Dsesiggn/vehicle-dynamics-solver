"""Run the independent release checks and keep their evidence outside the checkout."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PYTHON = sys.executable
TRACE = [PYTHON, str(HERE / "trace_python.py")]


def check_assets():
    vendor = ROOT / "suspension-studio/vendor"
    expected = json.loads((vendor / "manifest.json").read_text())["sha256"]
    listed = {p.relative_to(vendor).as_posix() for p in vendor.rglob("*")
              if p.is_file() and p.name not in {"README.md", "manifest.json"}}
    if not expected or listed != set(expected):
        raise ValueError(f"Vendor inventory differs from manifest: {sorted(listed ^ set(expected))}")
    for name, digest in expected.items():
        if hashlib.sha256((vendor / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Vendor checksum mismatch: {name}")
    return f"Verified {len(listed)} vendored files against the release manifest."


def check_service(env, output, port, commit):
    address = f"http://127.0.0.1:{port}"
    with (output / "server.log").open("w") as log:
        server = subprocess.Popen([*TRACE, "run_hybrid.py", "--host", "127.0.0.1", "--port", str(port)],
                                  cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            for _ in range(80):
                if server.poll() is not None:
                    raise RuntimeError("Server exited during startup. See server.log.")
                try:
                    with urlopen(address + "/api/v1/health", timeout=2) as response:
                        health = json.load(response)
                    break
                except URLError:
                    time.sleep(0.25)
            else:
                raise TimeoutError("Studio server did not become ready.")
            if health["status"] != "ok" or health["source_commit"] != commit:
                raise ValueError(f"Unexpected server identity: {health}")
            (output / "health.json").write_text(json.dumps(health, indent=2))
            for path in ("/", "/suspension-studio/", "/suspension-studio/steering.html",
                         "/suspension-studio/src/steering-viewer-3d.js"):
                with urlopen(address + path, timeout=10) as response:
                    if response.status != 200 or "no-store" not in response.headers.get("Cache-Control", ""):
                        raise ValueError(f"Unexpected HTTP or cache response on {path}")
            return execute(["node", "--test-reporter=tap", "suspension-studio/tests/release-browser.cjs", address],
                           env, output / "browser.log", "node")
        finally:
            if server.poll() is None:
                # Uvicorn exits gracefully on SIGINT and the Python entry tracer can flush.
                server.send_signal(signal.SIGINT)
                try:
                    server.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()


def execute(command, env, log, suite=None):
    with log.open("w") as stream:
        process = subprocess.run(command, cwd=ROOT, env=env, stdout=stream,
                                 stderr=subprocess.STDOUT, timeout=600)
    content = log.read_text(errors="replace")
    if process.returncode:
        raise RuntimeError(f"Exit {process.returncode}. See {log.name}.\n{content[-3000:]}")
    if suite == "node":
        counts = dict(re.findall(r"^# (tests|pass|fail|cancelled|skipped|todo) (\d+)$", content, re.M))
        if not counts.get("pass") or int(counts["pass"]) == 0 or counts["tests"] != counts["pass"]:
            raise RuntimeError(f"Empty or incomplete Node suite: {counts}")
        return f"{counts['pass']} tests passed."
    if suite == "python":
        summary = re.search(r"^Ran (\d+) tests? in .*\n\s*OK\s*\Z", content, re.M)
        if not summary or int(summary[1]) == 0:
            raise RuntimeError(f"Empty, skipped, or incomplete Python suite. See {log.name}.")
        return f"{summary[1]} tests passed."
    return f"Passed. See {log.name}."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="New evidence directory outside checkout")
    parser.add_argument("--commit", required=True, help="Full candidate commit SHA")
    parser.add_argument("--base", help="Git revision for the changed-function check")
    parser.add_argument("--port", type=int, default=8769)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.is_relative_to(ROOT) or not re.fullmatch(r"[0-9a-f]{40}", args.commit):
        parser.error("Use an external evidence directory and the full candidate commit SHA.")
    if os.getenv("GITHUB_ACTIONS") == "true":
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
        dirty = subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True)
        if head != args.commit or not args.base or dirty:
            parser.error("CI requires the clean candidate checkout and a comparison base.")
    output.mkdir(parents=True, exist_ok=False)
    env = {**os.environ, "PYTHONPATH": str(ROOT / "backend"), "PYTHONDONTWRITEBYTECODE": "1",
           "PYTHONNOUSERSITE": "1", "APP_COMMIT_SHA": args.commit}
    for key, folder in (("STUDIO_PYTHON_COVERAGE", "python"), ("NODE_V8_COVERAGE", "node"),
                        ("STUDIO_BROWSER_COVERAGE", "browser")):
        (output / folder).mkdir()
        env[key] = str(output / folder)
    checks = {}

    def check(name, action):
        print(f"Running {name}", flush=True)
        try:
            checks[name] = {"passed": True, "detail": action()}
        except (OSError, subprocess.SubprocessError, ValueError, KeyError, RuntimeError) as error:
            checks[name] = {"passed": False, "detail": str(error)}
        print(checks[name]["detail"], flush=True)
        (output / "summary.json").write_text(json.dumps(
            {"commit": args.commit, "base": args.base, "checks": checks}, indent=2) + "\n")

    check("vendor integrity", check_assets)
    check("audit regression controls", lambda: execute(
        [PYTHON, "-m", "unittest", "discover", "-s", "tools/release-audit", "-v"],
        env, output / "audit-tests.log", "python"))
    check("Python models and API", lambda: execute(
        [*TRACE, "-m", "unittest", "discover", "-s", "backend/tests", "-v"], env,
        output / "python-tests.log", "python"))
    tests = sorted(str(p.relative_to(ROOT)) for p in (ROOT / "suspension-studio/tests").glob("*.test.mjs"))
    check("Studio modules and legacy dashboard", lambda: execute(
        ["node", "--test", "--test-reporter=tap", *tests, "tools/release-audit/legacy_dashboard.test.mjs"],
        env, output / "node-tests.log", "node"))
    check("preserved CR26 geometry", lambda: execute(
        [*TRACE, str(HERE / "legacy_geometry.py")], env, output / "legacy-geometry.log", "python"))
    check("independent numerical reference", lambda: execute(
        [*TRACE, "backend/tests/compare_reference_sweep.py"], env, output / "reference.log"))
    check("deployed entry points and fresh browser sessions",
          lambda: check_service(env, output, args.port, args.commit))
    compare = ["--base", args.base] if args.base else []
    check("function inventory and evidence", lambda: execute(
        [PYTHON, str(HERE / "function_report.py"), "--output", str(output / "functions.json"), *compare],
        env, output / "function-audit.log"))
    return int(any(not result["passed"] for result in checks.values()))


if __name__ == "__main__":
    sys.exit(main())
