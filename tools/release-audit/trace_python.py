"""Record entered Python code objects for a release audit, including worker threads."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import sys
from uuid import uuid4


def main():
    args = sys.argv[1:]
    if not args or args == ["-m"]:
        raise SystemExit("Usage: trace_python.py -m MODULE [args] | FILE [args]")
    root = Path(__file__).resolve().parents[2]
    dest = Path(os.environ["STUDIO_PYTHON_COVERAGE"])
    dest.mkdir(parents=True, exist_ok=True)
    seen = []
    monitor = sys.monitoring
    tool = next(i for i in range(6) if monitor.get_tool(i) is None)
    monitor.use_tool_id(tool, "Studio release function entries")

    def entered(code, offset):
        if code.co_filename.startswith(str(root) + os.sep):
            seen.append(code)
        return monitor.DISABLE

    monitor.register_callback(tool, monitor.events.PY_START, entered)
    monitor.set_events(tool, monitor.events.PY_START)
    try:
        if args[0] == "-m":
            sys.path[0] = str(Path.cwd())
            sys.argv = args[1:]
            runpy.run_module(args[1], run_name="__main__", alter_sys=True)
        else:
            target = Path(args[0]).resolve()
            sys.path[0] = str(target.parent)
            sys.argv = args
            runpy.run_path(str(target), run_name="__main__")
    finally:
        monitor.set_events(tool, 0)
        monitor.free_tool_id(tool)
        files = {}
        for code in seen:
            path = Path(code.co_filename)
            relative = path.relative_to(root)
            if any(part.startswith(".") for part in relative.parts) or not path.is_file():
                continue
            name = relative.as_posix()
            if name not in files:
                files[name] = {"sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "entries": []}
            # Byte columns distinguish neighboring anonymous functions on the same line.
            first = next((pos for pos in code.co_positions()
                          if None not in pos and (pos[0], pos[2]) < (pos[1], pos[3])), None)
            files[name]["entries"].append([code.co_name, code.co_firstlineno, first])
        output = dest / f"python-{uuid4().hex}.json"
        output.write_text(json.dumps({"format": 1, "files": files}), encoding="utf-8")


if __name__ == "__main__":
    main()
