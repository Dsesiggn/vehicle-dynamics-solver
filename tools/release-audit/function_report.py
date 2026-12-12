"""Inventory shipped Python/JS and report entry evidence, including never-loaded modules."""
import argparse
import ast
import hashlib
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from coverage_baseline import compare_baseline


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
EXCLUDED_DIRS = {"tests", "test", "tools", "vendor", "node_modules", "__pycache__", "work", "coverage"}
EXTENSIONS = {".py", ".js", ".mjs", ".cjs", ".html", ".htm"}


def source_files():
    # git ls-files avoids legacy workspace drafts; exported release archives contain only tracked files.
    if (ROOT / ".git").exists():
        result = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT).decode()
        files = (Path(p) for p in result.split("\0") if p)
    else:
        files = (p.relative_to(ROOT) for p in ROOT.rglob("*") if p.is_file())
    return sorted(p for p in files if p.suffix.lower() in EXTENSIONS
                  and not any(s in EXCLUDED_DIRS or s.startswith(".") for s in p.parts[:-1])
                  and not p.name.startswith("test_") and ".test." not in p.name)


class PythonFunctions(ast.NodeVisitor):
    def __init__(self, filename, text):
        self.filename = filename
        self.source = text.encode("utf-8")
        self.line_offsets = [0, *(m.end() for m in re.finditer(b"\r\n|\n|\r", self.source))]
        self.rows = []
        self.scope = []
        self.matches = {}

    def visit_ClassDef(self, node):
        self.scope.append(node.name)
        self.generic_visit(node)
        self.scope.pop()

    def visit_FunctionDef(self, node):
        name = getattr(node, "name", "<lambda>")
        start = min([node.lineno] + [n.lineno for n in getattr(node, "decorator_list", [])])
        row = {"file": self.filename, "kind": "function", "name": ".".join([*self.scope, name]),
               "line": start, "column": node.col_offset + 1, "endLine": node.end_lineno, "evidence": []}
        begin = self.line_offsets[start - 1] + node.col_offset
        end = self.line_offsets[node.end_lineno - 1] + node.end_col_offset
        row["contentId"] = hashlib.sha256(b"\0".join([self.filename.encode(), row["name"].encode(),
                                                     self.source[begin:end]])).hexdigest()
        self.rows.append(row)
        self.matches.setdefault((name, start), []).append((node, row))
        self.scope.append(name)
        self.generic_visit(node)
        self.scope.pop()

    visit_AsyncFunctionDef = visit_FunctionDef
    visit_Lambda = visit_FunctionDef

    def resolve(self, name, line, pos):
        options = self.matches.get((name, line), [])
        if len(options) == 1:
            return options[0][1]
        if name != "<lambda>" or not pos:
            return None
        start_line, end_line, start_col, end_col = pos
        # Select the tightest lambda body containing the first executable bytecode expression.
        valid = [(n.body, row) for n, row in options
                 if (n.body.lineno, n.body.col_offset) <= (start_line, start_col)
                 and (n.body.end_lineno, n.body.end_col_offset) >= (end_line, end_col)]
        if not valid:
            return None
        return min(valid, key=lambda pair: (pair[0].end_lineno - pair[0].lineno,
                                            pair[0].end_col_offset - pair[0].col_offset))[1]


class InlineScripts(HTMLParser):
    def __init__(self, filename):
        super().__init__(convert_charrefs=False)
        self.filename = filename
        self.scripts = []
        self.script = None

    def handle_starttag(self, tag, attrs):
        if tag != "script":
            return
        attr = dict(attrs)
        mime = (attr.get("type") or "").partition(";")[0].strip().lower()
        if "src" in attr or mime not in {"", "module", "text/javascript", "application/javascript"}:
            return
        line, column = self.getpos()
        before = self.get_starttag_text().split("\n")
        self.script = {"file": self.filename, "inline": len(self.scripts), "line": line + len(before) - 1,
                       "column": (column if len(before) == 1 else 0) + len(before[-1]), "text": ""}
        self.scripts.append(self.script)

    def handle_data(self, data):
        if self.script is not None:
            self.script["text"] += data

    def handle_endtag(self, tag):
        if tag == "script":
            self.script = None


def python_evidence(indexes, directory, errors):
    matched = set()
    files = sorted(directory.glob("*.json")) if directory else []
    if not files:
        errors.append("No Python entry evidence files")
    for path in files:
        try:
            document = json.loads(path.read_text())
            if not isinstance(document, dict) or document.get("format") != 1 or not isinstance(document.get("files"), dict):
                raise ValueError("Invalid Python trace format")
            for name, record in document["files"].items():
                if name not in indexes:
                    continue
                digest, module, inventory = indexes[name]
                if record["sha256"] != digest or not isinstance(record["entries"], list):
                    raise ValueError(f"Invalid entries or stale source for {name}")
                for func, line, pos in record["entries"]:
                    if not isinstance(func, str) or type(line) is not int or (pos is not None and (
                            not isinstance(pos, list) or len(pos) != 4 or any(type(p) is not int for p in pos))):
                        raise ValueError(f"Invalid code location for {name}")
                    row = module if func == "<module>" else inventory.resolve(func, line, pos)
                    if row is not None and not row["evidence"]:
                        row["evidence"].append("python")
                        if row["kind"] == "function":
                            matched.add((name, row["line"], row["column"]))
        except (OSError, TypeError, ValueError, KeyError) as error:
            errors.append(f"{path.name}: {error}")
    if not matched:
        errors.append("No production Python function entries matched")


def changed_lines(base, files):
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT, text=True)
    git("rev-parse", "--verify", base + "^{tree}")
    paths = git("diff", "--no-renames", "--name-only", "-z", base, "HEAD").split("\0")
    touched = {}
    for path in set(paths) & files:
        diff = git("diff", "--no-renames", "--no-ext-diff", "-U0", base, "HEAD", "--", path)
        hunks = re.findall(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@", diff, re.M)
        spans = []
        for line, count in hunks:
            start, length = int(line), int(count or 1)
            spans.append((start, length))
        touched[path] = spans
    return touched


def intersects(row, start, length):
    if length:
        return row["line"] <= start + length - 1 and start <= row["endLine"]
    return row["line"] <= start < row["endLine"]


def totals(rows):
    observed = sum(bool(row["evidence"]) for row in rows)
    return {"functions": len(rows), "observed": observed, "unobserved": len(rows) - observed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--base", help="Previously audited Git revision for a changed-function gate")
    parser.add_argument("--inventory-for-baseline", action="store_true",
                        help="Produce evidence for explicit baseline authoring without comparing an existing baseline")
    args = parser.parse_args()
    errors, functions, scripts, indexes = [], [], [], {}
    try:
        files = source_files()
    except (OSError, subprocess.CalledProcessError) as error:
        errors.append(f"Cannot enumerate release sources: {error}")
        files = []
    for file in files:
        name = file.as_posix()
        try:
            path = ROOT / file
            # V8 counts UTF-16 offsets in the exact source, including CRLF on disk.
            text = path.read_bytes().decode("utf-8")
            if file.suffix == ".py":
                inventory = PythonFunctions(name, text)
                inventory.visit(ast.parse(text, filename=name))
                module = {"file": name, "kind": "module", "name": "<module>", "line": 1,
                          "endLine": max(1, len(text.splitlines())), "column": 1, "evidence": []}
                functions.extend([module, *inventory.rows])
                indexes[name] = (hashlib.sha256(path.read_bytes()).hexdigest(), module, inventory)
            elif file.suffix in (".html", ".htm"):
                html = InlineScripts(name)
                html.feed(text)
                html.close()
                scripts.extend(html.scripts)
            else:
                scripts.append({"file": name, "inline": None, "line": 1, "column": 0, "text": text})
        except (SyntaxError, OSError, ValueError) as error:
            errors.append(f"{name}: {error}")
    directory = os.environ.get("STUDIO_PYTHON_COVERAGE")
    python_evidence(indexes, Path(directory) if directory else None, errors)
    env = os.environ.copy()
    evidence = {"node": env.pop("NODE_V8_COVERAGE", ""), "browser": env.get("STUDIO_BROWSER_COVERAGE", "")}
    try:
        result = subprocess.run(["node", str(HERE / "javascript_functions.cjs")], env=env, check=True,
                                input=json.dumps({"sources": scripts, "root": str(ROOT), "evidence": evidence}),
                                capture_output=True, text=True)
        javascript = json.loads(result.stdout)
        functions.extend(javascript["rows"])
        errors.extend(javascript["errors"])
    except (OSError, subprocess.CalledProcessError, ValueError, KeyError) as error:
        errors.append(f"JavaScript inventory failed: {getattr(error, 'stderr', None) or error}")
    if args.base:
        try:
            touched = changed_lines(args.base, {f.as_posix() for f in files})
            for row in functions:
                row["changed"] = any(intersects(row, start, length)
                                     for start, length in touched.get(row["file"], []))
                if row["changed"] and not row["evidence"]:
                    errors.append(f"Changed {row['kind']} unobserved: {row['file']}:{row['line']} {row['name']}")
        except (OSError, subprocess.CalledProcessError) as error:
            errors.append(f"Could not compare Git base {args.base}: {error}")
    for row in functions:
        row["status"] = "observed" if row["evidence"] else "unobserved"
    declared = [row for row in functions if row["kind"] == "function"]
    baseline = {"status": "inventory-only"} if args.inventory_for_baseline else {"status": "unavailable"}
    if not args.inventory_for_baseline:
        try:
            baseline, regressions = compare_baseline(HERE / "coverage-baseline.json", declared)
            errors.extend(regressions)
        except (OSError, ValueError, TypeError, KeyError) as error:
            errors.append(f"Could not check the reviewed function baseline: {error}")
    counts = {"sources": len(files), **totals(declared)}
    areas = {}
    for row in declared:
        area = row["file"].partition("/")[0]
        areas.setdefault(area, []).append(row)
    report = {"commit": os.environ.get("APP_COMMIT_SHA"), "base": args.base, "coverageBaseline": baseline,
              "summary": counts, "areas": {area: totals(rows) for area, rows in areas.items()}, "errors": errors,
              "scope": {"extensions": sorted(EXTENSIONS), "excludedDirectories": sorted(EXCLUDED_DIRS),
                        "exclusions": "Hidden directories, test_* and *.test.* files, vendor and test infrastructure.",
                        "limits": "Entry evidence covers explicit Python/JavaScript functions, methods and lambdas. It does not measure branch execution, dynamic/generated code, HTML attribute handlers, or physical accuracy. A missing match stays unobserved. Changes are compared by source lines."},
              "files": [p.as_posix() for p in files], "functions": functions}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(counts))
    for error in errors:
        print(error, file=sys.stderr)
    return bool(errors)


if __name__ == "__main__":
    sys.exit(main())
