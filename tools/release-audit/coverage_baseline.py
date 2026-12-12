"""Compare a reviewed baseline. Generate a proposed baseline only when explicitly invoked."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re


def is_commit(value):
    return isinstance(value, str) and bool(re.fullmatch(r"[0-9a-f]{40}(?:[0-9a-f]{24})?", value)) and bool(int(value, 16))


def key_for(file, content_id):
    if not isinstance(file, str) or not file or file.startswith("/") or ".." in file.split("/"):
        raise ValueError(f"Invalid source path {file!r}")
    if not isinstance(content_id, str) or not re.fullmatch(r"[0-9a-f]{64}", content_id):
        raise ValueError(f"Missing or invalid function content ID in {file}")
    return file, content_id


def compare_baseline(path, rows):
    baseline = json.loads(path.read_text())
    if not isinstance(baseline, dict) or baseline.get("format") != 1 or not is_commit(baseline.get("sourceCommit")):
        raise ValueError("Invalid baseline format or source commit")
    groups = baseline.get("functions")
    if not isinstance(groups, dict) or not groups:
        raise ValueError("Baseline contains no function groups")
    current = defaultdict(list)
    for row in rows:
        current[key_for(row["file"], row["contentId"])].append(row)
    errors = []
    prior = required = exercised = 0
    for file, entries in groups.items():
        if not isinstance(entries, dict) or not entries:
            raise ValueError(f"Invalid baseline entries for {file}")
        for content_id, old_count in entries.items():
            if type(old_count) is not int or old_count < 1:
                raise ValueError(f"Invalid baseline observed count for {file} {content_id}")
            candidates = current.get(key_for(file, content_id), [])
            prior += old_count
            needed = min(old_count, len(candidates))
            actual = sum(bool(row["evidence"]) for row in candidates)
            required += needed
            exercised += min(needed, actual)
            if actual < needed:
                location = next(row for row in candidates if not row["evidence"])
                errors.append(f"Previously observed function lost coverage: {file}:{location['line']} "
                              f"{location['name']} ({actual} of {needed} equivalent entries exercised)")
    return {"status": "failed" if errors else "passed", "sourceCommit": baseline["sourceCommit"],
            "baselineObserved": prior, "requiredUnchanged": required, "matchedObserved": exercised,
            "removedOrModified": prior - required}, errors


def propose(paths):
    revision, expected_inventory, intersection = None, None, None
    for path in paths:
        report = json.loads(path.read_text())
        if report.get("errors") != [] or not is_commit(report.get("commit")):
            raise ValueError(f"{path}: successful function report with candidate SHA required")
        if revision is not None and revision != report["commit"]:
            raise ValueError("Baseline reports must refer to the same candidate commit")
        revision = report["commit"]
        inventory, observed = Counter(), Counter()
        for row in report["functions"]:
            if row["kind"] == "function":
                key = key_for(row["file"], row["contentId"])
                inventory[key] += 1
                if row["evidence"]:
                    observed[key] += 1
        if not observed or (expected_inventory is not None and expected_inventory != inventory):
            raise ValueError("Reports must have observed functions and identical function inventories")
        expected_inventory = inventory
        intersection = observed if intersection is None else intersection & observed
    if not intersection:
        raise ValueError("No shared executed functions")
    groups = defaultdict(dict)
    for (file, content_id), count in sorted(intersection.items()):
        groups[file][content_id] = count
    return {"format": 1, "sourceCommit": revision, "functions": groups}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Write a proposed baseline from the intersection of reviewed reports.")
    parser.add_argument("--output", required=True, type=Path, help="New JSON file for review")
    parser.add_argument("reports", nargs="+", type=Path)
    args = parser.parse_args()
    result = propose(args.reports)
    # Never overwrite the existing approved reference in an ordinary authoring run.
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(result, indent=2, sort_keys=True) + "\n")
