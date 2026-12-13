"""Regression tests for the release gate itself, using small synthetic evidence records."""
import json
from pathlib import Path
import tempfile
import unittest

from coverage_baseline import compare_baseline, propose


class CoverageBaselineTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.row = {"file": "example.js", "contentId": "a" * 64, "name": "solve",
                    "kind": "function", "line": 5, "evidence": ["browser"]}

    def write(self, name, value):
        path = self.root / name
        path.write_text(json.dumps(value))
        return path

    def report(self, name, commit, rows):
        return self.write(name, {"commit": commit, "functions": rows, "errors": []})

    def test_lost_execution_fails_with_the_surviving_source_location(self):
        base = self.report("prior", "b" * 40, [self.row, self.row])
        approved = self.write("baseline", propose([base]))
        missing = {**self.row, "line": 19, "evidence": []}
        result, errors = compare_baseline(approved, [self.row, missing])
        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["requiredUnchanged"], 2)
        self.assertIn("example.js:19", errors[0])
        result, errors = compare_baseline(approved, [self.row])
        self.assertEqual(errors, [])
        self.assertEqual(result["removedOrModified"], 1)

    def test_reference_requires_agreement_and_a_common_revision(self):
        both = self.report("both", "b" * 40, [self.row, self.row])
        one = self.report("one", "b" * 40, [self.row, {**self.row, "evidence": []}])
        self.assertEqual(propose([both, one])["functions"]["example.js"][self.row["contentId"]], 1)
        another = self.report("other", "c" * 40, [self.row, self.row])
        with self.assertRaises(ValueError):
            propose([both, another])
