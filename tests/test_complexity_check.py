"""Tests of tools/complexity_check.py on made-up C++ sources; no repository state, build or run needed."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import complexity_check as cc

LIMITS = {"ccn": 3, "nloc": 100, "params": 8}


def function(name, branches):
    """A C++ function with this many if statements: complexity 1 + branches."""
    body = "".join(f"    if (x == {k}) return {k};\n" for k in range(branches))
    return f"int {name}(int x)\n{{\n{body}    return 0;\n}}\n"


def names(rows):
    return [row[0] for row in rows]


class ComplexityCheck(unittest.TestCase):
    def test_measures_complexity(self):
        m = cc.measure("a.cpp", function("f", 4))
        self.assertEqual(len(m), 1)
        self.assertEqual(next(iter(m.values()))["ccn"], 5)

    def test_new_function_over_the_limit_fails_within_passes(self):
        before = cc.measure("a.cpp", "")
        after = cc.measure("a.cpp", function("small", 1) + function("big", 5))
        failures, kept, improved = cc.compare(before, after, LIMITS)
        self.assertEqual(len(failures), 1)
        self.assertIn("big", failures[0][0])
        self.assertIn("new", failures[0][2])
        self.assertEqual(kept, [])

    def test_old_function_over_the_limit_fails_only_when_made_worse(self):
        before = cc.measure("a.cpp", function("big", 5))
        same = cc.compare(before, cc.measure("a.cpp", function("big", 5)), LIMITS)
        self.assertEqual(same[0], [])
        self.assertEqual(len(same[1]), 1)  # kept, listed
        worse = cc.compare(before, cc.measure("a.cpp", function("big", 6)), LIMITS)
        self.assertEqual(len(worse[0]), 1)
        self.assertIn("complexity 6 -> 7", worse[0][0][2])
        better = cc.compare(before, cc.measure("a.cpp", function("big", 4)), LIMITS)
        self.assertEqual(better[0], [])  # still over, but not worse
        within = cc.compare(before, cc.measure("a.cpp", function("big", 1)), LIMITS)
        self.assertEqual((within[0], within[1], len(within[2])), ([], [], 1))  # brought within: named

    def test_too_many_parameters(self):
        source = "int many(int a, int b, int c, int d, int e, int f, int g, int h, int i) { return a; }\n"
        failures, _, _ = cc.compare({}, cc.measure("a.cpp", source), LIMITS)
        self.assertEqual(len(failures), 1)
        self.assertIn("parameters 9 > 8", failures[0][2])


if __name__ == "__main__":
    unittest.main()
