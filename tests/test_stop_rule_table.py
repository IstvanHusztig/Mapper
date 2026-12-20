"""tools/stop_rule_table.py on tables with known answers."""
import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import stop_rule_table as t

HEADER = "window,iteration,duration_s,step_m,step_rad,step_mps,to_go_m,to_go_rad,to_go_mps,to_go_along_m,lm_factor,delta\n"


class StopRuleTable(unittest.TestCase):
    def file(self, text):
        f = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, encoding="utf-8")
        f.write(text)
        f.close()
        self.addCleanup(os.unlink, f.name)
        return f.name

    def test_two_small_steps_in_a_row(self):
        rows = [(s, 0, 0) for s in (1.0, 0.1, 1.0, 0.1, 0.1, 0.1)]
        self.assertEqual(t.stop_index(rows, 0.5), 4)
        self.assertIsNone(t.stop_index(rows, 0.1))

    def test_turn_velocity_and_a_step_not_applied_count(self):
        w = t.read_windows(self.file(HEADER + "1,1,0.5,0.001,0.002,0,0,0,0.1,0,1,1\n1,2,0.5,,,,0.003,0,0,-0.002,1,1\n"))
        self.assertAlmostEqual(w[1][0][0], 0.02)  # 0.002 rad at 10 m
        self.assertAlmostEqual(w[1][0][1], 0.05)  # 0.1 m/s over 0.5 s
        self.assertEqual(w[1][1], (float("inf"), 0.003, -0.002))

    def test_row_counts_and_signed_sum(self):
        # each settles at iteration 2 with 1 mm to go; window 3 the other way; window 4 never settles
        windows = {w: [(1e-6, 2e-3, 0), (1e-6, 1e-3, s * 1e-3), (1e-6, 0, 0)] for w, s in ((1, 1), (2, 1), (3, -1))}
        windows[4] = [(1.0, 1.0, 0), (1.0, 1.0, 0), (1.0, 0.0, 0)]
        r = t.row_of(windows, 1e-5, [[1, 2], [3]])
        self.assertEqual((r["never"], r["p95"], r["mean"]), (1, 3, 9 / 4))
        self.assertAlmostEqual(r["largest_mm"], 1.0)
        self.assertAlmostEqual(r["weak_mm"], 2.0)

    def test_weak_runs(self):
        path = self.file("window,information_ratio\n1,0.5\n2,0.01\n3,0.02\n4,0.5\n5,0.01\n")
        self.assertEqual(t.weak_runs(path, 0.05), [[2, 3], [5]])

    def test_main(self):
        table = self.file(HEADER + "1,1,0.5,0,0,0,0,0,0,0,1,1\n1,2,0.5,0,0,0,0,0,0,0,1,1\n")
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(t.main([table]), 0)
        self.assertIn("NOT MEASURED", out.getvalue())
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(t.main([self.file(HEADER)]), 1)


if __name__ == "__main__":
    unittest.main()
