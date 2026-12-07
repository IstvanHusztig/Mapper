"""Tests of tools/passage_port_check.py on made-up folders; no recorded data, no mapper runs."""
import csv
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import passage_port_check as pp


def write(path, head, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def folders(root, direction_y=0.9966820109360038, x_full=0.18512, node_z=0.25):
    """a Python stations folder (3 decimals, repr where the Python writes repr) and a replay folder (every digit)"""
    py, cpp = root / "py", root / "cpp"
    write(py / "stretches.csv", ["stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"],
          [[0, "36.26817176", "195.38824073", "0.08139391301911558", "0.9966820109360038", 400, "placement_0.csv"]])
    write(cpp / "passage_stretches.csv", ["stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"],
          [[0, "36.26817176", "195.38824073", "0.08139391301911558", repr(direction_y), 400, "passage_placement_0.csv"]])
    write(py / "faces_0.csv", ["t", "d", "kind", "n", "across", "vertical", "mad"], [["31.25", "-3.926", "near", 40, "1.21", "2.03", "0.012"]])
    write(cpp / "passage_faces_0.csv", ["t", "d", "kind", "n", "across", "vertical", "mad"],
          [["31.25", "-3.92612", "near", 40, "1.2111", "2.0298", "0.01204"]])
    write(py / "ties_0.csv", ["ta", "tb", "shift", "sigma"], [["31.25", "31.75", "0.512", "0.030"]])
    write(cpp / "passage_ties_0.csv", ["ta", "tb", "shift", "sigma"], [["31.25", "31.75", "0.51171", "0.03"]])
    write(py / "placement_0.csv", ["t", "x", "sigma", "odometry", "kind"], [["31.23", "0.185", "0.001", "0.185", "walk"]])
    write(cpp / "passage_placement_0.csv", ["t", "x", "sigma", "odometry", "kind"], [["31.229999", repr(x_full), "0.00100004", "0.1849", "walk"]])
    write(cpp / "passage_joins_0.csv", ["view", "to_view", "shift", "faces", "rms", "one_closing_wall", "predicted", "sigma"],
          [[40, 36, "-2.3311", 5, "0.02", "no", "-2.37", "0.11"]])
    (py.parent / "py.log").write_text("stretch 0: windows 99-540 (36.3-195.4 s, 400 weak), weak axis +0.0685 +0.9977\n"
                                      "    join view 40 to 36: shift -2.33 m, 5 faces, rms 0.020 m; next best none\n", encoding="utf-8")
    t = py / "trajectory"
    t.mkdir()
    (t / "trajectory_lio_0.csv").write_text("header\n1 1 0 0 0.5 0 1 0 -1.25 0 0 1 0.25 2 0 0 0\n")
    write(cpp / "passage_stations_nodes.csv", ["node", "t", "x", "y", "z"], [[0, "0.001", "0.5", "-1.25", repr(node_z)]])
    return py, cpp


class Stations(unittest.TestCase):
    def test_equal_within_the_printing_holds(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d))
            rep = pp.check_stations(py, cpp, Path(d) / "py.log")
            self.assertEqual(rep.failed, [], rep.lines)
            self.assertTrue(any(x.startswith("joins 0") for x in rep.lines))
            self.assertTrue(any(x.startswith("node positions") for x in rep.lines))

    def test_a_direction_off_by_more_than_1e_9_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d), direction_y=0.9966820109360038 + 2e-9)
            self.assertIn("directions", pp.check_stations(py, cpp).failed)

    def test_a_placement_beyond_its_printing_and_1e_6_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d), x_full=0.185 + 5e-4 + 2e-6)
            self.assertIn("placement 0", pp.check_stations(py, cpp).failed)
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d), x_full=0.185 + 5e-4 + 0.5e-6)
            self.assertNotIn("placement 0", pp.check_stations(py, cpp).failed)

    def test_a_node_position_off_by_2e_6_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d), node_z=0.25 + 2e-6)
            self.assertIn("node positions", pp.check_stations(py, cpp).failed)

    def test_a_missing_face_row_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d))
            write(cpp / "passage_faces_0.csv", ["t", "d", "kind", "n", "across", "vertical", "mad"], [])
            self.assertIn("faces 0", pp.check_stations(py, cpp).failed)

    def test_a_missing_log_or_trajectory_is_not_checked_and_fails_unless_allowed(self):
        import io
        import shutil
        from contextlib import redirect_stdout
        with tempfile.TemporaryDirectory() as d:
            py, cpp = folders(Path(d))
            shutil.rmtree(py / "trajectory")
            rep = pp.check_stations(py, cpp, Path(d) / "no.log")
            self.assertEqual(rep.failed, [], rep.lines)
            self.assertEqual(rep.unchecked, ["stretches' windows", "joins", "node positions"], rep.lines)
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(rep.print(), 1)
                self.assertEqual(rep.print(allow_not_checked=True), 0)
            self.assertIn("NOT CHECKED", out.getvalue())
            # with both logs and the trajectory every item is checked
            log = Path(d) / "py.log"
            (py / "trajectory").mkdir()
            (py / "trajectory" / "trajectory_lio_0.csv").write_text("header\n1 1 0 0 0.5 0 1 0 -1.25 0 0 1 0.25 2 0 0 0\n")
            rep = pp.check_stations(py, cpp, log, log)
            self.assertEqual((rep.failed, rep.unchecked), ([], []), rep.lines)


class Portions(unittest.TestCase):
    def rows(self, t0="16.26817176", reason="to be fitted"):
        return [dict(portion="1", range_t0=t0, range_t1="215.38824073", stretches="0", to_fit="yes", reason=reason)]

    def test_equal_lists_hold_and_a_range_off_by_more_than_1e_9_differs(self):
        py = [dict(n=1, range=[16.26817176, 215.38824073], stretches=[0], to_fit=True, reason="to be fitted")]
        rep = pp.Report()
        pp.compare_portions(rep, py, self.rows())
        self.assertEqual(rep.failed, [])
        rep = pp.Report()
        pp.compare_portions(rep, py, self.rows(t0="16.268171762"))
        self.assertEqual(rep.failed, ["portions"])

    def test_another_reason_differs(self):
        py = [dict(n=1, range=[16.26817176, 215.38824073], stretches=[0], to_fit=True, reason="to be fitted")]
        rep = pp.Report()
        pp.compare_portions(rep, py, self.rows(reason="one pass: not fitted"))
        self.assertEqual(rep.failed, ["portions"])


if __name__ == "__main__":
    unittest.main()
