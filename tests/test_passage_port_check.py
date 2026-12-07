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


LEVEL_HEAD = ["level", "voxel", "gate", "groups", "patches", "raw", "confirmed", "regated", "pairs", "within_pass", "visit_vertical",
              "visit_along", "visit_sideways", "visit_no_axis", "seconds"]
PATCH_HEAD = ["block", "ix", "iy", "iz", "cx", "cy", "cz", "nx", "ny", "nz", "sn", "spread", "cnt", "tm", "sx", "sy", "sz"]
PAIR_HEAD = ["a_block", "a_ix", "a_iy", "a_iz", "b_block", "b_ix", "b_iy", "b_iz", "d", "dt", "nx", "ny", "nz", "var", "weight", "sep", "axis"]


def pair_tables(folder, weight="40000.0", extra_pair=False, seconds="1.0"):
    """one level: two patches on a floor 20 s apart and their pair; extra_pair: a second pair the other side lacks"""
    p1 = [0, 1, 2, 0, "0.15", "0.25", "0.07", "0.0", "0.0", "1.0", "0.002", "0.04", "30.0", "0.1", "0.2", "0.3", "1.5"]
    p2 = [100, 1, 2, 0, "0.15", "0.25", "0.08", "0.0", "0.0", "1.0", "0.002", "0.04", "30.0", "20.1", "0.2", "0.3", "1.5"]
    p3 = [101, 1, 2, 0, "0.15", "0.25", "0.075", "0.0", "0.0", "1.0", "0.002", "0.04", "30.0", "20.3", "0.2", "0.3", "1.5"]
    pairs = [[0, 1, 2, 0, 100, 1, 2, 0, "0.01", "20.0", "0.0", "0.0", "1.0", "1e-05", weight, 1, 0]]
    if extra_pair:
        pairs.append([0, 1, 2, 0, 101, 1, 2, 0, "0.005", "20.2", "0.0", "0.0", "1.0", "1e-05", weight, 1, 0])
    n = len(pairs)
    write(folder / "passage_levels_p1.csv", LEVEL_HEAD, [[1, "0.6", "1.5", 3, 3, n, n, 0, n, 0, n, 0, 0, 0, seconds]])
    write(folder / "passage_patches_p1_l1_0.csv", PATCH_HEAD, [p1, p2, p3])
    write(folder / "passage_pairs_p1_l1_0.csv", PAIR_HEAD, pairs)
    write(folder / "passage_held_p1_l1.csv", ["knot", "t"] + [f"{k}{i}{j}" for k in "rt" for i in range(3) for j in range(3)],
          [[0, "0.0"] + ["1.0" if i == j else "0.0" for i in range(3) for j in range(3)] + ["0.0"] * 8 + ["1.0"]])


class Pairs(unittest.TestCase):
    def test_equal_tables_hold_and_a_weight_off_by_more_than_1e_9_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py", Path(d) / "cpp"
            pair_tables(py)
            pair_tables(cpp, seconds="0.3")
            rep = pp.check_pairs(py, cpp)
            self.assertEqual((rep.failed, rep.unchecked), ([], []), rep.lines)
            pair_tables(cpp, weight=repr(40000.0 * (1 + 2e-9)))
            self.assertEqual(pp.check_pairs(py, cpp).failed, ["level 1 pairs"])

    def test_a_pair_only_one_side_has_is_listed_with_the_gate_that_decided_it(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py", Path(d) / "cpp"
            pair_tables(py, extra_pair=True)
            pair_tables(cpp)
            rep = pp.check_pairs(py, cpp)
            self.assertIn("level 1 counts", rep.failed)
            self.assertIn("level 1 pairs", rep.failed)
            listed = [x for x in rep.lines if "pair only in the Python" in x]
            self.assertEqual(len(listed), 1, rep.lines)
            # both patches are patches on the other side too: the gate nearest to deciding it is named with its margin
            self.assertRegex(listed[0], r"\(0, 1, 2, 0\) -> \(101, 1, 2, 0\): .* [+-]\d")

    def test_missing_tables_are_not_checked(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py", Path(d) / "cpp"
            pair_tables(py)
            pair_tables(cpp)
            (cpp / "passage_pairs_p1_l1_0.csv").unlink()
            rep = pp.check_pairs(py, cpp)
            self.assertEqual(rep.unchecked, ["level 1 patches and pairs"])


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


def update_file(path, step_scale=1.0, gyro_matrix=1.0, extra_pair=False):
    """a made-up one-update file in the names of revisit_fit.py's UpdateExport: 2 knots, 12 unknowns"""
    import numpy as np
    import scipy.sparse as sp
    import revisit_fit as rf
    K, n = 2, 12
    a = {"level": np.array([5], np.int64), "iteration": np.array([1], np.int64), "seconds": np.array([1.0]),
         "knot_ids": np.array([10, 11], np.int64), "theta": np.zeros((K, 3)), "u": np.full((K, 3), 0.1), "bias": np.zeros((0, 3)),
         "offset": np.full(3, np.nan), "gauge": np.array([0], np.int64), "factor_before": np.array([1.0]), "last_dir": np.zeros(0),
         "n_unknown": np.array([n], np.int64), "gyro": np.zeros((3, 3)), "acc": np.ones((3, 3))}
    pairs = [[1, 2, 3, 4], [5, 6, 7, 8]] + ([[9, 9, 9, 9]] if extra_pair else [])
    a.update(pair_a=np.array(pairs, np.int32), pair_b=np.array(pairs, np.int32) + 1, pair_d=np.full(len(pairs), 0.02),
             pair_weight=np.full(len(pairs), 100.0), outside=np.zeros((0, 2), np.int64))
    for i in range(6):
        M = sp.csr_matrix(np.eye(n) * (gyro_matrix if i == 1 else 1.0) * (i + 1))
        a.update({f"source{i}_indptr": M.indptr.astype(np.int64), f"source{i}_indices": M.indices.astype(np.int64),
                  f"source{i}_data": M.data, f"source{i}_gradient": np.full(n, 0.5), f"source{i}_cost": np.array([3.0])})
    step = np.full(n, 0.01) * step_scale
    a.update(delta=step * 2, div=np.full(K, 2.0), factor=np.array([1.0]), step=step)
    rf.write_state_file(path, a)


class Update(unittest.TestCase):
    def test_equal_files_hold_and_a_step_off_by_2e_6_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py.bin", Path(d) / "cpp.bin"
            update_file(py)
            update_file(cpp)
            rep = pp.check_update(py, cpp)
            self.assertEqual(rep.failed, [], rep.lines)
            update_file(cpp, step_scale=1.0002)
            self.assertEqual(pp.check_update(py, cpp).failed, ["5.1 applied step"])

    def test_a_source_off_by_more_than_1e_9_differs(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py.bin", Path(d) / "cpp.bin"
            update_file(py)
            update_file(cpp, gyro_matrix=1.0 + 2e-9)
            self.assertEqual(pp.check_update(py, cpp).failed, ["5.1 gyro"])

    def test_a_pair_only_one_side_has_is_listed_with_its_distance_to_the_gate(self):
        with tempfile.TemporaryDirectory() as d:
            py, cpp = Path(d) / "py.bin", Path(d) / "cpp.bin"
            update_file(py, extra_pair=True)
            update_file(cpp)
            rep = pp.check_update(py, cpp)
            self.assertIn("5.1 pairs", rep.failed)
            listed = [x for x in rep.lines if "pair only in the Python" in x]
            self.assertEqual(len(listed), 1, rep.lines)
            self.assertIn("+0.08 m inside the gate of 0.1 m", listed[0])


if __name__ == "__main__":
    unittest.main()
