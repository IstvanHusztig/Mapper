"""Tests of tools/passage_check_rec9.py (change passage-chain-tool task 1.3) on made-up clouds: no recorded data.

python -B -m unittest tests.test_passage_check_rec9 -v

The made-up corridor is recording 9's shape: a straight passage along recording 9's stretch direction, walked out to
38 m (12-136.8 s) and back (to 223 s) with a rest at each end; walls 0.8 m either side, a recess 0.2 m deep at
27.5-29.5 m (1.0-1.5 m up, left), stair flights at 3.0, 20.2 and 31.8 m (four treads 0.2 m apart), a floor and a
ceiling. Each subcommand's entry point is run on it; a bent walk is refused unless forced. The yardstick along per
moment keeps the experiment's known-answer cases (rec9/test_along_moments.py; about 50 s)."""
import contextlib
import csv
import io
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import laspy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import passage_check_rec9 as pr  # noqa: E402

D = pr.PASS_D / np.linalg.norm(pr.PASS_D)
L = np.array([-D[1], D[0]])
TURN = 136.8
RECESS = (27.5, 29.5)


def along_of(t):
    """the walk along the passage [m]: rest, out to 38 m, back, rest"""
    out = np.clip((t - 12.0) / (TURN - 12.0), 0, 1) * 38.0
    back = np.clip((t - TURN) / (223.0 - TURN), 0, 1) * 38.0
    return out - back


def tread(a, x0):
    return -0.2 + 0.2 * np.floor((a - x0 + 1.2) / 0.6)


def write_trajectory(folder, t, xy, z=None):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    z = np.zeros(len(t)) if z is None else z
    with open(folder / "trajectory_lio_0.csv", "w") as f:
        f.write("timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23\n")
        for k in range(len(t)):
            f.write(f"{int(round(t[k] * 1e9))} 1 0 0 {xy[k, 0]:.17g} 0 1 0 {xy[k, 1]:.17g} 0 0 1 {z[k]:.17g}\n")
    (folder / "session_poses.mrp").write_text("1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n")
    return folder


def corridor_walk():
    t = np.round(np.arange(0.0, 232.0, 0.1), 3)
    s = along_of(t)
    w = 0.03 * np.sin(0.5 * t)
    return t, s[:, None] * D + w[:, None] * L


def corridor_cloud(path, seed=5, back_shift_across=0.0):
    """the returns of the made-up corridor, each stamped just after its node (every 0.5 s); `back_shift_across` moves
    the return pass's returns sideways (a doubled wall)"""
    rng = np.random.default_rng(seed)
    parts = []
    for tn in np.arange(0.0, 232.0, 0.5):
        s = float(along_of(np.array([tn]))[0])

        def take(n, c, z, a):
            stamp = tn + rng.uniform(0.0, 0.4, n)
            parts.append(np.column_stack([a, c + (back_shift_across if tn >= TURN else 0.0), z, stamp]))
        for side in (1, -1):
            a = s + rng.uniform(-3, 3, 400)
            z = rng.uniform(-1.3, 2.0, 400)
            c = side * 0.8 + rng.normal(0, 0.003, 400)
            if side == 1:
                c[(a > RECESS[0]) & (a < RECESS[1]) & (z > 1.0) & (z < 1.5)] += 0.2
            take(400, c, z, a)
        a = s + rng.uniform(-3, 3, 200)
        take(200, rng.uniform(-0.8, 0.8, 200), -1.3 + rng.normal(0, 0.003, 200), a)
        a = s + rng.uniform(-3, 3, 100)
        take(100, rng.uniform(-0.8, 0.8, 100), 2.0 + rng.normal(0, 0.003, 100), a)
        for x0 in pr.STAIRS:
            if abs(s - x0) < 4.0:
                a = rng.uniform(x0 - 1.2, x0 + 1.2, 300)
                take(300, rng.uniform(-0.4, 0.4, 300), tread(a, x0) + rng.normal(0, 0.003, 300), a)
    P = np.concatenate(parts)
    xy = P[:, :1] * D + P[:, 1:2] * L
    h = laspy.LasHeader(point_format=1, version="1.2")
    h.scales = np.array([0.0001, 0.0001, 0.0001])
    h.offsets = np.array([0.0, 0.0, 0.0])
    las = laspy.LasData(h)
    las.x, las.y, las.z = xy[:, 0], xy[:, 1], P[:, 2]
    las.gps_time = P[:, 3] * 1e9
    las.write(str(path))
    return path


def card_placement():
    """the stations' placement grid of the made-up walk: (t, kind, x along)"""
    grid = np.round(np.arange(0.0, 232.0, 0.1), 2)
    kind = np.where((grid < 12) | (grid > 223), "rest", "walk")
    return grid, kind, along_of(grid)


def card_v(t_end):
    """report card input (as card_load gives it) of the made-up walk ending at t_end, frame along x, with only floor
    returns, all at one place along (one 0.25 m bin: too few for a slope), during the first flat on the way out"""
    t = np.round(np.arange(0.0, t_end, 0.1), 3)
    p = np.zeros((len(t), 3))
    p[:, 0] = along_of(t)
    n = 2000
    tp = np.linspace(12.0 + 5.0 / 38.0 * (TURN - 12.0), 12.0 + 18.0 / 38.0 * (TURN - 12.0), n)
    a = np.full(n, 10.0)
    z = np.full(n, -1.3)
    return dict(t=t, R=np.tile(np.eye(3), (len(t), 1, 1)), p=p, o=np.zeros(3), D=np.array([1.0, 0.0]), L=np.array([0.0, 1.0]),
                x=a.copy(), y=np.zeros(n), z=z, tp=tp, a=a, c=np.zeros(n), sa=a.copy(), sz=np.zeros(n))


def quiet(fn, *a, **k):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        r = fn(*a, **k)
    return r, out.getvalue()


def setUpModule():
    global TMP, REF, CLOUD, SHIFTED_CLOUD, BENT, BACK_MOVED
    TMP = Path(tempfile.mkdtemp(prefix="passage_check_rec9_"))
    t, xy = corridor_walk()
    REF = write_trajectory(TMP / "ref", t, xy)
    moved = xy + np.where(t >= TURN, 0.2, 0.0)[:, None] * D   # the return pass placed 0.2 m farther along
    BACK_MOVED = write_trajectory(TMP / "back_moved", t, moved)
    s = np.clip(t - 5.0, 0, 40.0)
    BENT = write_trajectory(TMP / "bent", t, np.column_stack([np.minimum(s, 20.0), np.maximum(s - 20.0, 0.0)]))
    CLOUD = corridor_cloud(TMP / "corridor.laz")
    SHIFTED_CLOUD = corridor_cloud(TMP / "doubled.laz", back_shift_across=0.10)


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


class StraightAxis(unittest.TestCase):
    def test_the_made_up_corridor_is_within_the_limit_and_the_bent_walk_beyond(self):
        dep = pr.walk_departure(pr.cft.load(str(REF)))
        self.assertLess(dep["p90_m"], 0.05)
        self.assertAlmostEqual(dep["length_m"], 38.0, delta=0.1)
        bent = pr.walk_departure(pr.cft.load(str(BENT)))
        self.assertGreater(bent["p90_m"], pr.STRAIGHT_LIMIT_M)

    def test_a_start_rest_beside_the_walked_line_is_not_a_departure(self):
        """R15: the departure is measured from the walked line, not from the sensor's place at 5 s"""
        t, xy = corridor_walk()
        aside = xy + np.where(t < 12.0, 0.6, 0.0)[:, None] * L   # the first 12 s (the rest) 0.6 m beside the line
        dep = pr.walk_departure(pr.cft.load(str(write_trajectory(TMP / "rest_aside", t, aside))))
        self.assertLessEqual(dep["p90_m"], pr.STRAIGHT_LIMIT_M)
        self.assertLess(dep["p90_m"], 0.05)
        bent = pr.walk_departure(pr.cft.load(str(BENT)))
        self.assertGreater(bent["p90_m"], pr.STRAIGHT_LIMIT_M)

    def test_every_subcommand_refuses_the_bent_walk_before_reading_a_cloud(self):
        missing = str(TMP / "no_such.laz")
        for args in (["wall-shape", BENT, TMP / "x", f"a={missing}"],
                     ["along-moments", BENT, TMP / "x", f"a={missing}"],
                     ["four-places", TMP / "x.png", f"a={missing},{BENT}"],
                     ["stairs-sections", TMP / "x.png", f"a={missing},{BENT}"],
                     ["report-card", TMP / "none.csv", TMP / "x.txt", f"a={BENT},{missing}"],
                     ["fixed-places", "freeze", TMP / "x.npz", missing, BENT]):
            if args[0] == "report-card":
                (TMP / "none.csv").write_text("t,kind,x\n0,rest,0\n")
            with self.subTest(args[0]):
                with self.assertRaises(SystemExit) as cm:
                    quiet(pr.main, [str(x) for x in args])
                self.assertIn("beyond 0.5 m", str(cm.exception))
                self.assertIn("--force", str(cm.exception))

    def test_forced_the_measure_runs_and_says_its_numbers_do_not_hold(self):
        _, out = quiet(pr.require_straight, BENT, True, "test")
        self.assertIn("measured because forced", out)

    def test_axis_prints_the_departure(self):
        _, out = quiet(pr.main, ["axis", str(REF), str(BENT)])
        self.assertIn("within 0.5 m", out)
        self.assertIn("BEYOND 0.5 m", out)


class Measures(unittest.TestCase):
    def test_wall_shape_reads_a_straight_corridor_and_a_doubled_wall(self):
        res, out = quiet(pr.wall_shape, str(REF), TMP / "walls", [("straight", CLOUD), ("doubled", SHIFTED_CLOUD)])
        self.assertTrue((TMP / "walls.png").exists())
        for p in ("walk to the far end", "return"):
            self.assertLess(res["straight"][p]["rms_cm"], 2.0)   # the recess shows as one wall's jump (up to 10 cm in its bins)
            self.assertAlmostEqual(res["straight"][p]["width_cm"], 160.0, delta=2.0)
        straight = out.split("== doubled")[0]
        for line in straight.splitlines():
            if "centre line against a straight line" in line:
                largest, at = line.split("largest ")[1].split(" cm at ")
                if float(largest) > 1.0:   # only the recess departs from the straight line
                    self.assertTrue(RECESS[0] - 0.5 < float(at.split()[0]) < RECESS[1] + 0.5, line)
            if "centre line minus the straight line per 4 m" in line:
                self.assertTrue(all(abs(float(x.split(":")[1])) < 0.5 for x in line.split("[cm]: ")[1].split()), line)
        doubled = out.split("== doubled")[1]
        for wall in ("left", "right"):   # the return's returns moved 10 cm sideways: both walls, 10 cm (1 cm mode bins)
            median = float(doubled.split(f"return minus walk, {wall} wall across [cm]: median ")[1].split(",")[0])
            self.assertAlmostEqual(median, 10.0, delta=0.5)

    def test_fixed_places_reads_a_pass_moved_along_on_the_same_returns(self):
        frozen = TMP / "frozen.npz"
        _, out = quiet(pr.main, ["fixed-places", "freeze", str(frozen), str(CLOUD), str(REF)])
        self.assertIn("recess back wall", out)
        for x0 in pr.STAIRS:
            self.assertIn(f"stair {x0:g} tread", out)
        rows, out = quiet(pr.measure, str(frozen), [("ref", str(REF)), ("moved", str(BACK_MOVED))], str(TMP / "fixed.csv"))
        rec = {(r["trajectory"], r["pass_"]): r for r in rows if r["place"] == "recess back wall"}
        self.assertAlmostEqual(0.5 * (rec[("ref", "out")]["along_p10"] + rec[("ref", "out")]["along_p90"]), 28.5, delta=0.1)
        self.assertAlmostEqual(rec[("ref", "out")]["side_median"] - rec[("ref", "back")]["side_median"], 0.0, delta=0.01)
        self.assertAlmostEqual(rec[("moved", "back")]["moved_along"], 0.2, delta=1e-6)
        self.assertAlmostEqual(rec[("moved", "out")]["moved_along"], 0.0, delta=1e-6)
        self.assertTrue((TMP / "fixed.csv").exists())

    def test_four_places_finds_the_recess_on_both_passes(self):
        res, _ = quiet(pr.four_places, str(TMP / "four.png"), [("corridor", str(CLOUD), str(REF))])
        self.assertTrue((TMP / "four.png").exists())
        rec = [x for x in res["corridor"] if x.startswith("recess")]
        self.assertEqual(len(rec), 2)
        for x in rec:
            lo, hi = (float(v) for v in x.split()[2].split("-"))
            self.assertGreater(lo, RECESS[0] - 0.05)
            self.assertLess(hi, RECESS[1] + 0.05)

    def test_stairs_sections_sees_each_flight_on_both_passes(self):
        res, _ = quiet(pr.stairs_sections, str(TMP / "stairs.png"), [("corridor", str(CLOUD), str(REF))])
        self.assertTrue((TMP / "stairs.png").exists())
        for x0, _ in pr.STAIR_TREADS:
            for p in ("way out", "way back"):
                self.assertGreater(res[("corridor", x0, p)], 1000)

    def test_the_report_card_reads_the_made_up_walk(self):
        t = np.round(np.arange(0.0, 232.0, 0.1), 2)
        placement = TMP / "placement_0.csv"
        with open(placement, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "kind", "x"])
            for tt, s in zip(t, along_of(t)):
                w.writerow([f"{tt:.2f}", "rest" if tt < 12 or tt > 223 else "walk", f"{s:.3f}"])
        cards, _ = quiet(pr.report_card, str(placement), str(TMP / "card.txt"), [("corridor", str(REF), str(CLOUD))])
        rows = {r[0]: r for r in cards["corridor"]}
        travel = 38.0 / (TURN - 12.0) * 9.0
        self.assertEqual(rows["travel 34.75-43.75 s (ref +5.41)"][1], f"{travel:+.2f} m")
        self.assertEqual(rows["walk: backwards while walking"][2], "pass")
        self.assertEqual(rows["walk: faster than 2 m/s"][2], "pass")
        self.assertEqual(rows["walls: angle spread over 10 s slices"][2], "pass")
        self.assertEqual(rows["floor 5-18 m out"][2], "pass")
        self.assertIn("Recording 9's report card", (TMP / "card.txt").read_text(encoding="utf-8"))

    def test_the_report_card_reads_missing_data_as_not_measured(self):
        """R19: no wall returns (the existing path), too few floor bins and an all-NaN stair profile read NOT MEASURED,
        not FAIL; a trajectory shorter than 225 s does not raise and its end pose reads NOT MEASURED"""
        grid, kind, st_x = card_placement()
        for t_end in (232.0, 200.0):
            with self.subTest(t_end=t_end):
                rows = {r[0]: r for r in pr.card("made-up", card_v(t_end), grid, kind, st_x)}
                self.assertEqual(rows["walls: angle spread over 10 s slices"][2], "-")
                self.assertIn("NOT MEASURED", rows["walls: angle spread over 10 s slices"][1])
                self.assertEqual(rows["floor 5-18 m out"][2], "-", rows["floor 5-18 m out"])
                self.assertIn("NOT MEASURED", rows["floor 5-18 m out"][1])
                for x0 in pr.CARD_STAIRS:
                    r = rows[f"stairs near {x0:g} m"]
                    self.assertEqual(r[2], "-", r)
                    self.assertIn("NOT MEASURED", r[1])
                self.assertNotIn("FAIL", [r[2] for r in rows.values() if "NOT MEASURED" in r[1]])
                end = rows["end pose"]
                if t_end < 225.0:
                    self.assertEqual(end[2], "-")
                    self.assertIn("NOT MEASURED", end[1])
                else:
                    self.assertIn(end[2], ("pass", "FAIL"))

    def test_along_moments_writes_its_table_and_leaves_smooth_walls_unjudged(self):
        res, out = quiet(pr.along_moments, str(REF), TMP / "along", [("corridor", str(CLOUD))])
        self.assertTrue((TMP / "along.csv").exists() and (TMP / "along.png").exists())
        off = [r for r in res["corridor"] if r["verdict"] == "off"]
        # the made-up stairs repeat exactly every 0.6 m (a known weakness: a repeating pattern); nowhere else is a moment off
        self.assertTrue(all(min(abs(r["along_m"] - x0) for x0 in pr.STAIRS) < 2.0 for r in off), [(r["t0"], r["along_m"], r["d_m"]) for r in off])
        self.assertGreater(sum(r["verdict"] == "agrees" for r in res["corridor"]), 0)
        self.assertIn("corridor: of", out)


# ---------------------------------------------------------------- the yardstick along per moment: the experiment's cases

MTURN = 40.0


def moments_corridor(proud, seed=1, slide=None):
    """proud(a, z, side) -> how far the wall's surface stands in [m]; slide = (t0, t1, shift_m)"""
    rng = np.random.default_rng(seed)
    rows = []
    for step in range(800):
        t = step * 0.1
        s = 0.5 * t if t < MTURN else 20.0 - 0.5 * (t - MTURN)
        for side in (1, -1):
            a = s + rng.uniform(-1.5, 1.5, 1000)
            z = rng.uniform(0.8, 1.8, 1000)
            c = side * (0.6 - proud(a, z, side) + rng.normal(0, 0.003, 1000))
            rows.append(np.column_stack([a, c, z, np.full(1000, t + 0.05)]))
    P = np.concatenate(rows)
    if slide:
        m = (P[:, 3] >= slide[0]) & (P[:, 3] < slide[1])
        P[m, 0] += slide[2]
    return P


def scattered(seed=7, n=45):
    rng = np.random.default_rng(seed)
    box = [(rng.uniform(-1, 21), rng.uniform(0.9, 1.6), rng.uniform(0.08, 0.3), rng.uniform(0.08, 0.2), rng.choice((1, -1))) for _ in range(n)]

    def proud(a, z, side):
        out = np.zeros(len(a))
        for a0, z0, la, lz, sd in box:
            if sd == side:
                out[(a >= a0) & (a < a0 + la) & (z >= z0) & (z < z0 + lz)] = 0.05
        return out
    return proud


def repeating(a, z, side):
    return np.where((np.mod(a, 0.5) < 0.12) & (z > 1.0) & (z < 1.6), 0.05, 0.0)


def smooth(a, z, side):
    return np.zeros(len(a))


def inside(rows, t0, t1):
    return [r for r in rows if r["t0"] >= t0 and r["t1"] <= t1]


def outside(rows, t0, t1, margin=1.0):
    return [r for r in rows if r["t1"] <= t0 - margin or r["t0"] >= t1 + margin]


class Moments(unittest.TestCase):
    def test_a_clean_corridor_has_no_moment_off(self):
        rows = pr.moments(moments_corridor(scattered()), MTURN)
        self.assertEqual(sum(r["verdict"] == "off" for r in rows), 0)
        self.assertGreater(np.mean([r["verdict"] == "agrees" for r in rows]), 0.6)
        self.assertLess(max(abs(r["d_m"]) for r in rows if r["verdict"] == "agrees"), 0.05)

    def test_a_slide_of_three_seconds_is_read_with_its_size_and_only_there(self):
        rows = pr.moments(moments_corridor(scattered(), slide=(12.0, 15.0, 0.40)), MTURN)
        hit = inside(rows, 12.0, 15.0)
        self.assertTrue(hit)
        self.assertTrue(any(r["verdict"] == "off" for r in hit))
        for r in hit:
            self.assertNotEqual(r["verdict"], "agrees")
            if r["verdict"] == "off":
                self.assertAlmostEqual(r["d_m"], 0.40, delta=0.04)
        self.assertEqual(sum(r["verdict"] == "off" for r in outside(rows, 12.0, 15.0)), 0)

    def test_a_slide_the_other_way_on_the_return_is_read_with_its_sign(self):
        rows = pr.moments(moments_corridor(scattered(), slide=(60.0, 63.0, -0.26)), MTURN)
        off = [r for r in inside(rows, 60.0, 63.0) if r["verdict"] == "off"]
        self.assertTrue(off)
        for r in off:
            self.assertAlmostEqual(r["d_m"], -0.26, delta=0.04)

    def test_a_repeating_pattern_gives_no_false_shift(self):
        """also at the turn, where the other pass is too close in time to be the rest"""
        rows = pr.moments(moments_corridor(repeating), MTURN)
        self.assertEqual(sum(r["verdict"] == "off" for r in rows), 0)

    def test_smooth_walls_are_unjudged_also_where_a_slide_is_planted(self):
        rows = pr.moments(moments_corridor(smooth, slide=(12.0, 15.0, 0.40)), MTURN)
        self.assertTrue(all(r["verdict"] == "unjudged" for r in rows))

    def test_stretches_join_consecutive_moments_that_are_off(self):
        rows = [dict(t0=float(i), t1=float(i + 2), verdict=v, d_m=d) for i, (v, d) in
                enumerate([("agrees", 0.0), ("off", 0.4), ("off", 0.42), ("unjudged", None), ("off", -0.3), ("agrees", 0.0)])]
        got = pr.stretches(rows)
        self.assertEqual([(a, b, n) for a, b, _, n in got], [(1.0, 4.0, 2), (4.0, 6.0, 1)])
        self.assertAlmostEqual(got[0][2], 0.41)
        self.assertAlmostEqual(got[1][2], -0.3)


if __name__ == "__main__":
    unittest.main()
