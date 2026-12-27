"""Tests of tools/reflectivity.py (change reflectivity-normalization, task 1.1) on made-up result folders written in dMapper's
output formats (scan_lio_merged.laz, trajectory_lio_0.csv, session_poses.mrp, dMapper_params_*.toml); no recorded data
or mapper runs required."""
import contextlib
import hashlib
import io
import math
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import laspy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "tests"))
import reflectivity as rf  # noqa: E402
import reflectivity_response as rr  # noqa: E402
from test_reflectivity_response import Surfaces, angle_law, STEP, STEP_M  # noqa: E402

LEVER = np.array([0.04412, -0.011, -0.02329])
T0_S = 1.0          # first node [s]
PASS2_S = 40.0      # first node of the second pass [s], more than 20 s after the first pass
NODE_DT = 0.1
SAT = 2000          # the tests' saturation value (raw values here run up to 1000)


def yaw(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def write_result(folder, xyz, t_s, raw, node_t, node_R, node_P, lever=LEVER):
    """a dMapper-like result folder: one chunk with the identity session pose, so chunk frame = world frame"""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    h = laspy.LasHeader(version="1.2", point_format=1)
    h.scales = np.array([0.0001, 0.0001, 0.0001])
    h.offsets = np.zeros(3)
    las = laspy.LasData(h)
    las.x, las.y, las.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    las.intensity = np.asarray(raw, np.uint16)
    las.gps_time = np.asarray(t_s, np.float64) * 1e9
    las.write(folder / "scan_lio_merged.laz")
    with open(folder / "trajectory_lio_0.csv", "w") as f:
        f.write("timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23 "
                "timestampUnix_nanoseconds om_rad fi_rad ka_rad\n")
        for t, R, P in zip(node_t, node_R, node_P):
            m = np.column_stack([R, P])
            f.write(f"{round(t * 1e9)} " + " ".join(repr(float(v)) for v in m.ravel()) + f" {round(t * 1e9)} 0 0 0\n")
    with open(folder / "session_poses.mrp", "w") as f:
        f.write("1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n")
    with open(folder / "dMapper_params_0.1.0_2026-12-03_00-00.toml", "w") as f:
        f.write("[lidar_imu_extrinsics]\n" + "".join(f"lidar_imu_lever_arm_{a}_m = {float(v)!r}\n" for a, v in zip("xyz", lever)))


class Scene:
    """the plane z = 0 on a 1 cm grid, x and y in [-1.5, 1.5); each point seen from one of 12 sensor origins 1.5 m above
    it, half of them in a second pass 39 s later. The node poses carry yaws, so the lever arm matters. Raw value =
    round(albedo * cos(incidence)), the albedo 1000 (or 500 for x >= 0 with two materials).
    Two extra points: one seen at 80 deg from an extra node (grazing), one with the raw value SAT (saturated)."""

    def __init__(self, two_materials=False, seed=1):
        g = np.arange(-1.5, 1.5, 0.01)
        X, Y = np.meshgrid(g, g)
        self.xyz = np.column_stack([X.ravel(), Y.ravel(), np.zeros(X.size)])
        n = len(self.xyz)
        rng = np.random.default_rng(seed)
        origins = [np.array([x, y, 1.5]) for x in (-1.2, 0.0, 1.2) for y in (-1.0, 1.0)]
        origins = origins + [o + np.array([0.3, -0.2, 0.2]) for o in origins]
        k = len(origins)
        self.node_t = np.r_[T0_S + NODE_DT * np.arange(k // 2), PASS2_S + NODE_DT * np.arange(k - k // 2)]
        self.node_R = [yaw(0.7 * j + 0.3) for j in range(k)]
        self.node_O = np.array(origins)
        node = rng.integers(0, k, n)
        # the grazing point: a plane point seen from an extra node at 80 deg
        self.grazing = int(np.flatnonzero((np.abs(self.xyz[:, 0] - 0.5) < 1e-9) & (np.abs(self.xyz[:, 1] - 0.5) < 1e-9))[0])
        o80 = self.xyz[self.grazing] + np.array([-1.5 * math.tan(math.radians(80.0)), 0.0, 1.5])
        self.node_t = np.r_[self.node_t, PASS2_S + 10.0]
        self.node_R.append(yaw(-1.1))
        self.node_O = np.vstack([self.node_O, o80])
        node[self.grazing] = k
        self.node_P = np.array([O - R @ LEVER for R, O in zip(self.node_R, self.node_O)])
        self.t = self.node_t[node] + 0.05
        beam = self.xyz - self.node_O[node]
        self.range = np.linalg.norm(beam, axis=1)
        self.cos = np.abs(beam[:, 2]) / self.range
        self.albedo = np.where(two_materials & (self.xyz[:, 0] >= 0), 500.0, 1000.0)
        self.raw = np.rint(self.albedo * self.cos).astype(np.uint16)
        self.saturated = int(np.flatnonzero((np.abs(self.xyz[:, 0] + 0.5) < 1e-9) & (np.abs(self.xyz[:, 1]) < 1e-9))[0])
        self.raw[self.saturated] = SAT

    def write(self, folder):
        write_result(folder, self.xyz, self.t, self.raw, self.node_t, self.node_R, self.node_P)


def process(result, out, *extra):
    lines = []
    a = rf.parser().parse_args([str(result), str(out), "--saturation-value", str(SAT), *extra])
    rf.run(result, out, a, say=lines.append)
    return "\n".join(lines), laspy.read(Path(out) / "scan_lio_merged.laz")


def folder_digest(folder):
    return {str(p.relative_to(folder)): (hashlib.sha256(p.read_bytes()).hexdigest(), p.stat().st_mtime_ns)
            for p in Path(folder).rglob("*") if p.is_file()}


class ReflectivityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = Path(tempfile.mkdtemp(prefix="reflectivity_test_"))
        cls.one = Scene()
        cls.one.write(cls.tmp / "one")
        cls.before = folder_digest(cls.tmp / "one")
        cls.log, cls.las = process(cls.tmp / "one", cls.tmp / "one_out", "--range-reading", "--views-reading")
        cls.two = Scene(two_materials=True, seed=2)
        cls.two.write(cls.tmp / "two")
        _, cls.las2 = process(cls.tmp / "two", cls.tmp / "two_out")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_lambertian_plane_equal_within_1_percent(self):
        mark = np.asarray(self.las.mark)
        rel = mark == 0
        self.assertGreater(np.count_nonzero(rel), 0.99 * len(mark))
        raw = np.asarray(self.las.raw_intensity)[rel].astype(float)
        norm = np.asarray(self.las.intensity)[rel].astype(float)
        self.assertGreater(raw.max() / raw.min(), 2.0)                  # the raw values differ by the cosines
        med = np.median(norm)
        self.assertLess(np.max(np.abs(norm / med - 1.0)), 0.01)
        # the incidence the tool found is the true one (lever arm and node lookup right)
        inc = np.asarray(self.las.incidence_deg)[rel]
        true = np.degrees(np.arccos(self.one.cos[rel]))
        self.assertLess(np.max(np.abs(inc - true)), 0.05)
        self.assertLess(np.max(np.abs(np.asarray(self.las.range_m)[rel] - self.one.range[rel])), 1e-3)

    def test_two_materials_factor_2_within_2_percent(self):
        rel = np.asarray(self.las2.mark) == 0
        norm = np.asarray(self.las2.intensity).astype(float)
        left = rel & (self.two.xyz[:, 0] < 0)
        right = rel & (self.two.xyz[:, 0] >= 0)
        for side in (left, right):                                      # each half seen at mixed angles
            c = self.two.cos[side]
            self.assertLess(c.min(), 0.6)
            self.assertGreater(c.max(), 0.95)
        self.assertAlmostEqual(np.median(norm[left]) / np.median(norm[right]), 2.0, delta=0.04)

    def test_grazing_point_marked_keeps_raw(self):
        i = self.one.grazing
        self.assertEqual(int(self.las.mark[i]), 2)
        self.assertAlmostEqual(float(self.las.incidence_deg[i]), 80.0, delta=0.05)
        self.assertEqual(int(self.las.intensity[i]), int(self.one.raw[i]))
        self.assertEqual(int(self.las.raw_intensity[i]), int(self.one.raw[i]))

    def test_saturation_value_marked_keeps_raw(self):
        i = self.one.saturated
        self.assertEqual(int(self.las.mark[i]), 4)
        self.assertEqual(int(self.las.intensity[i]), SAT)
        self.assertEqual(rf.parser().parse_args(["a", "b"]).saturation_value, 151)   # the design's default

    def test_r12_range_factor_sign_stated_in_help_and_readme(self):
        help_text = " ".join(rf.parser().format_help().split())
        self.assertIn("divides by (range / range_ref)^k", help_text)
        self.assertIn("k < 0", help_text)
        readme = (Path(__file__).resolve().parents[1] / "tools" / "README.md").read_text(encoding="utf-8")
        section = readme.split("## reflectivity.py", 1)[1].split("\n## ", 1)[0]
        self.assertIn("k < 0", section)
        self.assertEqual(rf.parser().parse_args(["a", "b"]).range_k, 0.0)

    def test_written_file_and_source_unchanged(self):
        src = laspy.read(self.tmp / "one" / "scan_lio_merged.laz")
        self.assertEqual(len(src.points), len(self.las.points))
        for d in ("X", "Y", "Z", "gps_time", "return_number", "classification"):
            np.testing.assert_array_equal(np.asarray(src[d]), np.asarray(self.las[d]), err_msg=d)
        np.testing.assert_array_equal(np.asarray(src.intensity), np.asarray(self.las.raw_intensity))
        self.assertEqual(np.asarray(self.las.raw_intensity).dtype, np.uint16)
        self.assertEqual(np.asarray(self.las.range_m).dtype, np.float32)
        self.assertEqual(np.asarray(self.las.incidence_deg).dtype, np.float32)
        self.assertEqual(np.asarray(self.las.mark).dtype, np.uint8)
        self.assertEqual(folder_digest(self.tmp / "one"), self.before)
        with self.assertRaises(rf.Refused):                                  # never into the result folder
            process(self.tmp / "one", self.tmp / "one" / "sub")
        self.assertEqual(folder_digest(self.tmp / "one"), self.before)

    def test_a_result_already_normalized_is_computed_from_its_raw_values(self):
        """a run with normalize_reflectivity: `intensity` is corrected, `raw_intensity` is what the sensor gave (R72)"""
        self.assertTrue(np.any(np.asarray(self.las.intensity) != np.asarray(self.las.raw_intensity)))
        done = self.tmp / "done"
        shutil.copytree(self.tmp / "one", done)
        shutil.copy2(self.tmp / "one_out" / "scan_lio_merged.laz", done / "scan_lio_merged.laz")
        _, again = process(done, self.tmp / "done_out")
        for d in ("raw_intensity", "intensity", "range_m", "incidence_deg", "mark"):
            np.testing.assert_array_equal(np.asarray(again[d]), np.asarray(self.las[d]), err_msg=d)

    def test_readings(self):
        self.assertIn("scale factor", self.log)
        self.assertIn("marks: 0 reliable", self.log)
        self.assertIn("range reading", self.log)
        rel = {}
        for line in self.log.splitlines():
            for name in ("raw", "normalized"):
                if line.strip().startswith(name + ":"):
                    rel[name] = float(line.split("level median")[1].split("%")[0])
        self.assertIn("voxels with two such passes", self.log)
        self.assertLess(rel["normalized"], 1.0)        # one surface, two passes: equal after normalizing
        self.assertGreater(rel["raw"], 3.0)

    def test_missing_inputs_refused(self):
        cases = {"trajectory": ["trajectory_lio_0.csv"], "merged cloud": ["scan_lio_merged.laz"],
                 "settings file": ["dMapper_params_0.1.0_2026-12-03_00-00.toml"]}
        for what, remove in cases.items():
            with self.subTest(what=what):
                d = self.tmp / f"missing_{what.replace(' ', '_')}"
                shutil.copytree(self.tmp / "one", d)
                for name in remove:
                    (d / name).unlink()
                err = io.StringIO()
                with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
                    code = rf.main([str(d), str(self.tmp / f"out_{what.replace(' ', '_')}")])
                self.assertEqual(code, 2)
                self.assertIn(what, err.getvalue())
                self.assertFalse((self.tmp / f"out_{what.replace(' ', '_')}").exists())
        # a cloud without point times
        d = self.tmp / "no_times"
        s = self.one
        write_result(d, s.xyz, np.zeros(len(s.xyz)), s.raw, s.node_t, s.node_R, s.node_P)
        err = io.StringIO()
        with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(rf.main([str(d), str(self.tmp / "out_no_times")]), 2)
        self.assertIn("point times", err.getvalue())
        self.assertFalse((self.tmp / "out_no_times").exists())


# ---- the measured response (change reflectivity-fitted-response) -----------------------------------------------------
FIELD_SAT = 3000    # the saturation value in the made-up results' settings file
CHUNK_POSES = [np.eye(4), np.array([[0.0, -1.0, 0.0, 5.0], [1.0, 0.0, 0.0, -2.0], [0.0, 0.0, 1.0, 0.5], [0.0, 0.0, 0.0, 1.0]])]


def fields_cloud(path, xyz, t_s, intensity, raw, range_m, incidence_deg, mark):
    h = laspy.LasHeader(version="1.2", point_format=1)
    h.scales, h.offsets = np.array([0.0001, 0.0001, 0.0001]), np.zeros(3)
    h.add_extra_dims([laspy.ExtraBytesParams(name, dt) for name, dt in rf.EXTRA_FIELDS])
    las = laspy.LasData(h)
    las.x, las.y, las.z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    las.intensity = np.asarray(intensity, np.uint16)
    las.gps_time = np.asarray(t_s, np.float64) * 1e9
    las["raw_intensity"], las["range_m"] = np.asarray(raw, np.uint16), np.asarray(range_m, np.float32)
    las["incidence_deg"], las["mark"] = np.asarray(incidence_deg, np.float32), np.asarray(mark, np.uint8)
    las.write(path)


def write_fields_result(folder, scenes):
    """a result as a run with normalize_reflectivity writes it: one chunk cloud per scene in the chunk's own frame, the
    merged cloud in the map's, the extra fields in all; plus what a result folder holds beside its clouds"""
    folder = Path(folder)
    folder.mkdir(parents=True)
    merged = []
    with open(folder / "session_poses.mrp", "w") as mrp:
        mrp.write(f"{len(scenes)}\n")
        for n, (s, pose) in enumerate(zip(scenes, CHUNK_POSES)):
            mark = np.where(s.range_m < 1.0, 1, np.where(s.incidence_deg > 75.0, 2, np.where(s.raw >= FIELD_SAT, 4, 0)))
            inc = s.incidence_deg.copy()
            inc[::50] = math.nan                                           # points without a normal
            mark[np.isnan(inc) & (mark != 1)] = 3
            t = 1.0 + 10.0 * n + np.arange(len(s.raw)) * 1e-5
            cosine = np.where(mark == 0, s.raw / np.cos(np.radians(np.nan_to_num(inc))), s.raw)
            local = (s.xyz - pose[:3, 3]) @ pose[:3, :3]
            fields_cloud(folder / f"scan_lio_{n}.laz", local, t, cosine, s.raw, s.range_m, inc, mark)
            merged.append((s.xyz, t, cosine, s.raw, s.range_m, inc, mark))
            mrp.write(f"scan_lio_{n}.laz\n" + "".join(" ".join(repr(float(v)) for v in row) + "\n" for row in pose))
            with open(folder / f"trajectory_lio_{n}.csv", "w") as f:
                f.write("timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23 "
                        "timestampUnix_nanoseconds om_rad fi_rad ka_rad\n")
                f.write(f"{round((1.0 + 10.0 * n) * 1e9)} 1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 0\n")
    fields_cloud(folder / "scan_lio_merged.laz", *[np.concatenate(c) for c in zip(*merged)])
    (folder / "dMapper_params_0.1.0_2026-12-18_00-00.toml").write_text(
        f"[output]\nnormalize_reflectivity = true\nreflectivity_saturation_value = {FIELD_SAT}\n")
    (folder / "places_to_check.json").write_text("{}")
    (folder / "overview").mkdir()
    (folder / "overview" / "overview.bin").write_bytes(b"old")
    (folder / "record_2026").mkdir()
    (folder / "record_2026" / "window_record.csv").write_text("a\n")


def tool(*args):
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        code = rf.main([str(a) for a in args])
    return code, out.getvalue()


class FittedResponseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = Path(tempfile.mkdtemp(prefix="reflectivity_fitted_"))
        cls.scenes = [Surfaces(30_000, seed=21), Surfaces(30_000, seed=22, first=100_000)]
        cls.scenes[0].raw[7::1000] = FIELD_SAT + 100                        # saturated points, near ones among them
        cls.src = cls.tmp / "result"
        write_fields_result(cls.src, cls.scenes)
        cls.before = folder_digest(cls.src)
        cls.out = cls.tmp / "converted"
        cls.code, cls.log = tool(cls.src, cls.out, "--response", "fitted")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_the_copy_is_a_whole_result_and_the_source_is_untouched(self):
        self.assertEqual(self.code, 0, self.log)
        self.assertEqual(folder_digest(self.src), self.before)
        names = sorted(p.name for p in self.out.iterdir())
        self.assertEqual(names, sorted(["scan_lio_0.laz", "scan_lio_1.laz", "scan_lio_merged.laz", "session_poses.mrp",
                                        "trajectory_lio_0.csv", "trajectory_lio_1.csv", "places_to_check.json", "record_2026",
                                        "dMapper_params_0.1.0_2026-12-18_00-00.toml", "reflectivity_response.csv"]))
        self.assertTrue((self.out / "record_2026" / "window_record.csv").is_file())
        self.assertIn("not in the copy: overview", self.log)
        self.assertIn(f"saturation value {FIELD_SAT} from dMapper_params", self.log)
        table = (self.out / "reflectivity_response.csv").read_text().splitlines()
        self.assertEqual(len(table), 1 + rr.NR + rr.NA)
        self.assertTrue(table[1].endswith(",fitted"))

    def test_only_the_value_changes_and_it_is_the_table_s(self):
        response = rf.measured_response(rf.field_chunks(self.src), FIELD_SAT, lambda line: None)
        merged = laspy.read(self.out / "scan_lio_merged.laz")
        at = 0
        for n, s in enumerate(self.scenes):
            a, b = laspy.read(self.src / f"scan_lio_{n}.laz"), laspy.read(self.out / f"scan_lio_{n}.laz")
            for name in ("X", "Y", "Z", "gps_time", "raw_intensity", "range_m", "incidence_deg", "mark"):
                self.assertTrue(np.array_equal(np.asarray(a[name]), np.asarray(b[name]), equal_nan=True), name)
            want = response.corrected(np.asarray(a["raw_intensity"]), np.asarray(a["range_m"]), np.asarray(a["incidence_deg"]), FIELD_SAT)
            self.assertTrue(np.array_equal(np.asarray(b.intensity), want))
            self.assertFalse(np.array_equal(np.asarray(b.intensity), np.asarray(a.intensity)))
            self.assertTrue(np.array_equal(np.asarray(merged.intensity)[at:at + len(want)], want))   # the merged cloud alike
            at += len(want)
        self.assertEqual(at, len(merged.intensity))

    def test_one_surface_reads_the_same_from_near_and_far_and_at_any_angle(self):
        s, las = self.scenes[1], laspy.read(self.out / "scan_lio_1.laz")
        v, mark, inc = np.asarray(las.intensity) / s.level[s.piece], np.asarray(las.mark), np.asarray(las.incidence_deg)
        off_step = np.abs(s.range_m - STEP_M) > rr.RANGE_FINE_BIN_M
        near = (mark == 1) & np.isfinite(inc) & (s.range_m > 0.45)
        self.assertGreater(np.count_nonzero(near), 5000)                    # marked near, and corrected all the same
        self.assertLess(abs(np.median(v[near]) - 1.0), 0.05)
        self.assertLess(abs(np.median(v[(mark == 0) & off_step]) - 1.0), 0.05)
        self.assertLess(abs(np.median(v[(mark == 2)]) - 1.0), 0.05)         # grazing
        no_normal = np.isnan(inc) & off_step & (s.range_m > 0.45)          # corrected for the range alone
        want = angle_law(s.incidence_deg[no_normal])
        self.assertLess(abs(np.median(v[no_normal] / want) - 1.0), 0.05)
        raw = np.asarray(las.raw_intensity)[near] / s.level[s.piece][near]
        self.assertLess(np.median(raw), 1.2 * STEP)                         # as recorded they were a fifth

    def test_a_saturated_point_keeps_its_value(self):
        las = laspy.read(self.out / "scan_lio_0.laz")
        raw = np.asarray(las.raw_intensity)
        sat = raw >= FIELD_SAT
        self.assertGreater(np.count_nonzero(sat), 300)
        self.assertGreater(np.count_nonzero(sat & (np.asarray(las.mark) == 1)), 10)   # near ones: marked near, kept as well
        self.assertTrue(np.array_equal(np.asarray(las.intensity)[sat], raw[sat]))

    def test_options_and_refusals(self):
        code, log = tool(self.src, self.tmp / "no_merged", "--response", "fitted", "--no-merged")
        self.assertEqual(code, 0, log)
        self.assertFalse((self.tmp / "no_merged" / "scan_lio_merged.laz").exists())
        self.assertTrue((self.tmp / "no_merged" / "scan_lio_1.laz").is_file())
        code, log = tool(self.src, self.tmp / "table", "--response", "fitted", "--response-only")
        self.assertEqual(code, 0, log)
        self.assertEqual([p.name for p in (self.tmp / "table").iterdir()], ["reflectivity_response.csv"])
        self.assertEqual((self.tmp / "table" / "reflectivity_response.csv").read_text(),
                         (self.out / "reflectivity_response.csv").read_text())
        code, log = tool(self.src, self.out, "--response", "fitted")
        self.assertEqual(code, 2)
        self.assertIn("exists and is not empty", log)
        code, log = tool(self.src, self.src / "inside", "--response", "fitted")
        self.assertEqual(code, 2)
        self.assertFalse((self.src / "inside").exists())

    def test_a_folder_name_the_log_s_encoding_lacks_does_not_stop_the_tool(self):
        log = io.TextIOWrapper(io.BytesIO(), encoding="cp1252")
        with self.assertRaises(UnicodeEncodeError):
            print("result C:\\erd\u0151\\lio_result_0", file=log)
        log = rf.printable(io.TextIOWrapper(io.BytesIO(), encoding="cp1252"))
        print("result C:\\erd\u0151\\lio_result_0", file=log)
        log.flush()
        self.assertIn(b"erd\\u0151", log.buffer.getvalue())
        self.assertIs(rf.printable(io.StringIO()).__class__, io.StringIO)

    def test_too_little_overlap_writes_the_table_and_no_cloud(self):
        def one_range_each(rng, piece, level):
            b = rng.choice(np.flatnonzero((rr.RANGE_EDGES[:-1] >= 0.4) & (rr.RANGE_EDGES[1:] <= 8.0)), int(piece.max()) + 1)[piece]
            return rr.RANGE_EDGES[b] + rng.random(len(piece)) * (rr.RANGE_EDGES[b + 1] - rr.RANGE_EDGES[b])
        write_fields_result(self.tmp / "flat", [Surfaces(20_000, ranges=one_range_each, seed=23)])
        code, log = tool(self.tmp / "flat", self.tmp / "flat_out", "--response", "fitted")
        self.assertEqual(code, 1)
        self.assertIn("response NOT USED, the cosine instead", log)
        self.assertEqual([p.name for p in (self.tmp / "flat_out").iterdir()], ["reflectivity_response.csv"])
        self.assertTrue((self.tmp / "flat_out" / "reflectivity_response.csv").read_text().splitlines()[1].endswith(",cosine"))

    def test_a_result_without_the_fields_is_computed_and_falls_back_on_the_small_plane(self):
        """the made-up plane has 90 000 points over 50 range bins: none reaches 2000, so the cosine's values are written;
        the angle's law is still measured, and it is the plane's cosine"""
        scene = Scene()
        scene.write(self.tmp / "plane")
        _, cosine = process(self.tmp / "plane", self.tmp / "plane_cosine")
        lines = []
        a = rf.parser().parse_args([str(self.tmp / "plane"), str(self.tmp / "plane_fitted"), "--saturation-value", str(SAT),
                                    "--response", "fitted"])
        got = rf.run(self.tmp / "plane", self.tmp / "plane_fitted", a, say=lines.append)
        self.assertTrue(got["response"].use_cosine)
        self.assertTrue(any("response NOT USED" in line for line in lines))
        fitted = laspy.read(self.tmp / "plane_fitted" / "scan_lio_merged.laz")
        self.assertTrue(np.array_equal(np.asarray(fitted.intensity), np.asarray(cosine.intensity)))
        self.assertTrue((self.tmp / "plane_fitted" / "reflectivity_response.csv").is_file())
        r = got["response"]
        k = np.flatnonzero(r.angle_measured)
        self.assertGreater(len(k), 8)
        centres = np.radians((rr.ANGLE_EDGES[:-1] + rr.ANGLE_EDGES[1:]) / 2.0)
        self.assertLess(np.max(np.abs(np.exp(r.g[k] - r.g[k[0]]) / (np.cos(centres[k]) / np.cos(centres[k[0]])) - 1.0)), 0.01)
        code, log = tool(self.tmp / "plane", self.tmp / "plane_k", "--response", "fitted", "--range-k", "-0.5")
        self.assertEqual(code, 2)
        self.assertIn("does not go with --range-k", log)
        code, log = tool(self.tmp / "plane", self.tmp / "plane_only", "--response", "fitted", "--response-only")
        self.assertEqual(code, 2)


class NormalTests(unittest.TestCase):
    def test_flat_and_rough(self):
        g = np.arange(0, 0.5, 0.02)
        X, Y = np.meshgrid(g, g)
        plane = np.column_stack([X.ravel(), Y.ravel(), 0.3 * X.ravel()])     # tilted plane
        N, stable, flat, count = rf.voxel_normals(plane, 0.10, 10, 0.05)
        expect = np.array([-0.3, 0.0, 1.0]) / math.hypot(0.3, 1.0)
        self.assertTrue(np.all(stable))
        self.assertLess(np.max(1.0 - np.abs(N @ expect)), 1e-9)
        rough = np.random.default_rng(3).uniform(0, 0.5, (3000, 3))           # a volume: no stable normal
        _, stable, _, _ = rf.voxel_normals(rough, 0.10, 10, 0.05)
        self.assertFalse(np.any(stable))
        _, stable, _, _ = rf.voxel_normals(plane[::40], 0.10, 10, 0.05)       # too few neighbours
        self.assertFalse(np.any(stable))


if __name__ == "__main__":
    unittest.main()
