"""Tests of tools/passage_chain.py (change passage-chain-tool tasks 1.1-1.3): no dMapper run, no recorded data.

python -B -m unittest tests.test_passage_chain -v

- the rests and the gyro correction on made-up IMU signals (the experiment's test_scan_chain.py cases, carried over);
- the IMU copy on a made-up IMU file: the gyro corrected, every other column byte for byte, the point file linked;
- refusals before the first step (a missing recording, executable or sensor settings file), a stop after the rests step
  without rests, the fit refused below the free memory;
- a step whose output exists is kept and logged, and the later steps run (their commands recorded, not run);
- the settings derived from settings/livox-vertical.toml equal recording 9's two files in every setting (fixture
  tests/data/passage_chain/rec9_settings.json, read once from experiments/passages/rec9/bias);
- the ends carried rigidly with the first and the last fitted node;
- the general measures' readers, and the summary naming the straight-axis measures as not valid on a bent walk;
- the review of 2026-12-03: the face cache per capture inside the stations' folder (R13); a crashed output not kept, a
  kept stage made with other arguments refused, a redone stage refusing the kept later ones (R14); the clocks (R18);
  a crash of run_health is an error, not a verdict (R20). The programs are stand-ins (fake_tools) that write what the
  real ones would."""
import contextlib
import io
import json
import shutil
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest import mock

import laspy
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import passage_chain as pc  # noqa: E402

FIXTURE = ROOT / "tests" / "data" / "passage_chain" / "rec9_settings.json"


def walk(rest0=(0.0, 10.0), rest1=(110.0, 120.0), rate=500.0, seed=3, bias0=(0.002, -0.004, 0.001), bias1=(0.003, -0.002, 0.0)):
    rng = np.random.default_rng(seed)
    t = np.arange(0, rest1[1], 1 / rate)
    moving = (t > rest0[1]) & (t < rest1[0])
    g = rng.normal(0, 0.002, (len(t), 3))
    g[moving] += rng.normal(0, 0.3, (moving.sum(), 3))  # a walking hand turns the sensor
    w = np.clip((t - 0.5 * sum(rest0)) / (0.5 * sum(rest1) - 0.5 * sum(rest0)), 0, 1)[:, None]
    g += np.array(bias0) * (1 - w) + np.array(bias1) * w
    a = np.tile([0.2, 0.0, 0.98], (len(t), 1)) + rng.normal(0, 0.002, (len(t), 3))
    a[moving] += rng.normal(0, 0.08, (moving.sum(), 3))  # steps
    return g, a, t


def write_recording(folder, rests=True, rate=200.0, imu_t0_ns=1445480, laz_t0_s=1e-5):
    """a made-up recording folder: imu0001.csv in the recorder's columns (the first stamp imu_t0_ns, recording 9's) and
    a lidar0001.laz of a few points whose times [s] start at laz_t0_s (recording 9's)"""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    g, a, t = walk(rate=rate) if rests else walk(rest0=(0.0, 2.0), rest1=(119.0, 120.0), rate=rate)
    with open(folder / "imu0001.csv", "w", newline="\n") as f:
        f.write("gyroX gyroY gyroZ accX accY accZ imuId timestamp timestampUnix\n")
        for k in range(len(t)):
            ns = imu_t0_ns + int(round(t[k] * 1e9))
            f.write(f"{g[k, 0]:.17f} {g[k, 1]:.17f} {g[k, 2]:.17f} {a[k, 0]:.17f} {a[k, 1]:.17f} {a[k, 2]:.17f} 0 {ns} {1795859942058961530 + ns}\n")
    las = laspy.LasData(laspy.LasHeader(point_format=1, version="1.2"))
    las.x, las.y, las.z = np.arange(5.0), np.zeros(5), np.zeros(5)
    las.gps_time = laz_t0_s + np.array([5e-6, 0.0, 1e-5, 2e-5, 3e-5])   # not sorted: the earliest is not the first
    las.write(str(folder / "lidar0001.laz"))
    return folder


class Rests(unittest.TestCase):
    """the experiment's test_scan_chain.py, carried over"""

    def test_both_rests_are_found_within_a_second(self):
        g, a, t = walk()
        s, e = pc.find_rests(g, a, t)
        self.assertLessEqual(s[0], 1.0)
        self.assertAlmostEqual(s[1], 10.0, delta=1.0)
        self.assertAlmostEqual(e[0], 110.0, delta=1.0)
        self.assertGreaterEqual(e[1], 119.0)

    def test_a_pause_in_the_middle_is_not_a_rest(self):
        g, a, t = walk()
        m = (t > 50) & (t < 58)
        g[m] = np.random.default_rng(1).normal(0, 0.002, (m.sum(), 3))
        a[m] = [0.2, 0.0, 0.98]
        s, e = pc.find_rests(g, a, t)
        self.assertLess(s[1], 12)
        self.assertGreater(e[0], 100)

    def test_no_rest_at_the_end_leaves_the_start_rest_alone(self):
        g, a, t = walk(rest1=(119.0, 120.0))
        s, e = pc.find_rests(g, a, t)
        self.assertIsNone(e)
        self.assertAlmostEqual(s[1], 10.0, delta=1.0)

    def test_a_short_start_rest_is_not_a_rest(self):
        g, a, t = walk(rest0=(0.0, 2.0))
        s, e = pc.find_rests(g, a, t)
        self.assertIsNone(s)
        self.assertAlmostEqual(e[0], 110.0, delta=1.0)

    def test_no_rest_at_either_end_stops_with_the_reason(self):
        g, a, t = walk(rest0=(0.0, 2.0), rest1=(119.0, 120.0))
        with self.assertRaises(ValueError) as cm:
            pc.find_rests(g, a, t)
        self.assertIn("at the start or at the end", str(cm.exception))

    def test_one_rest_takes_its_bias_constant(self):
        g, a, t = walk(rest0=(0.0, 2.0))
        rests = pc.find_rests(g, a, t)
        fixed, means = pc.corrected_gyro(g, t, rests)
        self.assertEqual(len(means), 1)
        self.assertTrue(np.allclose(means[0], [0.003, -0.002, 0.0], atol=3e-4))
        self.assertTrue(np.allclose(fixed, g - means[0]))

    def test_the_correction_removes_a_bias_that_drifts_between_the_rests(self):
        g, a, t = walk()
        rests = pc.find_rests(g, a, t)
        fixed, means = pc.corrected_gyro(g, t, rests)
        self.assertTrue(np.allclose(means[0], [0.002, -0.004, 0.001], atol=3e-4))
        self.assertTrue(np.allclose(means[1], [0.003, -0.002, 0.0], atol=3e-4))
        for r in rests:
            m = (t >= r[0]) & (t <= r[1])
            self.assertTrue(np.all(np.abs(fixed[m].mean(0)) < 3e-4))


def fake_tools(record, fail=None):
    """a stand-in for Chain.run: hands (logfile, command) to `record` and writes what the program would: dMapper's
    snapshot or capture, the stations' trajectory, a fit stage's state and trajectory, a cloud, and the step's log.
    fail = a log name: that step writes half its output and fails (a crash)."""
    def run(self_, cmd, logfile, **kw):
        cmd = [str(c) for c in cmd]
        record(logfile, cmd)
        (self_.work / logfile).write_text("    join view 1 to 0: made up\n" if logfile == "stations.log" else "", encoding="utf-8")
        if cmd[0] == str(self_.exe):
            out = Path(cmd[3])
            out.mkdir(parents=True, exist_ok=True)
            (out / ("loop_closure_capture.bin" if "--from-snapshot" in cmd else "odometry_snapshot.bin")).write_bytes(b"made up")
        elif "--out" in cmd:
            out = Path(cmd[cmd.index("--out") + 1])
            (out / "trajectory").mkdir(parents=True, exist_ok=True)
            (out / "trajectory" / "trajectory_lio_0.csv").write_text("made up")
            (out / "revisit_state.npz").write_bytes(b"made up")
        elif cmd[2].endswith("cloud_from_trajectory.py"):
            if Path(cmd[-1]).exists():   # as the real tool: it refuses an existing output (exit 2)
                raise SystemExit(f"step failed (exit 2): {cmd[-1]} exists")
            Path(cmd[-1]).write_bytes(b"half a cloud" if fail == logfile else b"a cloud")
        if fail == logfile:
            raise SystemExit(f"step failed (exit 1): see {self_.work / logfile}")
        return 1.0
    return run


def fake_carry(self_, t0, t1, folder=None):
    """a stand-in for Chain.carry_and_write (it reads a real capture)"""
    folder = Path(folder) if folder is not None else self_.fit / "trajectory_whole"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "trajectory_lio_0.csv").write_text("made up")
    return ["carried (made up)"]


class Folders(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="passage_chain_test_"))
        self.exe = self.tmp / "dMapper.exe"
        self.exe.write_bytes(b"")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_main(self, args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            pc.main([str(x) for x in args])
        return out.getvalue()

    def test_a_missing_executable_stops_before_the_first_step_and_names_it(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        missing = self.tmp / "no_build" / "dMapper.exe"
        with self.assertRaises(SystemExit) as cm:
            self.run_main([rec, work, "--exe", missing])
        self.assertIn(str(missing), str(cm.exception))
        self.assertFalse((work / "rests.csv").exists())
        self.assertFalse((work / "chain.log").exists())

    def test_the_default_executable_is_the_repos_release_build(self):
        self.assertEqual(pc.EXE, ROOT / "out" / "build" / "x64-Release" / "bin" / "dMapper.exe")
        self.assertEqual(pc.REPO, ROOT)

    def test_a_missing_recording_stops_and_names_it(self):
        missing = self.tmp / "no_recording"
        with self.assertRaises(SystemExit) as cm:
            self.run_main([missing, self.tmp / "work", "--exe", self.exe])
        self.assertIn(str(missing.resolve()), str(cm.exception))
        self.assertFalse((self.tmp / "work").exists())

    def test_the_imu_and_the_point_clocks_must_start_together_near_zero(self):
        """R18: the chain's times are seconds from the first IMU sample, read as the recorder's clock: refused when the
        first IMU stamp and the first point time differ, or both start, beyond 0.1 s"""
        for name, imu_ns, laz_s, refused in (("recording 9's", 1445480, 1e-5, None),
                                             ("points 0.5 s later", 1445480, 0.5, "first point time"),
                                             ("IMU 0.3 s later", 300_000_000, 1e-5, "first point time"),
                                             ("both at 5 s", 5_000_000_000, 5.0, "from its first sample")):
            with self.subTest(name):
                rec = write_recording(self.tmp / name, imu_t0_ns=imu_ns, laz_t0_s=laz_s)
                work = self.tmp / (name + " work")
                if refused is None:
                    self.run_main([rec, work, "--exe", self.exe, "--steps", "rests"])
                    self.assertIn("clocks:", (work / "chain.log").read_text(encoding="utf-8"))
                    continue
                with mock.patch.object(pc.Chain, "run", side_effect=AssertionError("no step may run")):
                    with self.assertRaises(SystemExit) as cm:
                        self.run_main([rec, work, "--exe", self.exe])
                self.assertIn("0.1 s", str(cm.exception))
                self.assertIn(refused, str(cm.exception))
                self.assertFalse((work / "rests.csv").exists())

    def test_a_missing_sensor_settings_file_stops_and_names_it(self):
        rec = write_recording(self.tmp / "rec")
        missing = self.tmp / "none.toml"
        with self.assertRaises(SystemExit) as cm:
            self.run_main([rec, self.tmp / "work", "--exe", self.exe, "--sensor-settings", missing])
        self.assertIn(str(missing), str(cm.exception))

    def test_no_rest_stops_after_the_rests_step_and_says_why(self):
        rec = write_recording(self.tmp / "rec", rests=False)
        work = self.tmp / "work"
        with mock.patch.object(pc.Chain, "run", side_effect=AssertionError("no step after the rests may run")):
            with self.assertRaises(SystemExit) as cm:
                self.run_main([rec, work, "--exe", self.exe])
        self.assertIn("rests:", str(cm.exception))
        self.assertIn("no rest", str(cm.exception))
        self.assertFalse((work / "rests.csv").exists())
        self.assertFalse((work / "recording_two_rest").exists())

    def test_the_imu_copy_has_its_gyro_corrected_and_every_other_column_unchanged(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        self.run_main([rec, work, "--exe", self.exe, "--steps", "rests,imu"])
        rests = (work / "rests.csv").read_text().splitlines()[1].split(",")
        self.assertAlmostEqual(float(rests[1]), 10.0, delta=1.0)
        self.assertAlmostEqual(float(rests[2]), 110.0, delta=1.0)
        src = (rec / "imu0001.csv").read_text().splitlines()
        dst = (work / "recording_two_rest" / "imu0001.csv").read_text().splitlines()
        self.assertEqual(src[0], dst[0])
        self.assertEqual(len(src), len(dst))
        _, _, _, g0, _, t = pc.read_imu(rec / "imu0001.csv")
        _, _, _, g1, _, _ = pc.read_imu(work / "recording_two_rest" / "imu0001.csv")
        for r in ((0.0, float(rests[1])), (float(rests[2]), float(rests[3]))):
            m = (t - t[0] >= r[0]) & (t - t[0] <= r[1])
            self.assertTrue(np.all(np.abs(g1[m].mean(0)) < 3e-4))   # each rest's bias is taken out
        self.assertTrue(np.all(np.abs((g0 - g1) - [0.0025, -0.003, 0.0005]) < 2e-3))   # the bias, between the two rests
        for a, b in zip(src[1:], dst[1:]):
            self.assertEqual(a.split()[3:], b.split()[3:])   # accelerometer, id and stamps byte for byte
        self.assertEqual((work / "recording_two_rest" / "lidar0001.laz").read_bytes(), (rec / "lidar0001.laz").read_bytes())
        self.assertIn("gyro bias at the rests", (work / "chain.log").read_text(encoding="utf-8"))

    def test_a_step_whose_output_exists_is_kept_and_logged_and_the_later_steps_run(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda *x: None)):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "stations"])   # the stations made (with their stamp)
        ran = []
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append((logfile, cmd)))), \
                mock.patch.object(pc.Chain, "free_memory_gb", return_value=64.0):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "stations,fit"])
        log = (work / "chain.log").read_text(encoding="utf-8")
        self.assertIn("stations: kept: trajectory exists", log)
        self.assertEqual([x[0] for x in ran], ["fit_coarse.log", "fit_settle.log", "fit.log"])
        coarse = ran[0][1]
        self.assertIn(str(ROOT / "tools" / "revisit_fit.py"), coarse)
        self.assertIn("stay_from_stations=1", coarse)
        self.assertIn("max_iterations=4", coarse)
        self.assertIn("reversal_damping=0", coarse)
        self.assertNotIn("local_cap_s=1", coarse)
        self.assertIn("max_iterations=12", ran[1][1])
        self.assertIn("local_cap_s=1", ran[1][1])
        self.assertIn("max_iterations=30", ran[2][1])
        self.assertNotIn("reversal_damping=0", ran[2][1])
        i = coarse.index("--range")
        self.assertAlmostEqual(float(coarse[i + 1]), 12.0, delta=1.0)    # 2 s after the start rest
        self.assertAlmostEqual(float(coarse[i + 2]), 108.5, delta=1.0)   # 1.5 s before the end rest

    def test_the_fit_is_refused_below_the_free_memory(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        with mock.patch.object(pc.Chain, "run", side_effect=AssertionError("the fit must not start")), \
                mock.patch.object(pc.Chain, "free_memory_gb", return_value=6.0):
            with self.assertRaises(SystemExit) as cm:
                self.run_main([rec, work, "--exe", self.exe, "--steps", "fit"])
        self.assertIn("6.0 GB free", str(cm.exception))
        self.assertIn("--force-memory", str(cm.exception))
        ran = []
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append(logfile))), \
                mock.patch.object(pc.Chain, "free_memory_gb", return_value=6.0):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "fit", "--force-memory"])
        self.assertEqual(ran, ["fit_coarse.log", "fit_settle.log", "fit.log"])

    def test_the_odometry_and_capture_runs_get_the_derived_settings(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        ran = []
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append((logfile, cmd)))):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])
        self.assertEqual(ran[0][1], [str(self.exe), str(work / "recording_two_rest"), str(work / "odometry.toml"), str(work / "odometry")])
        self.assertEqual(ran[1][1][:4], [str(self.exe), str(work / "recording_two_rest"), str(work / "capture.toml"), str(work / "capture")])
        self.assertEqual(ran[1][1][4:], ["--from-snapshot", str(work / "odometry" / "odometry_snapshot.bin")])
        log = (work / "chain.log").read_text(encoding="utf-8")
        self.assertIn("derived from", log)
        self.assertIn("use_gyro_bias_estimation = false", log)

    def test_an_override_is_used_and_logged(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        mine = self.tmp / "mine.toml"
        mine.write_text("[loop_closure]\nuse_loop_closure = false\n")
        ran = []
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append(cmd))):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry", "--settings", mine])
        self.assertEqual(ran[0][2], str(mine.resolve()))
        self.assertIn("(override, not derived)", (work / "chain.log").read_text(encoding="utf-8"))

    def test_another_capture_in_the_same_work_folder_gets_another_face_cache(self):
        """R13: the stations' face cache lies in their output folder, keyed by the capture: deleting the stations removes
        it, and a stations run on another capture never reads the first one's faces"""
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        cap = work / "capture" / "loop_closure_capture.bin"
        caches = []

        def record(logfile, cmd):
            if logfile == "stations.log":
                caches.append(cmd[cmd.index("--cache") + 1])
                # passage_stations.py writes the cache before it creates its output folder: the cache's folder must
                # exist when the stations start (the gate run of 2026-12-03 stopped on this)
                self.assertTrue(Path(caches[-1]).parent.is_dir(), caches[-1])
        with mock.patch.object(pc.Chain, "run", fake_tools(record)):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture,stations"])   # capture A
            cap.write_bytes(b"another capture, B")
            with self.assertRaises(SystemExit) as cm:   # R14: the kept stations were made from capture A
                self.run_main([rec, work, "--exe", self.exe, "--steps", "stations"])
            self.assertIn("stations", str(cm.exception))
            self.assertIn("delete", str(cm.exception))
            shutil.rmtree(work / "stations")
            self.run_main([rec, work, "--exe", self.exe, "--steps", "stations"])
        self.assertEqual(len(caches), 2)
        self.assertNotEqual(caches[0], caches[1])
        for c in caches:   # inside the stations' output (written under a temporary name, renamed with it)
            self.assertTrue(Path(c).parent.name.startswith("stations"), c)
        self.assertFalse((work / "faces.pkl").exists())

    def test_a_crashed_cloud_or_imu_copy_is_not_kept(self):
        """R14: each output is written under a temporary name and renamed when its step succeeded"""
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        ran = []
        with mock.patch.object(pc.Chain, "carry_and_write", fake_carry):
            with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append(logfile), fail="cloud_stations.log")):
                with self.assertRaises(SystemExit):
                    self.run_main([rec, work, "--exe", self.exe, "--steps", "cloud"])
            self.assertTrue((work / "scan_fit.laz").exists())
            self.assertFalse((work / "scan_stations.laz").exists())   # half a cloud is not kept
            ran.clear()
            with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append(logfile))):
                self.run_main([rec, work, "--exe", self.exe, "--steps", "cloud"])
        self.assertEqual(ran, ["cloud_stations.log"])
        self.assertEqual((work / "scan_stations.laz").read_bytes(), b"a cloud")

        work2 = self.tmp / "work2"
        with mock.patch.object(pc.os, "link", side_effect=OSError("made up")), \
                mock.patch.object(pc.shutil, "copy2", side_effect=OSError("disk full (made up)")):
            with self.assertRaises(OSError):
                self.run_main([rec, work2, "--exe", self.exe, "--steps", "rests,imu"])
        self.assertFalse((work2 / "recording_two_rest" / "imu0001.csv").exists())
        self.run_main([rec, work2, "--exe", self.exe, "--steps", "rests,imu"])
        self.assertIn("gyro bias at the rests", (work2 / "chain.log").read_text(encoding="utf-8").split("rests,imu")[-1])
        self.assertTrue((work2 / "recording_two_rest" / "lidar0001.laz").exists())

    def test_a_kept_stage_made_with_other_arguments_stops_the_chain_and_names_it(self):
        """R14: a stamp per step (its inputs and arguments); a kept output whose stamp differs is refused, and a redone
        fit stage refuses the kept stages after it, before anything runs"""
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        ran = []
        tools = fake_tools(lambda logfile, cmd: ran.append(logfile))
        with mock.patch.object(pc.Chain, "run", tools), mock.patch.object(pc.Chain, "free_memory_gb", return_value=64.0):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "stations,fit"])
            self.assertEqual(ran, ["stations.log", "fit_coarse.log", "fit_settle.log", "fit.log"])
            ran.clear()
            self.run_main([rec, work, "--exe", self.exe, "--steps", "stations,fit"])   # the same: all kept
            self.assertEqual(ran, [])
            with self.assertRaises(SystemExit) as cm:
                self.run_main([rec, work, "--exe", self.exe, "--steps", "fit", "--level5", "20"])
            self.assertIn("fit", str(cm.exception))
            self.assertIn(str(work / "fit"), str(cm.exception))
            self.assertIn("delete", str(cm.exception))
            self.assertEqual(ran, [])
            shutil.rmtree(work / "fit_coarse")
            with self.assertRaises(SystemExit) as cm:
                self.run_main([rec, work, "--exe", self.exe, "--steps", "fit"])
            self.assertIn("fit_settle", str(cm.exception))
            self.assertEqual(ran, [])   # refused before the coarse stage was redone

    def test_a_kept_odometry_or_capture_made_by_another_build_of_dmapper_stops_the_chain(self):
        """R14: the odometry's and the capture's stamps hold the executable's size and time; a stamp written before they
        did, or a rebuilt dMapper, is refused like any other differing stamp, before anything runs"""
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        ran = []
        stamp = lambda u: work / "stamps" / f"{u}.json"   # noqa: E731
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda logfile, cmd: ran.append(logfile))):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])
            ran.clear()
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])   # the same build: kept
            self.assertEqual(ran, [])
            stamps = {u: json.loads(stamp(u).read_text(encoding="utf-8")) for u in ("odometry", "capture")}

            for unit in ("odometry", "capture"):   # a stamp of the old form (the path only): refused, not a crash
                old = dict(stamps[unit], inputs={k: v for k, v in stamps[unit]["inputs"].items() if k != "dMapper"})
                stamp(unit).write_text(json.dumps(old), encoding="utf-8")
                with self.assertRaises(SystemExit) as cm:
                    self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])
                self.assertIn(f"{unit} (", str(cm.exception))
                self.assertIn("input dMapper", str(cm.exception))
                self.assertEqual(ran, [])
                stamp(unit).write_text(json.dumps(stamps[unit]), encoding="utf-8")

            self.exe.write_bytes(b"another build")   # rebuilt at the same path
            for unit in ("odometry", "capture"):
                if unit == "capture":   # the odometry as if redone by the new build: the capture's own stamp is checked
                    redone = dict(stamps["odometry"], inputs=dict(stamps["odometry"]["inputs"], dMapper=pc.file_key(self.exe)))
                    stamp("odometry").write_text(json.dumps(redone), encoding="utf-8")
                with self.assertRaises(SystemExit) as cm:
                    self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])
                self.assertIn(f"{unit} (", str(cm.exception))
                self.assertIn("input dMapper", str(cm.exception))
                self.assertIn("delete", str(cm.exception))
                self.assertEqual(ran, [])

    def test_a_kept_odometry_and_capture_stay_kept_when_dmapper_is_missing_and_the_report_says_so(self):
        """the user's decision (2026-12-04): no executable at its path -> the build is not compared (everything else in
        the stamp is), the odometry and capture are kept, and the step's report line and summary.md say so"""
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        with mock.patch.object(pc.Chain, "run", fake_tools(lambda *x: None)):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "odometry,capture"])
        self.exe.unlink()
        whole = work / "fit" / "trajectory_whole"   # a made-up straight walk for the summary's departure reading
        whole.mkdir(parents=True)
        with open(whole / "trajectory_lio_0.csv", "w") as f:
            f.write("timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23\n")
            for k in range(1200):
                f.write(f"{k * 100000000} 1 0 0 {k * 0.01} 0 1 0 0 0 0 1 0\n")
        (whole / "session_poses.mrp").write_text("1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n")
        summary_only = lambda self_: (self_.write_summary(self_.fit / "trajectory_whole"), "summary.md")[1]   # noqa: E731
        with mock.patch.object(pc.Chain, "run", side_effect=AssertionError("nothing must run")), \
                mock.patch.object(pc.Chain, "measure_step", summary_only):
            self.run_main([rec, work, "--exe", self.exe, "--steps", "capture,measure"])   # the odometry kept, its step not run
        note = f"dMapper's build not checked (executable missing: {self.exe})"
        log = (work / "chain.log").read_text(encoding="utf-8").split("capture,measure")[-1]
        md = (work / "summary.md").read_text(encoding="utf-8")
        for text in (log, md):
            self.assertIn(f"odometry: kept; {note}", text)
            self.assertIn(f"capture: kept: loop_closure_capture.bin exists; {note}", text)

        settings = work / "odometry.toml"   # the rest of the stamp is still compared
        settings.write_text(settings.read_text(encoding="utf-8") + "\n# changed\n", encoding="utf-8")
        with self.assertRaises(SystemExit) as cm:
            self.run_main([rec, work, "--exe", self.exe, "--steps", "capture", "--settings", settings,
                           "--settings-lc", work / "capture.toml"])
        self.assertIn("odometry (", str(cm.exception))
        self.assertIn("input settings", str(cm.exception))
        self.assertNotIn("dMapper", str(cm.exception).split("than now")[0])

    def test_kept_settings_that_differ_from_the_derived_ones_stop_the_chain(self):
        rec = write_recording(self.tmp / "rec")
        work = self.tmp / "work"
        work.mkdir()
        (work / "odometry.toml").write_text("# made with something else\n")
        with self.assertRaises(SystemExit) as cm:
            self.run_main([rec, work, "--exe", self.exe, "--steps", "rests"])
        self.assertIn("odometry.toml", str(cm.exception))


def flat(d):
    return pc.flat_settings(d)


class Settings(unittest.TestCase):
    """design D2: from settings/livox-vertical.toml the derived files equal recording 9's two files in every setting"""

    def test_the_derived_files_equal_recording_9s_settings_in_every_setting(self):
        fixture = json.loads(FIXTURE.read_text(encoding="utf-8"))
        for role in ("odometry", "capture"):
            # [output] is left out: it came after recording 9's files (reflectivity-normalization) and changes no
            # position (outside the odometry settings hash); the user's decision 2026-12-04
            got = {k: v for k, v in flat(tomllib.loads(pc.derive_settings(ROOT / "settings" / "livox-vertical.toml",
                                                                          role))).items() if k[0] != "output"}
            want = {k: v for k, v in flat(fixture[role]["settings"]).items() if k[0] != "output"}
            diff = sorted(str(k) for k in set(got) | set(want) if got.get(k, "<missing>") != want.get(k, "<missing>"))
            self.assertEqual(diff, [], f"{role} ({fixture[role]['file']})")
            for k in want:   # the types too (0.0001 a float, true a bool)
                self.assertIs(type(got[k]), type(want[k]), f"{role} {k}")

    def test_the_two_runs_differ_only_in_the_loop_closure_and_the_fine_time_step(self):
        odo = flat(tomllib.loads(pc.derive_settings(ROOT / "settings" / "livox-vertical.toml", "odometry")))
        cap = flat(tomllib.loads(pc.derive_settings(ROOT / "settings" / "livox-vertical.toml", "capture")))
        self.assertEqual(sorted(k for k in odo if odo[k] != cap.get(k)),
                         [("loop_closure", "loop_closure_fine_time_placement"), ("loop_closure", "use_loop_closure")])
        self.assertFalse(odo[("loop_closure", "use_loop_closure")])
        self.assertFalse(cap[("loop_closure", "loop_closure_fine_time_placement")])

    def test_each_change_carries_a_comment_naming_the_chain(self):
        text = pc.derive_settings(ROOT / "settings" / "livox-vertical.toml", "capture")
        lines = text.splitlines()
        for section, key, _, roles, _ in pc.CHANGES:
            if "capture" not in roles:
                continue
            i = next(i for i, x in enumerate(lines) if x.startswith(f"{key} ="))
            self.assertTrue(lines[i - 1].startswith("# passage chain (capture run):"), key)

    def test_a_setting_or_section_missing_from_the_sensor_file_is_added(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "s.toml"
            p.write_text("[imu_translation]\nimu_acceleration_offset_rw_mps2_sqrt_s = 0.01\nother = 3\n", encoding="utf-8")
            got = flat(tomllib.loads(pc.derive_settings(p, "odometry")))
        self.assertEqual(got[("imu_translation", "imu_acceleration_offset_rw_mps2_sqrt_s")], 0.0001)
        self.assertEqual(got[("imu_translation", "other")], 3)
        self.assertFalse(got[("gyro_bias_estimation", "use_gyro_bias_estimation")])
        self.assertTrue(got[("lidar_odometry_debug_info", "save_odometry_snapshot")])
        self.assertNotIn(("loop_closure", "loop_closure_fine_time_placement"), got)

    def test_the_list_of_changes_is_printed(self):
        txt = pc.changes_text()
        for _, key, _, _, _ in pc.CHANGES:
            self.assertIn(key, txt)


def pose(yaw_deg, p):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = p
    return T


class EndsCarried(unittest.TestCase):
    """design D4 (rec9 extend_and_cloud9.py): the nodes outside the fitted times move rigidly with the edge node"""

    def test_the_ends_follow_the_first_and_the_last_fitted_node_rigidly(self):
        t = np.arange(0.0, 20.0, 0.5)
        start = np.array([pose(2.0 * k, [0.3 * k, 0.1 * np.sin(k), 0.0]) for k in range(len(t))])
        fit = start.copy()
        corr = pose(3.0, [0.2, -0.1, 0.05])
        inside = (t >= 5.0) & (t < 15.0)
        fit[inside] = np.einsum("ij,njk->nik", corr, start[inside])
        for k in np.flatnonzero(~inside):
            fit[k] = pose(40.0, [9.0, 9.0, 9.0])   # what the fit left outside its times must not matter
        P, lines = pc.carry_ends(t, fit, start, 5.0, 15.0)
        self.assertTrue(np.allclose(P[inside], fit[inside]))
        for k in np.flatnonzero(~inside):   # the same rigid correction as the fitted nodes
            self.assertTrue(np.allclose(P[k], corr @ start[k], atol=1e-12), k)
        self.assertEqual(len(lines), 2)
        self.assertIn("10 nodes before the fitted times carried with the node at 5.0 s", lines[0])
        self.assertIn("turned 3.00 deg", lines[0])

    def test_two_different_edge_corrections_are_each_kept(self):
        t = np.arange(0.0, 10.0, 1.0)
        start = np.array([pose(0.0, [k, 0.0, 0.0]) for k in range(len(t))])
        fit = start.copy()
        fit[2] = pose(0.0, [2.0, 0.5, 0.0])
        fit[3:7] = [pose(0.0, [k, 0.2, 0.0]) for k in range(3, 7)]
        fit[7] = pose(10.0, [7.0, -0.3, 0.0])
        P, _ = pc.carry_ends(t, fit, start, 2.0, 8.0)
        self.assertTrue(np.allclose(P[:2, 1, 3], 0.5))           # before: moved with node 2
        self.assertTrue(np.allclose(P[8:, :3, 3], [[7 + np.cos(np.radians(10)) * (k - 7), -0.3 + np.sin(np.radians(10)) * (k - 7), 0] for k in (8, 9)]))


def trajectory(t, xy):
    P = np.zeros((len(t), 3))
    P[:, :2] = xy
    return t, np.tile(np.eye(3), (len(t), 1, 1)), P


class Measures(unittest.TestCase):
    """design D3: the general measures' readers and the summary's straight-axis statement"""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="passage_chain_measures_"))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_a_bent_walk_names_the_straight_axis_measures_as_not_valid(self):
        t = np.arange(0.0, 100.0, 0.1)
        s = np.clip(t - 5.0, 0, 40.0)
        bent = np.column_stack([np.minimum(s, 20.0), np.maximum(s - 20.0, 0.0)])   # 20 m one way, then 20 m at a right angle
        txt = pc.departure_text(pc.rec9.walk_departure(trajectory(t, bent)))
        self.assertIn("not valid here", txt)
        self.assertIn("not straight", txt)
        straight = np.column_stack([s, 0.05 * np.sin(s)])
        txt = pc.departure_text(pc.rec9.walk_departure(trajectory(t, straight)))
        self.assertNotIn("not valid", txt)
        self.assertIn("valid for recording 9 only", txt)

    def made_up_chain(self):
        """a Chain on a made-up work folder whose walked line bends (fit/trajectory_whole written)"""
        work = self.tmp / "work"
        (work / "fit" / "trajectory_whole").mkdir(parents=True)
        t = np.arange(0.0, 100.0, 0.1)
        s = np.clip(t - 5.0, 0, 40.0)
        xy = np.column_stack([np.minimum(s, 20.0), np.maximum(s - 20.0, 0.0)])
        with open(work / "fit" / "trajectory_whole" / "trajectory_lio_0.csv", "w") as f:
            f.write("timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23\n")
            for k in range(len(t)):
                f.write(f"{int(t[k] * 1e9)} 1 0 0 {xy[k, 0]} 0 1 0 {xy[k, 1]} 0 0 1 0\n")
        (work / "fit" / "trajectory_whole" / "session_poses.mrp").write_text("1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n")
        ch = pc.Chain.__new__(pc.Chain)
        ch.rec, ch.work = Path("made-up"), work
        ch.fit_coarse, ch.fit_settle, ch.fit = work / "fit_coarse", work / "fit_settle", work / "fit"
        ch.rest, ch.length, ch.report = ((0.0, 4.0), (96.0, 100.0)), 100.0, ["rests: made up"]
        ch.settings, ch.settings_lc = work / "odometry.toml", work / "capture.toml"
        return ch, work

    def test_a_crash_of_run_health_is_an_error_not_a_verdict(self):
        """R20: run_health's exit 1 is a verdict only with its result line; a traceback (also exit 1) or a missing log
        is an error in the summary"""
        ch, work = self.made_up_chain()
        (work / "odometry.log").write_text("a log\n", encoding="utf-8")

        def crash(cmd, stdout=None, **kw):
            stdout.write("Traceback (most recent call last):\n  File \"run_health.py\", line 1\nKeyError: 'x'\n")
            return mock.Mock(returncode=1)
        with mock.patch.object(pc.subprocess, "run", crash):
            r = ch.measure_step()
        md = (work / "summary.md").read_text(encoding="utf-8")
        self.assertIn("ERROR", r)
        self.assertIn("run_health failed (exit 1", md)
        self.assertIn("not a verdict", md)

        def verdict(cmd, stdout=None, **kw):
            stdout.write("run health: x\n  coverage bend  TRIGGER  1/2\nresult: TRIGGERS; accuracy NOT ASSESSED\n")
            return mock.Mock(returncode=1)
        with mock.patch.object(pc.subprocess, "run", verdict):
            r = ch.measure_step()
        md = (work / "summary.md").read_text(encoding="utf-8")
        self.assertNotIn("ERROR", r)
        self.assertNotIn("run_health failed", md)
        self.assertIn("result: TRIGGERS", md)

        (work / "odometry.log").unlink()
        with mock.patch.object(pc.subprocess, "run", side_effect=AssertionError("no log: run_health must not run")):
            r = ch.measure_step()
        self.assertIn("ERROR", r)
        self.assertIn("odometry.log missing", (work / "summary.md").read_text(encoding="utf-8"))

    def test_the_summary_of_a_bent_walk_says_so(self):
        """write_summary on a made-up work folder whose walked line bends"""
        ch, work = self.made_up_chain()
        ch.write_summary(work / "fit" / "trajectory_whole")
        md = (work / "summary.md").read_text(encoding="utf-8")
        self.assertIn("are not valid here", md)
        self.assertIn("tools/passage_check_rec9.py", md)
        self.assertIn("NOT MEASURED", md)   # no stations, fit or run health files: said, not skipped

    def test_the_summary_reads_the_fit_log_from_the_work_folder(self):
        """the fit step writes fit.log into the work folder, not into fit/ (the gate run of 2026-12-04 found the summary
        saying 'fit.log missing')"""
        ch, work = self.made_up_chain()
        (work / "fit.log").write_text("  along    : sigma median 0.9 cm, largest 7.3 cm; held by the prior at 45 of 1039 knots\n", encoding="utf-8")
        ch.write_summary(work / "fit" / "trajectory_whole")
        md = (work / "summary.md").read_text(encoding="utf-8")
        self.assertIn("held by the prior at 45 of 1039 knots", md)
        self.assertNotIn("fit.log missing", md)

    def test_the_stations_report_is_read_from_their_log(self):
        log = self.tmp / "stations.log"
        log.write_text("\n".join([
            "    join view 1 to 0: shift +1.0 m",
            "    join view 2 to 0: shift +2.0 m",
            "  bridged 35.75-43.75 s (8.0 s without a station): largest sigma 0.54 m at 39.93 s; views not joined inside: view 1 (36.25-36.25 s)",
            "  bridged 60.25-85.25 s (25.0 s without a station): largest sigma 1.99 m at 70.23 s; views not joined inside: view 7 (68.25-68.25 s), view 8 (77.25-77.25 s)",
            "  bridged 91.25-100.25 s (9.0 s without a station): largest sigma 0.65 m at 95.53 s",
            "  placement: travel along the direction from 0.19 to -0.29 m"]), encoding="utf-8")
        got = pc.stations_text(log)
        self.assertEqual(got[0], "2 joins; 3 stretches bridged without a station, largest sigma 1.99 m; 3 views not joined inside a bridge")
        self.assertTrue(got[1].startswith("placement:"))

    def test_the_fit_report_counts_the_slices_not_judged_and_the_knots_held_by_the_prior(self):
        fit = self.tmp / "fit"
        fit.mkdir()
        (fit / "fit.log").write_text("  along    : sigma median 0.9 cm, largest 7.3 cm; held by the prior at 45 of 1039 knots (sigma there: median 2.3 cm)\n", encoding="utf-8")
        rows = ["subject,place,separation,axis,n,signed_m,size_m,p90_m", "later,all,another visit,along,100,0.0,0.0,0.0"]
        for k in range(10):
            rows.append(f'later,"{14 + 2 * k} s, {k} m",another visit,along,{0 if k < 4 else 500},{"nan" if k < 4 else "0.0001"},0.002,0.009')
        rows.append('later,"14 s, 0 m",same pass,along,0,nan,nan,nan')
        (fit / "revisit_check.csv").write_text("\n".join(rows) + "\n")
        got = pc.fit_text(fit / "fit.log", fit / "revisit_check.csv")
        self.assertIn("held by the prior at 45 of 1039 knots", got[0])
        self.assertIn("along: 4 of 10 slices of 2 s not judged against another visit (40 %)", got)

    def test_the_motion_reading_per_level_is_read(self):
        fit = self.tmp / "fit"
        fit.mkdir()
        (fit / "revisit_levels.csv").write_text(
            "level,iterations,settled,by_damping,last_step_m,last_step_deg,last_wanted_m,last_wanted_deg,last_factor,stretch_updates,"
            "stretches_at_rest,stretches_back_and_forth,stretches_still_moving,reading_speed_mps,reading_speed_t,reading_centre_mps2,"
            "reading_centre_t,reading_midway_mps2,reading_midway_t\n"
            "5,30,0,0,0.03039,0.01529,0.03039,0.01529,1,4,26,8,70,1.6944,221.5000,0.1288,173.0000,,\n")
        got = pc.levels_text(fit)
        self.assertEqual(len(got), 1)
        self.assertIn("level 5: 30 updates", got[0])
        self.assertIn("speed 1.69 m/s at 221.5 s", got[0])
        self.assertIn("midway NOT MEASURED", got[0])
        self.assertIn("NOT MEASURED", pc.levels_text(self.tmp / "none")[0])


# ---------------------------------------------------------------- passage-fit-portions group 1 (tasks 1.1, 1.2)

def line_of(waypoints, dt=0.1):
    """a walked line through waypoints [(t, x, y, z)] (straight between them), a node every dt seconds"""
    w = np.array(waypoints, float)
    t = np.arange(w[0, 0], w[-1, 0] + dt / 2, dt)
    return pc.Line(t, np.stack([np.interp(t, w[:, 0], w[:, k]) for k in (1, 2, 3)], axis=1))


def stretch(n, t0, t1):
    return dict(n=n, t0=float(t0), t1=float(t1), direction=(1.0, 0.0), weak=10, placement=f"placement_{n}.csv")


def out_and_back(x0, x1, t0, y=0.0):
    """waypoints of a walk from x0 to x1 and back at 1 m/s starting at t0, along y"""
    d = abs(x1 - x0)
    return [(t0, x0, y, 0.0), (t0 + d, x1, y, 0.0), (t0 + 2 * d, x0, y, 0.0)]


class Portions(unittest.TestCase):
    """design D1, D8; the list of the portions on made-up stretches and walked lines (no capture, no fit)"""

    def test_the_constants_are_the_designs(self):
        r = pc.PortionRule()
        self.assertEqual((r.portion_margin_s, r.portion_margin_min_m, r.portion_margin_max_s, r.end_handle_s),
                         (20.0, 5.0, 60.0, 10.0))
        self.assertEqual(r.same_place_path_m, 10.0)
        self.assertEqual((r.same_place_m, r.same_place_height_m, r.same_place_share, r.visit_gap_s), (3.0, 1.5, 0.2, 12.0))
        import revisit_fit as rf
        self.assertEqual(r.visit_gap_s, rf.Rule().visit_gap_s)   # the chain's "another visit" is the fit's

    def test_one_stretch_walked_out_and_back_is_one_portion_widened_by_the_margin_and_to_be_fitted(self):
        line = line_of([(0, 0, 0, 0), (70, 98, 0, 0), (140, 0, 0, 0)])   # 1.4 m/s out and back
        (p,) = pc.list_portions([stretch(0, 40, 100)], line, (14.0, 130.0))
        self.assertEqual(p["stretches"], [0])
        self.assertAlmostEqual(p["range"][0], 20.0, delta=1e-9)
        self.assertAlmostEqual(p["range"][1], 120.0, delta=1e-9)
        self.assertEqual(p["margins"], [20.0, 20.0])
        self.assertTrue(p["to_fit"])
        self.assertEqual(p["reason"], "to be fitted")
        self.assertGreater(p["pass_share"], 0.6)   # all but the 11 m either side of the turn have another visit 12 s away
        self.assertAlmostEqual(p["memory_gb"], 100.0 * 0.036 * 1.3)
        # the same, cut at the walk between the rests: the range starts where the walk does
        (q,) = pc.list_portions([stretch(0, 20, 100)], line, (14.0, 130.0))
        self.assertEqual(q["range"][0], 14.0)
        self.assertEqual(q["margins"][0], 6.0)
        (r,) = pc.list_portions([stretch(0, 40, 128)], line, (14.0, 130.0))
        self.assertEqual(r["range"][1], 130.0)

    def test_a_slow_walker_has_the_margin_lengthened_until_5_m_are_covered_and_it_stops_at_60_s(self):
        line = line_of([(0, 0, 0, 0), (400, 40, 0, 0)])   # 0.1 m/s: 20 s cover 2 m, 5 m need 50 s
        (p,) = pc.list_portions([stretch(0, 150, 180)], line, (0.0, 400.0))
        self.assertAlmostEqual(p["margins"][0], 50.0, delta=0.15)
        self.assertAlmostEqual(p["margins"][1], 50.0, delta=0.15)
        self.assertGreaterEqual(line.length(p["range"][0], 150.0), 5.0 - 1e-9)
        slower = line_of([(0, 0, 0, 0), (400, 20, 0, 0)])   # 0.05 m/s: 5 m would need 100 s
        (q,) = pc.list_portions([stretch(0, 150, 180)], slower, (0.0, 400.0))
        self.assertEqual(q["margins"], [60.0, 60.0])
        (w,) = pc.list_portions([stretch(0, 150, 180)], line, (0.0, 400.0), pc.PortionRule(portion_margin_min_m=0.0))
        self.assertEqual(w["margins"], [20.0, 20.0])   # no least length: the 20 s of the setting

    def test_one_stretch_walked_once_is_listed_one_pass_not_fitted(self):
        line = line_of([(0, 0, 0, 0), (160, 224, 0, 0)])   # straight on, 1.4 m/s
        (p,) = pc.list_portions([stretch(0, 40, 100)], line, (0.0, 160.0))
        self.assertFalse(p["to_fit"])
        self.assertEqual(p["reason"], "one pass: not fitted")
        self.assertEqual(p["pass_share"], 0.0)
        self.assertAlmostEqual(p["range"][0], 20.0)    # its range is listed all the same
        self.assertIn("one pass: not fitted", pc.portions_text([p])[0])

    def test_two_stretches_80_s_apart_on_the_same_line_are_one_portion_holding_the_80_s_between(self):
        line = line_of([(0, 0, 0, 0), (90, 90, 0, 0), (180, 0, 0, 0)])   # out to 90 m, back: x 30..50 at 30-50 s and at 130-150 s
        ports = pc.list_portions([stretch(0, 30, 50), stretch(1, 130, 150)], line, (5.0, 175.0))
        self.assertEqual(len(ports), 1)
        (p,) = ports
        self.assertEqual(p["stretches"], [0, 1])
        self.assertAlmostEqual(p["range"][0], 10.0)
        self.assertAlmostEqual(p["range"][1], 170.0)
        self.assertTrue(p["to_fit"])

    def test_visits_a_b_a_b_are_one_portion_with_one_range(self):
        line = line_of([(0, 0, 0, 0), (50, 100, 0, 0), (100, 0, 0, 0), (150, 100, 0, 0), (200, 0, 0, 0)])   # 2 m/s between x=0 and 100
        s = [stretch(0, 5, 15), stretch(1, 35, 45), stretch(2, 85, 95), stretch(3, 135, 145)]   # A (x 10-30), B (70-90), A, B
        ports = pc.list_portions(s, line, (0.0, 200.0))
        self.assertEqual(len(ports), 1)
        self.assertEqual(ports[0]["stretches"], [0, 1, 2, 3])
        self.assertEqual(ports[0]["range"], [0.0, 165.0])
        self.assertIn("share a time", ports[0]["notes"][0])

    def test_two_places_80_s_apart_each_walked_out_and_back_are_two_portions_with_their_full_margins(self):
        wp = out_and_back(0, 40, 0) + [(120, 0, 200, 0)] + out_and_back(0, 40, 120, y=200)[1:]   # P, a transit, Q 200 m away
        line = line_of(wp)
        ports = pc.list_portions([stretch(0, 20, 60), stretch(1, 140, 180)], line, (0.0, 200.0))
        self.assertEqual([p["stretches"] for p in ports], [[0], [1]])    # in the order of the walk
        self.assertEqual([p["n"] for p in ports], [1, 2])
        self.assertEqual([p["margins"] for p in ports], [[20.0, 20.0], [20.0, 20.0]])
        self.assertEqual([p["range"] for p in ports], [[0.0, 80.0], [120.0, 200.0]])
        self.assertTrue(all(p["to_fit"] for p in ports))

    def two_places(self, gap_s, walk_end):
        """P (stretch 20-60) and, gap_s of sound walk later, Q (stretch 60+gap_s for 40 s), both out and back"""
        q0 = 60.0 + gap_s
        wp = [(0, 0, 0, 0), (40, 40, 0, 0), (60, 20, 0, 0), (q0, 0, 100, 0), (q0 + 20, 40, 100, 0), (q0 + 40, 0, 100, 0), (walk_end, 0, 100, 0)]
        return line_of(wp), [stretch(0, 20, 60), stretch(1, q0, q0 + 40)]

    def test_two_places_30_s_apart_are_two_portions_whose_ranges_meet_15_s_into_the_sound_walk(self):
        line, s = self.two_places(30.0, 150.0)
        ports = pc.list_portions(s, line, (0.0, 150.0))
        self.assertEqual(len(ports), 2)
        self.assertEqual([p["range"] for p in ports], [[0.0, 75.0], [75.0, 150.0]])   # the middle of 60..90 s
        self.assertEqual([p["margins"] for p in ports], [[20.0, 15.0], [15.0, 20.0]])
        self.assertTrue(all("cut at 75.0 s" in p["notes"][0] for p in ports))
        self.assertEqual(ports[0]["range"][1], ports[1]["range"][0])   # disjoint in time: they meet

    def test_two_places_12_s_apart_are_one_portion(self):
        line, s = self.two_places(12.0, 132.0)
        ports = pc.list_portions(s, line, (0.0, 132.0))
        self.assertEqual(len(ports), 1)
        self.assertEqual(ports[0]["stretches"], [0, 1])
        self.assertEqual(ports[0]["range"], [0.0, 132.0])
        self.assertIn("12.0 s of sound walk", ports[0]["notes"][0])

    def test_20_s_of_sound_walk_between_two_places_is_cut_and_just_under_it_is_joined(self):
        line, s = self.two_places(20.0, 140.0)
        self.assertEqual(len(pc.list_portions(s, line, (0.0, 140.0))), 2)    # each half is the 10 s handle
        line, s = self.two_places(19.5, 139.5)
        self.assertEqual(len(pc.list_portions(s, line, (0.0, 139.5))), 1)

    def test_the_cut_threshold_is_twice_the_handle(self):
        rule = pc.PortionRule(end_handle_s=5.0)
        line, s = self.two_places(10.0, 130.0)
        self.assertEqual(len(pc.list_portions(s, line, (0.0, 130.0), rule)), 2)    # 10 s = twice the 5 s handle: cut
        self.assertEqual(len(pc.list_portions(s, line, (0.0, 130.0))), 1)          # with the 10 s handle it is joined
        line, s = self.two_places(9.5, 129.5)
        self.assertEqual(len(pc.list_portions(s, line, (0.0, 129.5), rule)), 1)    # just under: joined
        line, s = self.two_places(10.0, 130.0)
        a, b = pc.list_portions(s, line, (0.0, 130.0), rule)
        self.assertEqual(a["range"][1], 65.0)                                       # the middle of 60..70 s
        self.assertEqual(a["margins"][1], 5.0)

    def test_a_pause_inside_a_stretch_walked_once_is_not_a_second_visit(self):
        # 0.25 m/s to x=10, 30 s standing there, on: the stretch has 6 m of its 7.5 m of path within 3 m of the standing nodes
        line = line_of([(0, 0, 0, 0), (40, 10, 0, 0), (70, 10, 0, 0), (110, 20, 0, 0)])
        (p,) = pc.list_portions([stretch(0, 30, 90)], line, (0.0, 110.0))
        self.assertFalse(p["to_fit"])
        self.assertEqual(p["reason"], "one pass: not fitted")
        self.assertEqual(p["pass_share"], 0.0)
        # without the path condition the pause would have been taken for a second visit
        ts, ps = line.samples(30, 90, 0.25)
        tr, pr = line.dense(10.0, 110.0, 0.25)
        self.assertGreater(pc.near_places(ts, ps, tr, pr, pc.PortionRule(), min_dt=12.0).mean(), 0.2)

    def test_a_very_slow_walker_through_a_stretch_walked_once_is_one_pass(self):
        line = line_of([(0, 0, 0, 0), (400, 40, 0, 0)])    # 0.1 m/s
        (p,) = pc.list_portions([stretch(0, 150, 180)], line, (0.0, 400.0))
        self.assertFalse(p["to_fit"])
        self.assertEqual(p["reason"], "one pass: not fitted")

    def test_a_pause_beside_a_passage_does_not_group_it_either(self):
        line = line_of([(0, 0, 0, 0), (60, 60, 0, 0), (120, 60, 0.5, 0), (180, 60, 0.5, 0)])   # walk, then 120 s standing 0.5 m off its end
        self.assertFalse(pc.same_place(line, stretch(0, 0, 60), stretch(1, 120, 180), pc.PortionRule())[0])

    def test_no_merging_when_the_margins_do_not_overlap(self):
        line, s = self.two_places(12.0, 132.0)
        ports = pc.list_portions(s, line, (0.0, 132.0), pc.PortionRule(portion_margin_s=5.0, portion_margin_min_m=0.0))
        self.assertEqual([p["range"] for p in ports], [[15.0, 65.0], [67.0, 117.0]])   # 12 s apart, 5 s margins: two portions

    def test_a_walker_who_stands_for_60_s_beside_another_passage_is_not_grouped(self):
        """the share is over path, not time: stretch 1 stands 60 s within 3 m of stretch 0's line and then walks away"""
        wp = [(0, 0, 0, 0), (40, 40, 0, 0), (60, 20, 0, 0), (100, 20, 2, 0), (160, 20, 2, 0), (170, 20, 16, 0), (190, 20, 16, 0)]
        line = line_of(wp)
        s0, s1 = stretch(0, 20, 60), stretch(1, 100, 170)
        rule = pc.PortionRule(portion_margin_min_m=0.0)
        together, share = pc.same_place(line, s0, s1, rule)
        self.assertFalse(together)
        self.assertLess(share, 0.2)                       # about 1 m of 14 m of path
        ports = pc.list_portions([s0, s1], line, (0.0, 190.0), rule)
        self.assertEqual([p["stretches"] for p in ports], [[0], [1]])
        # and by time it would have been: 60 s of its 70 s lie at the place
        ts, ps = np.array([100.0, 130.0, 160.0]), np.array([[20, 2, 0.0]] * 3)
        self.assertTrue(pc.near_places(ts, ps, line.t, line.pos, rule).all())

    def test_lines_that_only_touch_or_lie_apart_are_not_one_place_and_close_ones_are(self):
        rule = pc.PortionRule()
        cross = line_of([(0, 0, 0, 0), (40, 40, 0, 0), (41, 40, 0, 0), (81, 40, -40, 0)])   # the second leaves the first at a right angle
        self.assertFalse(pc.same_place(cross, stretch(0, 0, 40), stretch(1, 41, 81), rule)[0])
        parallel = line_of([(0, 0, 0, 0), (40, 40, 0, 0), (41, 40, 5, 0), (81, 0, 5, 0)])
        self.assertFalse(pc.same_place(parallel, stretch(0, 0, 40), stretch(1, 41, 81), rule)[0])    # 5 m apart
        near = line_of([(0, 0, 0, 0), (40, 40, 0, 0), (41, 40, 2, 0), (81, 0, 2, 0)])
        self.assertTrue(pc.same_place(near, stretch(0, 0, 40), stretch(1, 41, 81), rule)[0])    # 2 m apart: one place
        above = line_of([(0, 0, 0, 0), (40, 40, 0, 0), (41, 40, 0, 2), (81, 0, 0, 2)])
        self.assertFalse(pc.same_place(above, stretch(0, 0, 40), stretch(1, 41, 81), rule)[0])  # 2 m above: another level

    def test_no_stretch_is_no_portion_and_the_text_says_nothing_is_fitted(self):
        self.assertEqual(pc.list_portions([], line_of([(0, 0, 0, 0), (10, 1, 0, 0)]), (0.0, 10.0)), [])
        self.assertIn("nothing is fitted", pc.portions_text([])[0])
        self.assertEqual(pc.portions_rows([]), [])

    def test_the_ranges_of_a_walk_are_ordered_disjoint_and_inside_the_walk(self):
        line, s = self.two_places(30.0, 150.0)
        for walk in ((0.0, 150.0), (5.0, 140.0)):
            ports = pc.list_portions(s, line, walk)
            self.assertEqual([p["n"] for p in ports], list(range(1, len(ports) + 1)))
            for p in ports:
                self.assertGreaterEqual(p["range"][0], walk[0])
                self.assertLessEqual(p["range"][1], walk[1])
                self.assertLessEqual(p["range"][0], p["span"][0])
                self.assertGreaterEqual(p["range"][1], p["span"][1])
            for a, b in zip(ports, ports[1:]):
                self.assertLessEqual(a["range"][1], b["range"][0])

    def test_the_rows_and_the_log_give_range_stretches_fit_and_memory(self):
        line = line_of([(0, 0, 0, 0), (70, 98, 0, 0), (140, 0, 0, 0)])
        ports = pc.list_portions([stretch(0, 40, 100)], line, (14.0, 130.0))
        (row,) = pc.portions_rows(ports)
        got = dict(zip(pc.PORTION_COLUMNS, row))
        self.assertEqual((got["portion"], got["range_t0"], got["range_t1"], got["stretches"], got["to_fit"]), (1, "20.000", "120.000", "0", "yes"))
        self.assertEqual(got["memory_gb"], "4.68")
        text = "\n".join(pc.portions_text(ports, free_gb=31.0))
        self.assertIn("portion 1: range 20.0-120.0 s", text)
        self.assertIn("memory about 4.7 GB (free 31.0 GB)", text)
        self.assertIn("1 portion(s), 1 to be fitted, 0 not fitted", text)


class StretchesFile(unittest.TestCase):
    """task 1.1: passage_stations.py writes stretches.csv; main runs on a stand-in Run (no capture, no points)"""

    D = np.array([1.0, 0.0, 0.0])
    TURNED = np.array([np.cos(np.radians(60)), np.sin(np.radians(60)), 0.0])

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="stretches_test_"))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def fake_run(self, ratio, axes):
        import types
        n = len(ratio)
        rd = dict(W=n, present=np.ones(n, bool), rest=np.zeros(n, bool), ratio=np.asarray(ratio, float),
                  weak=np.asarray(axes, float), dur=np.full(n, 0.36))
        run = types.SimpleNamespace()
        run.cap = types.SimpleNamespace(readings=rd, node_pose=np.tile(np.eye(4), (int(n * 3.6), 1, 1)))
        run.W, run.start, run.end = n, np.arange(n) * 0.36, (np.arange(n) + 1) * 0.36
        run.t = np.arange(int(n * 3.6)) * 0.1
        return run

    @staticmethod
    def refined(first):
        a = 0.123456789 + 0.01 * first   # what the faces turned the weak axis to: digits the weak axis does not have
        return np.array([np.cos(a), np.sin(a), 0.0])

    def run_main(self, run, args):
        """ps.main on the stand-in run; the placement is a bump of 0.5 m along the refined direction inside each stretch"""
        import passage_stations as ps
        written = {}

        def fake_stretch(run_, s, rule, standing_at, leave_out=None, log=print, speeds=False, cache=None):
            grid = run_.start[s["first"]] + np.arange(0.0, 10.8, 0.1)
            moved = 0.5 * np.sin(np.pi * np.arange(len(grid)) / (len(grid) - 1)) ** 2
            moved[-1] = 0.0
            return dict(grid=grid, x=moved, along=np.zeros(len(grid)), sigma=np.full(len(grid), 0.1), used=[], residuals=[],
                        kind=["walk"] * (len(grid) - 1), faces=[], s=dict(s, direction=self.refined(s["first"])))

        def fake_write(d, P, folder):
            written["P"], written["folder"] = P, folder
        with mock.patch.object(ps, "Run", lambda cap, rec: run), mock.patch.object(ps, "standing_reader", lambda rec: (lambda t: np.zeros(len(t), bool))), \
                mock.patch.object(ps, "run_stretch", fake_stretch), mock.patch.object(ps.ft, "write_trajectory", fake_write), \
                contextlib.redirect_stdout(io.StringIO()):
            ps.main(["capture.bin", "recording", *[str(x) for x in args]])
        return written

    def two_stretches(self):
        return self.fake_run([0.01] * 60, [self.D] * 30 + [self.TURNED] * 30)

    def test_two_stretches_are_two_rows_with_their_times_weak_windows_and_placement_files(self):
        run = self.two_stretches()
        out = self.tmp / "out"
        self.run_main(run, ["--out", out])
        rows = pc.read_rows(out / "stretches.csv")
        self.assertEqual(len(rows), 2)
        self.assertEqual(list(rows[0]), ["stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"])
        self.assertEqual([r["stretch"] for r in rows], ["0", "1"])
        self.assertEqual(float(rows[0]["t_first"]), run.start[0])
        self.assertEqual(float(rows[0]["t_last"]), run.end[29])
        self.assertEqual(float(rows[1]["t_first"]), run.start[30])
        self.assertEqual(float(rows[1]["t_last"]), run.end[59])
        self.assertEqual([r["weak_windows"] for r in rows], ["30", "30"])
        self.assertEqual([r["placement_file"] for r in rows], ["placement_0.csv", "placement_1.csv"])
        for r in rows:
            self.assertTrue((out / r["placement_file"]).is_file())
        rows_read = pc.read_stretches(out)   # the chain's reader
        self.assertEqual([s["n"] for s in rows_read], [0, 1])
        self.assertEqual((rows_read[1]["t0"], rows_read[1]["t1"], rows_read[1]["weak"]), (run.start[30], run.end[59], 30))

    def test_the_direction_in_the_file_is_the_one_the_placement_used_to_the_last_digit(self):
        run = self.two_stretches()
        out = self.tmp / "out"
        written = self.run_main(run, ["--out", out, "--trajectory"])
        rows = pc.read_stretches(out)
        for s, first in zip(rows, (0, 30)):
            d = self.refined(first)
            self.assertEqual(s["direction"], (float(d[0]), float(d[1])))   # equal floats, no rounding
            self.assertNotEqual(s["direction"][0], round(s["direction"][0], 6))   # and it does carry the digits
        text = (out / "stretches.csv").read_text().splitlines()[1].split(",")
        self.assertEqual(text[3], repr(float(self.refined(0)[0])))
        # the nodes were moved along that very direction (the written trajectory), not along the weak axis
        move = written["P"][:, :3, 3]
        for first, sel in ((0, run.t < 10.8), (30, run.t >= 10.8)):
            k = np.flatnonzero(sel)[np.argmax(np.linalg.norm(move[sel], axis=1))]
            self.assertGreater(np.linalg.norm(move[k]), 0.4)
            self.assertTrue(np.allclose(move[k] / np.linalg.norm(move[k]), self.refined(first), atol=1e-12))
        self.assertEqual(written["folder"], out / "trajectory")

    def test_no_stretch_is_the_header_only_and_the_trajectory_is_untouched(self):
        run = self.fake_run([0.5] * 40, [self.D] * 40)
        out = self.tmp / "out"
        written = self.run_main(run, ["--out", out, "--trajectory"])
        text = (out / "stretches.csv").read_text().splitlines()
        self.assertEqual(text, ["stretch,t_first,t_last,direction_x,direction_y,weak_windows,placement_file"])
        self.assertEqual(pc.read_stretches(out), [])
        self.assertTrue(np.array_equal(written["P"], run.cap.node_pose))
        self.assertEqual(sorted(x.name for x in out.iterdir()), ["stretches.csv"])

    def test_one_stretch_asked_for_writes_its_own_row_only(self):
        out = self.tmp / "out"
        self.run_main(self.two_stretches(), ["--out", out, "--stretch", "1"])
        self.assertEqual([s["n"] for s in pc.read_stretches(out)], [1])

    def test_without_out_nothing_is_written(self):
        self.run_main(self.two_stretches(), [])
        self.assertEqual(list(self.tmp.iterdir()), [])

    def test_the_chains_reader_refuses_a_file_that_is_not_the_stations(self):
        (self.tmp / "stretches.csv").write_text("a,b\n1,2\n")
        with self.assertRaises(ValueError):
            pc.read_stretches(self.tmp)
        with self.assertRaises(ValueError):
            pc.read_stretches(self.tmp / "nowhere")


class PortionsStep(unittest.TestCase):
    """task 1.2: the chain's step `portions` behind --portions, with the stand-in programs"""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="passage_portions_test_"))
        self.exe = self.tmp / "dMapper.exe"
        self.exe.write_bytes(b"")
        self.rec = write_recording(self.tmp / "rec")     # rests 0-10 s and 110-120 s: the walk is 12-108.5 s
        self.work = self.tmp / "work"
        self.line = line_of([(0, 0, 0, 0), (60, 84, 0, 0), (120, 0, 0, 0)])   # out and back at 1.4 m/s

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def tools(self, record, rows=None, with_file=True):
        """fake_tools, and the stations' stretches.csv (written with the stations' own writer) when with_file"""
        base = fake_tools(record)

        def run(self_, cmd, logfile, **kw):
            r = base(self_, cmd, logfile, **kw)
            if logfile == "stations.log" and with_file:
                import passage_stations as ps
                cmd = [str(c) for c in cmd]
                ps.write_stretches(Path(cmd[cmd.index("--out") + 1]), rows or [])
            return r
        return run

    ROW = [0, "40.0", "80.0", "1.0", "0.0", 30, "placement_0.csv"]

    def run_main(self, args, rows=None, with_file=True):
        ran = []
        out = io.StringIO()
        with mock.patch.object(pc.Chain, "run", self.tools(lambda logfile, cmd: ran.append(logfile), rows, with_file)), \
                mock.patch.object(pc.Chain, "walked_line", lambda self_: self.line), \
                mock.patch.object(pc.Chain, "free_memory_gb", return_value=32.0), contextlib.redirect_stdout(out):
            pc.main([str(x) for x in (self.rec, self.work, "--exe", self.exe, *args)])
        return out.getvalue(), ran

    def test_with_portions_the_chain_lists_them_and_stops_with_a_line_saying_the_fit_is_not_built(self):
        out, ran = self.run_main(["--portions"], rows=[self.ROW])
        self.assertEqual(ran, ["odometry.log", "capture.log", "stations.log"])   # no fit, no cloud, no measures
        rows = pc.read_rows(self.work / "portions.csv")
        self.assertEqual(len(rows), 1)
        self.assertEqual(list(rows[0]), pc.PORTION_COLUMNS)
        self.assertEqual((rows[0]["range_t0"], rows[0]["range_t1"], rows[0]["to_fit"]), ("20.000", "100.000", "yes"))
        self.assertIn("portion 1: range 20.0-100.0 s", out)
        self.assertIn("the fit per portion is not built yet", out)
        log = (self.work / "chain.log").read_text(encoding="utf-8")
        self.assertIn("portion 1: range 20.0-100.0 s", log)
        self.assertIn("portions: 1 stretch(es), 1 portion(s), 1 to be fitted", log)
        self.assertFalse((self.work / "fit").exists() or (self.work / "fit_coarse").exists())
        self.assertFalse((self.work / "summary.md").exists())

    def test_a_second_run_keeps_the_steps_and_writes_the_same_list(self):
        self.run_main(["--portions"], rows=[self.ROW])
        first = (self.work / "portions.csv").read_text()
        out, ran = self.run_main(["--portions"], rows=[self.ROW])
        self.assertEqual(ran, [])
        self.assertEqual((self.work / "portions.csv").read_text(), first)

    def test_no_stretch_is_a_header_only_list_and_a_line_that_says_nothing_is_fitted(self):
        out, ran = self.run_main(["--portions"], rows=[])
        self.assertEqual((self.work / "portions.csv").read_text().splitlines(), [",".join(pc.PORTION_COLUMNS)])
        self.assertIn("no blind stretch: no portion, nothing is fitted", out)
        self.assertIn("0 stretch(es), 0 portion(s), 0 to be fitted", out)

    def test_a_stretch_walked_once_is_listed_not_fitted(self):
        self.line = line_of([(0, 0, 0, 0), (120, 168, 0, 0)])
        out, _ = self.run_main(["--portions"], rows=[self.ROW])
        (row,) = pc.read_rows(self.work / "portions.csv")
        self.assertEqual((row["to_fit"], row["reason"]), ("no", "one pass: not fitted"))
        self.assertIn("one pass: not fitted", out)

    def test_stations_without_stretches_csv_stop_the_chain_and_name_what_to_delete(self):
        with self.assertRaises(SystemExit) as cm:
            self.run_main(["--portions"], with_file=False)
        msg = str(cm.exception)
        self.assertIn("stretches.csv", msg)
        self.assertIn(str(self.work / "stations"), msg)
        self.assertIn("delete", msg)
        self.assertFalse((self.work / "portions.csv").exists())

    def test_no_stations_result_stops_the_chain(self):
        with self.assertRaises(SystemExit) as cm:
            self.run_main(["--portions", "--steps", "portions"], rows=[self.ROW])   # the rests are made, the stations are not
        self.assertIn("stations' result", str(cm.exception))
        self.assertFalse((self.work / "portions.csv").exists())

    def test_steps_after_the_list_are_refused_with_portions_and_the_step_is_unknown_without_it(self):
        for steps in ("stations,fit", "cloud", "portions,measure"):
            with self.assertRaises(SystemExit) as cm:
                self.run_main(["--portions", "--steps", steps], rows=[self.ROW])
            self.assertIn("not built yet", str(cm.exception))
        with self.assertRaises(SystemExit) as cm:
            self.run_main(["--steps", "portions"], rows=[self.ROW])
        self.assertIn("unknown step portions", str(cm.exception))
        self.assertFalse((self.work / "portions.csv").exists())

    def test_a_constant_is_changed_with_portion_set_and_the_change_is_logged(self):
        out, _ = self.run_main(["--portions", "--portion-set", "portion_margin_s=5"], rows=[self.ROW])
        (row,) = pc.read_rows(self.work / "portions.csv")
        self.assertEqual((row["range_t0"], row["range_t1"]), ("35.000", "85.000"))   # 5 s of a 1.4 m/s walk cover 7 m: no lengthening
        self.assertIn("portion constants changed: portion_margin_s=5", out)
        for bad in ("nonsense=1", "portion_margin_s=x", "portion_margin_s"):
            with self.assertRaises(SystemExit) as cm:
                self.run_main(["--portions", "--portion-set", bad, "--steps", "portions"], rows=[self.ROW])
            self.assertIn("--portion-set", str(cm.exception))
        with self.assertRaises(SystemExit) as cm:
            self.run_main(["--portion-set", "portion_margin_s=5"], rows=[self.ROW])
        self.assertIn("needs --portions", str(cm.exception))

    def test_without_portions_the_chain_is_the_chain_of_before(self):
        self.assertEqual(pc.STEPS, ("rests", "imu", "odometry", "capture", "stations", "fit", "cloud", "measure"))
        a = pc.parse(["rec", "work"])
        self.assertFalse(a.portions)
        self.assertEqual(a.portion_set, [])
        self.assertEqual(a.steps, ",".join(pc.STEPS))
        self.assertEqual(pc.UNITS, ("rests", "imu", "odometry", "capture", "stations", "fit_coarse", "fit_settle", "fit",
                                    "cloud_fit", "cloud_stations"))
        self.assertEqual(pc.NEEDED_TOOLS, ("passage_stations.py", "revisit_fit.py", "cloud_from_trajectory.py", "run_health.py"))


if __name__ == "__main__":
    unittest.main()
