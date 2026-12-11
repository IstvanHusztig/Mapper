"""Tests of the solve probes' row form, registry, grouping, probes, converters and queries (OpenSpec change
per-term-probes, group 1: tools/probe_lib.py, tools/term_probes.py, tools/probes/). Pure Python, made-up solves with
known answers; the fixtures under tests/data/term_probes/ are excerpts of two real tables, read once.

    python -B -m unittest tests.test_term_probes -v
"""
import argparse
import contextlib
import hashlib
import io
import json
import math
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import probe_lib as pl  # noqa: E402
import term_probes as tp  # noqa: E402

DATA = ROOT / "tests" / "data" / "term_probes"


# ---------------------------------------------------------------------------------------------------------------
# Made-up solves in design D1's shape
# ---------------------------------------------------------------------------------------------------------------

def planted(moves, times, rotations=None, limits=(), travel=(1.0, 0.0, 0.0), stage="fit", run="A", recording="rec",
            level=1, update=1, items=None, own_equations=False, extra_columns=()):
    """A solve whose sources' shares are known: every source has N_s = I and g_s = S * its move, so N = S I and the
    source's share of the solved step is exactly its move. moves {source: (T, 3) world translation}; rotations
    {source: (T, 3) rotation vector [rad]}; limits [(name, (T,) factor per node)], applied in order."""
    T = len(times)
    kinds = ["x", "y", "z"] + (["rx", "ry", "rz"] if rotations else [])
    columns = [pl.Column(k, node=i) for i in range(T) for k in kinds]
    columns += [pl.Column(k) for k in extra_columns]
    n = len(columns)
    names = list(moves)
    S = len(names)
    vecs = {}
    for name in names:
        v = np.zeros(n)
        m = np.asarray(moves[name], dtype=float).reshape(T, 3)
        r = np.asarray(rotations[name], dtype=float).reshape(T, 3) if rotations else None
        for i in range(T):
            base = i * len(kinds)
            v[base:base + 3] = m[i]
            if r is not None:
                v[base + 3:base + 6] = r[i]
        vecs[name] = v
    sources = [pl.Source(name, normal=np.eye(n), gradient=S * vecs[name], items=(items or {}).get(name, []))
               for name in names]
    solved = sum(vecs.values())
    lim = []
    for name, per_node in limits:
        f = np.ones(n)
        for i in range(T):
            f[i * len(kinds):(i + 1) * len(kinds)] = per_node[i]
        lim.append((name, f))
    take = np.ones(n)
    for _, f in lim:
        take = take * f
    extra = {}
    if own_equations:
        extra = dict(normal=S * np.eye(n), gradient=S * solved)
    return pl.Snapshot(producer="revisit_fit", run=run, settings_hash="h0", commit="c0", stage=stage,
                       times=np.asarray(times, dtype=float), travel=np.tile(travel, (T, 1)), columns=columns,
                       sources=sources, solved=solved, applied=solved * take, limits=lim,
                       solve=dict(level=level, update=update), recording=recording, **extra)


def along(values):
    return np.array([[v, 0.0, 0.0] for v in values])


def rows_where(rows, **kv):
    return [r for r in rows if all(r[k] == v for k, v in kv.items())]


def one(rows, **kv):
    found = rows_where(rows, **kv)
    if len(found) != 1:
        raise AssertionError(f"{len(found)} rows for {kv}")
    return found[0]


def options(**kv):
    base = dict(range=None, unknown=None, top=20, last=3, all_quantities=False)
    base.update(kv)
    return argparse.Namespace(**base)


def query(name, inputs, **kv):
    return tp.find_queries()[name].query(inputs, options(**kv))


def folder_digest(folder):
    h = hashlib.sha256()
    for p in sorted(Path(folder).rglob("*.py")):
        h.update(p.relative_to(folder).as_posix().encode())
        h.update(p.read_bytes())
    return h.hexdigest()


def text_of(table):
    return tp.format_table(table)


# ---------------------------------------------------------------------------------------------------------------
# 1.1 The row form and its writer (D6)
# ---------------------------------------------------------------------------------------------------------------

class TermProbeRowForm(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_round_trip_writes_and_reads_every_column(self):
        row = pl.make_row(producer="revisit_fit", run="r1", settings_hash="abc123", commit="eff3e82", stage="fit",
                          level=2, update=3, window=17, state="result", iteration=4, t0=146.2, t1=148.0 + 1e-13,
                          probe="pairs", source="pairs of another visit, along", item=pl.item_text(id="p7", partner="s9"),
                          unknown="yaw", quantity="pull", value=-0.1 + 1e-17, unit="deg")
        pl.write_rows(self.tmp / "probe_rows.csv", [row])
        back = pl.read_rows(self.tmp / "probe_rows.csv")
        self.assertEqual(back, [row])
        self.assertEqual(list(back[0]), pl.COLUMNS)

    def test_absent_value_is_no_row_and_reads_not_measured(self):
        snap = planted({"A": along([0.1, 0.2])}, [0.5, 1.0])          # no rotation, bias or offset unknowns
        rows = tp.run_probes([snap], ["share"])
        self.assertFalse([r for r in rows if r["unknown"] in pl.ROTATION + pl.BIAS + pl.OFFSET])
        bad = pl.make_row(producer="p", run="r", settings_hash="h", commit="c", probe="share", quantity="share",
                          unknown="along", value=float("nan"), t0=0.0, t1=1.0)
        with self.assertRaises(pl.RowFormError):
            pl.write_rows(self.tmp / "x.csv", [bad])
        text = text_of(query("who", [rows]))
        self.assertIn("NOT MEASURED (no rows): roll, pitch, yaw, bias_x", text)
        self.assertIn("offset_z", text)

    def test_settings_hash_and_commit_in_every_row(self):
        snap = planted({"A": along([0.1])}, [0.5])
        rows = tp.run_probes([snap], ["share"])
        self.assertTrue(all(r["settings_hash"] == "h0" and r["commit"] == "c0" for r in rows))
        rows[1]["commit"] = ""
        with self.assertRaises(pl.RowFormError):
            pl.write_rows(self.tmp / "x.csv", rows)

    def test_adding_a_probe_adds_rows_and_no_columns(self):
        snap = planted({"A": along([1.0, 0.2]), "B": along([-0.9, 0.1])}, [0.5, 2.5])
        pl.write_rows(self.tmp / "a.csv", tp.run_probes([snap], ["share"]))
        pl.write_rows(self.tmp / "b.csv", tp.run_probes([snap], ["share", "fight"]))
        a, b = (self.tmp / "a.csv").read_text().splitlines(), (self.tmp / "b.csv").read_text().splitlines()
        self.assertEqual(a[0], b[0])
        self.assertGreater(len(b), len(a))
        self.assertEqual(a, b[:len(a)])
        self.assertTrue(rows_where(pl.read_rows(self.tmp / "b.csv"), probe="fight"))


# ---------------------------------------------------------------------------------------------------------------
# 1.2 The registry (D3)
# ---------------------------------------------------------------------------------------------------------------

COUNTING_PROBE = '''"""nodes_count: a test probe: one row per solve with its number of nodes."""
NAME = "nodes_count"
READS = ["snapshot"]
CALLS = []


def probe(snapshot, wanted):
    CALLS.append(1)
    t0, t1 = snapshot.span
    return [dict(t0=t0, t1=t1, source="", item="", unknown="", quantity="nodes_seen", value=float(len(snapshot.times)),
                 unit="nodes")]
'''


class TermProbeRegistry(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        shutil.copytree(tp.PROBES_DIR, self.tmp / "probes", ignore=shutil.ignore_patterns("__pycache__"))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_a_probe_file_dropped_into_the_folder_is_found_and_run(self):
        before = folder_digest(tp.PROBES_DIR)
        (self.tmp / "probes" / "nodes_count.py").write_text(COUNTING_PROBE)
        snap = planted({"A": along([0.1, 0.2, 0.3])}, [0.5, 1.0, 1.5])
        rows = tp.run_probes([snap], ["nodes_count"], probes_dir=self.tmp / "probes")
        self.assertEqual(one(rows, probe="nodes_count")["value"], 3.0)
        self.assertEqual(folder_digest(tp.PROBES_DIR), before)
        self.assertNotIn("nodes_count", tp.find_probes())

    def test_fight_without_share_computes_share_first_and_equals_written_share(self):
        snap = planted({"A": along([1.0, 0.3, 0.5]), "B": along([-0.99, 0.2, -0.6])}, [0.5, 2.5, 4.5])
        fight_only = tp.run_probes([snap], ["fight"])
        self.assertEqual({r["probe"] for r in fight_only}, {"run_info", "fight"})
        pl.write_rows(self.tmp / "share.csv", tp.run_probes([snap], ["share"]))
        share_back = [r for r in pl.read_rows(self.tmp / "share.csv") if r["probe"] == "share"]
        from_written = pl.with_meta(pl.fight_rows(share_back), snap, "fight")
        self.assertEqual([r for r in fight_only if r["probe"] == "fight"], from_written)
        self.assertTrue(from_written)

    def test_dependencies_are_ordered(self):
        probes = tp.find_probes()
        self.assertEqual(tp.probe_order(["fight", "step_taken"], probes), ["share", "fight", "step_taken"])

    def test_misspelled_probe_stops_before_any_work_with_the_names(self):
        (self.tmp / "probes" / "nodes_count.py").write_text(COUNTING_PROBE)
        probes = tp.find_probes(self.tmp / "probes")
        snap = planted({"A": along([0.1])}, [0.5])
        with self.assertRaises(tp.UnknownName) as e:
            tp.run_probes([snap], ["nodes_count", "shar"], probes=probes)
        self.assertEqual(probes["nodes_count"].CALLS, [])
        for name in ("share", "fight", "step_taken", "partner_switch", "pairs"):
            self.assertIn(name, str(e.exception))

    def test_misspelled_query_stops_before_reading_with_the_names(self):
        with self.assertRaises(tp.UnknownName) as e:
            tp.run_query("whoo", [str(self.tmp / "does_not_exist.csv")])
        for name in ("who", "fights", "dominates", "taken", "compare", "course", "warn"):
            self.assertIn(name, str(e.exception))
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertEqual(tp.main(["whoo", "x.csv"]), 2)
        self.assertIn("the known query names are", err.getvalue())


# ---------------------------------------------------------------------------------------------------------------
# 1.3 Ranges and stretches (D5)
# ---------------------------------------------------------------------------------------------------------------

class TermProbeStretches(unittest.TestCase):
    def _sums(self, rows):
        return {(r["source"], r["quantity"], r["unknown"], r["t0"]): r["value"] for r in rows
                if r["probe"] == "share" and r["quantity"] != "nodes"}

    def _check(self, snap, exact):
        fine = tp.run_probes([snap], ["share"], stretch_s=0.2)
        coarse = tp.run_probes([snap], ["share"], stretch_s=2.0)
        fine_n = {r["t0"]: r["value"] for r in fine if r["quantity"] == "nodes"}
        coarse_n = {r["t0"]: r["value"] for r in coarse if r["quantity"] == "nodes"}
        for t0, n in coarse_n.items():
            self.assertEqual(sum(v for t, v in fine_n.items() if t0 <= t < t0 + 2.0 - 1e-9), n)
        f = self._sums(fine)
        checked = 0
        for (src, q, u, t0), v in self._sums(coarse).items():
            parts = [w for (s2, q2, u2, t2), w in f.items() if (s2, q2, u2) == (src, q, u) and t0 <= t2 < t0 + 2.0 - 1e-9]
            total = math.fsum(parts)
            if exact:
                self.assertEqual(total, v)
            else:
                self.assertLessEqual(abs(total - v), 1e-12 * max(1.0, abs(v)))
            checked += 1
        self.assertGreater(checked, 20)

    def test_fine_stretches_sum_to_the_two_second_rows(self):
        rng = np.random.default_rng(7)
        times = np.arange(0.0, 10.0, 0.05) + 146.0
        snap = planted({"A": rng.normal(size=(len(times), 3)), "B": rng.normal(size=(len(times), 3))}, times,
                       limits=[("cap", rng.uniform(0.2, 1.0, len(times)))], travel=(0.6, 0.8, 0.0))
        self._check(snap, exact=False)

    def test_fine_stretches_sum_exactly_for_exact_values(self):
        rng = np.random.default_rng(8)
        times = np.arange(0.0, 6.0, 0.05) + 146.0
        snap = planted({"A": rng.integers(-64, 64, size=(len(times), 3)) / 1024.0,
                        "B": rng.integers(-64, 64, size=(len(times), 3)) / 1024.0}, times)
        self._check(snap, exact=True)

    def test_default_stretch_is_two_seconds(self):
        snap = planted({"A": along([0.1, 0.2, 0.3])}, [0.5, 1.9, 2.1])
        rows = tp.run_probes([snap], ["share"])
        self.assertEqual(sorted({(r["t0"], r["t1"]) for r in rows if r["probe"] == "share"}), [(0.0, 2.0), (2.0, 4.0)])

    def test_a_range_keeps_only_overlapping_solves_and_nodes(self):
        a = planted({"A": along([0.1, 0.2])}, [0.5, 1.5], update=1)
        b = planted({"A": along([0.1, 0.2, 0.3])}, [147.0, 148.5, 151.0], update=2)
        rows = tp.run_probes([a, b], ["share"], t_range=(147.5, 150.0))
        shares = [r for r in rows if r["probe"] == "share"]
        self.assertEqual({r["update"] for r in shares}, {2})
        self.assertEqual({r["t0"] for r in shares}, {148.0})
        self.assertEqual(one(shares, quantity="nodes")["value"], 1.0)

    def test_pair_probe_without_range_warns_and_stops_at_ten_thousand_rows(self):
        items = [pl.Item(id=f"p{i}", gradient=(np.array([0]), np.array([0.001])), node=0, partner="s1", weight=1.0)
                 for i in range(2000)]
        snap = planted({"A": along([0.1, 0.2])}, [0.5, 1.5], items={"A": items})
        said = []
        rows = tp.run_probes([snap], ["pairs"], warn=said.append)
        self.assertEqual(len([r for r in rows if r["probe"] == "pairs"]), pl.MAX_ROWS_PER_SOLVE)
        self.assertTrue(any("no range" in s for s in said))
        self.assertTrue(any("kept the first 10,000" in s for s in said))
        said.clear()
        tp.run_probes([snap], ["pairs"], t_range=(0.0, 1.0), warn=said.append)
        self.assertFalse(any("no range" in s for s in said))


# ---------------------------------------------------------------------------------------------------------------
# 1.4 The probes on made-up solves (D8)
# ---------------------------------------------------------------------------------------------------------------

class TermProbePlanted(unittest.TestCase):
    def test_share_opposite_yaw_gives_opposite_signs(self):
        rot = {"A": np.array([[0.0, 0.0, 0.01]]), "B": np.array([[0.0, 0.0, -0.01]])}
        snap = planted({"A": along([0.0]), "B": along([0.0])}, [0.5], rotations=rot)
        rows = tp.run_probes([snap], ["share"])
        a = one(rows, probe="share", source="A", unknown="yaw", quantity="share")["value"]
        b = one(rows, probe="share", source="B", unknown="yaw", quantity="share")["value"]
        self.assertAlmostEqual(a, math.degrees(0.01), places=12)
        self.assertAlmostEqual(b, -math.degrees(0.01), places=12)

    def test_share_adds_up_to_the_applied_move(self):
        snap = planted({"A": along([0.3]), "B": along([-0.1])}, [0.5], limits=[("cap", [0.5])])
        rows = tp.run_probes([snap], ["share", "step_taken"])
        total = sum(r["value"] for r in rows_where(rows, probe="share", quantity="share", unknown="along"))
        self.assertAlmostEqual(total, one(rows, probe="step_taken", source="", quantity="applied",
                                          unknown="along")["value"], places=15)

    def test_fight_planted_tug_of_war(self):
        snap = planted({"A": along([1.0, 0.3]), "B": along([-0.99, 0.2])}, [0.5, 2.5])
        rows = [r for r in tp.run_probes([snap], ["fight"]) if r["probe"] == "fight"]
        self.assertEqual({(r["t0"], r["unknown"]) for r in rows if r["quantity"] != "nodes"}, {(0.0, "along")})
        self.assertEqual(one(rows, quantity="largest_positive")["source"], "A")
        self.assertAlmostEqual(one(rows, quantity="largest_positive")["value"], 1.0)
        self.assertEqual(one(rows, quantity="largest_negative")["source"], "B")
        self.assertAlmostEqual(one(rows, quantity="largest_negative")["value"], -0.99)
        self.assertAlmostEqual(one(rows, quantity="net")["value"], 0.01, places=12)
        self.assertAlmostEqual(one(rows, quantity="fight")["value"], 99.0, places=6)

    def test_step_taken_planted_cap_and_reversal_damping(self):
        snap = planted({"A": along([0.3, 0.5, 0.3])}, [0.5, 2.5, 4.5],
                       limits=[("cap", [1.0, 0.2, 1.0]), ("reversal_damping", [1.0, 1.0, 0.5])])
        rows = [r for r in tp.run_probes([snap], ["step_taken"]) if r["probe"] == "step_taken"]
        cap = {r["t0"]: r["value"] for r in rows_where(rows, source="cap", quantity="taken", unknown="along")}
        rev = {r["t0"]: r["value"] for r in rows_where(rows, source="reversal_damping", quantity="taken",
                                                         unknown="along")}
        self.assertAlmostEqual(cap[2.0], 0.4, places=15)
        self.assertEqual((cap[0.0], cap[4.0]), (0.0, 0.0))
        self.assertAlmostEqual(rev[4.0], 0.15, places=15)
        self.assertEqual((rev[0.0], rev[2.0]), (0.0, 0.0))
        self.assertAlmostEqual(one(rows, source="", quantity="taken", unknown="along", t0=2.0)["value"], 0.4, places=15)
        factor = {(r["source"], r["t0"]): r["value"] for r in rows_where(rows, quantity="factor", unknown="along")}
        self.assertEqual(factor[("cap", 2.0)], 0.2)
        self.assertEqual(factor[("reversal_damping", 4.0)], 0.5)
        self.assertEqual(factor[("reversal_damping", 2.0)], 1.0)
        self.assertFalse(rows_where(rows, source="unexplained"))
        self.assertFalse([r for r in rows if r["quantity"] == "taken" and r["unknown"] == "side" and r["value"] != 0])

    def test_step_taken_names_an_unexplained_difference(self):
        snap = planted({"A": along([0.5])}, [0.5])
        snap = snap.replaced(applied=np.asarray(snap.applied) * 0.9)
        rows = tp.run_probes([snap], ["step_taken"])
        self.assertAlmostEqual(one(rows, source="unexplained", unknown="along")["value"], 0.05, places=15)

    def test_partner_switch_planted(self):
        def at(update, partners, level=2):
            items = [pl.Item(id=f"p{i}", gradient=np.zeros(6), node=i % 2, partner=p, weight=0.5 + i)
                     for i, p in enumerate(partners)]
            return planted({"A": along([0.1, 0.1])}, [146.5, 148.5], items={"A": items}, update=update, level=level)
        snaps = [at(1, ["s1", "s2", "s3"]), at(2, ["s1", "s9", "s3"]), at(1, ["s7", "s8", "s3"], level=3)]
        rows = [r for r in tp.run_probes(snaps, ["partner_switch"], t_range=(146.0, 150.0)) if r["probe"] != "run_info"]
        self.assertEqual(len(rows), 1)
        r = rows[0]
        self.assertEqual(pl.parse_item(r["item"]), {"id": "p1", "from": "s2", "to": "s9"})
        self.assertEqual((r["level"], r["update"], r["t0"], r["value"]), (2, 2, 148.5, 1.5))

    def test_pairs_hand_computed_pulls(self):
        n = 6                                               # two nodes, x y z each
        N = 2.0 * np.eye(n)
        N[0, 3] = N[3, 0] = 1.0                             # node 0 x and node 1 x coupled: [[2, 1], [1, 2]]
        items = [pl.Item("p1", gradient=(np.array([0]), np.array([3.0])), node=0, partner="s1", weight=2.0,
                         visits="1-2", surfaces="a-b", support=True),
                 pl.Item("p2", gradient=(np.array([4]), np.array([0.4])), node=1, partner="s2", weight=1.0,
                         support=False),
                 pl.Item("p3", gradient=(np.array([0]), np.array([3.0])), node=1, partner="s3")]
        g = sum(it.dense(n) for it in items)
        src = pl.Source("pairs of another visit, along", normal=N, gradient=g, items=items)
        solved = np.linalg.solve(N, g)
        snap = pl.Snapshot(producer="revisit_fit", run="A", settings_hash="h", commit="c", stage="fit",
                           times=[146.5, 148.5], travel=[[1.0, 0.0, 0.0]] * 2,
                           columns=[pl.Column(k, node=i) for i in range(2) for k in ("x", "y", "z")], sources=[src],
                           solved=solved, applied=solved * 0.5, limits=[("cap", np.full(n, 0.5))],
                           solve=dict(level=2, update=3))
        rows = [r for r in tp.run_probes([snap], ["pairs"], t_range=(146.0, 150.0)) if r["probe"] == "pairs"]
        pull = {(pl.parse_item(r["item"])["id"], r["quantity"], r["unknown"]): r["value"] for r in rows}
        self.assertAlmostEqual(pull[("p1", "pull_wanted", "along")], 2.0, places=14)   # (1/3) [2 -1] . [3 0]
        self.assertAlmostEqual(pull[("p1", "pull", "along")], 1.0, places=14)
        self.assertAlmostEqual(pull[("p2", "pull_wanted", "side")], 0.2, places=14)    # 0.4 / 2
        self.assertAlmostEqual(pull[("p3", "pull_wanted", "along")], -1.0, places=14)  # (1/3) [-1 2] . [3 0]
        self.assertAlmostEqual(pull[("p1", "pull_wanted", "up")], 0.0, places=14)
        self.assertEqual(pull[("p1", "weight", "")], 2.0)
        self.assertEqual((pull[("p1", "support", "")], pull[("p2", "support", "")]), (1.0, 0.0))
        self.assertNotIn(("p3", "support", ""), pull)
        self.assertEqual(pl.parse_item(rows[0]["item"]), {"id": "p1", "partner": "s1", "visits": "1-2",
                                                          "surfaces": "a-b"})
        self.assertEqual(rows[0]["source"], "pairs of another visit, along")

    def test_a_probe_that_writes_raises_and_changes_nothing(self):
        tmp = Path(tempfile.mkdtemp())
        try:
            shutil.copytree(tp.PROBES_DIR, tmp / "probes", ignore=shutil.ignore_patterns("__pycache__"))
            (tmp / "probes" / "writer.py").write_text(
                'NAME = "writer"\n\ndef probe(snapshot, wanted):\n    snapshot.solved[0] = 99.0\n    return []\n')
            snap = planted({"A": along([0.1])}, [0.5], own_equations=True)
            before = np.array(snap.solved)
            with self.assertRaises(ValueError):
                tp.run_probes([snap], ["writer"], probes_dir=tmp / "probes")
            for arr in (snap.sources[0].normal, snap.sources[0].gradient, snap.applied, snap.normal, snap.times):
                with self.assertRaises(ValueError):
                    arr.reshape(-1)[0] = 1.0
            np.testing.assert_array_equal(snap.solved, before)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_completeness_names_a_source_left_out(self):
        snap = planted({"A": along([0.1, 0.2]), "B": along([0.3, -0.1])}, [0.5, 1.5], own_equations=True)
        self.assertEqual(pl.completeness(snap), [])
        short = snap.replaced(sources=snap.sources[:1])
        gaps = pl.completeness(short)
        self.assertEqual(len(gaps), 2)
        self.assertIn("normal matrix", gaps[0])
        self.assertIn("x@node0", gaps[0])
        self.assertIn("gradient", gaps[1])


# ---------------------------------------------------------------------------------------------------------------
# 1.5 The converters (D6)
# ---------------------------------------------------------------------------------------------------------------

class TermProbeConverters(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fit = tp.convert_revisit_terms(DATA / "revisit_terms_146_150.csv", run="span_fix", stage="fit",
                                           recording="rec9")
        cls.expected = json.loads((DATA / "terms_read_146_150.json").read_text())
        cls.short = {"pairs within a pass": "pass", "pairs of another visit, vertical": "v.vert",
                     "pairs of another visit, along": "v.along", "pairs of another visit, sideways": "v.side",
                     "pairs of another visit, no axis": "v.none", "gyro": "gyro", "accelerometer": "accel",
                     "stations and ties": "station", "other priors": "priors", "the start's prior": "stay"}

    def test_old_fit_table_gives_the_prototype_shares(self):
        half = self.expected["printed_precision_cm"] / 2 + 1e-9
        for t0 in ("146", "148"):
            table = query("who", [self.fit], range=(float(t0), float(t0)), unknown="along")
            got = {r["source"]: r["move"] * 100.0 for r in table.rows}
            want = self.expected["applied_along_cm_summed_over_updates"][t0]
            for long_name, short_name in self.short.items():
                self.assertLessEqual(abs(got[long_name] - want[short_name]), half, (t0, long_name))
            self.assertLessEqual(abs(got["(net)"] - want["total"]), half, t0)

    def test_old_fit_table_course_gives_the_prototype_takes(self):
        rows_out, sources, limits = tp.find_queries()["course"].course(self.fit, 148.4, "along")
        self.assertEqual(limits, ["take_mixed"])
        got = {(int(r["solve"].split()[1][1:]), int(r["solve"].split()[2][1:])): r for r in rows_out}
        self.assertEqual(len(got), len(self.expected["course_148"]))
        for c in self.expected["course_148"]:
            r = got[(c["level"], c["iteration"])]
            self.assertLessEqual(abs(r["factor:take_mixed"] - c["take"]), 0.0005 + 1e-12)
            self.assertLessEqual(abs(r["wanted"] * 100.0 - c["sum_cm"]), 0.05 + 1e-9)

    def test_old_fit_table_has_no_signed_turn(self):
        self.assertFalse([r for r in self.fit if r["unknown"] in pl.ROTATION])
        self.assertTrue(rows_where(self.fit, quantity="turn_norm_wanted"))
        text = text_of(query("who", [self.fit], range=(148.0, 148.0)))
        self.assertIn("NOT MEASURED (no rows): roll, pitch, yaw", text)

    def test_odometry_and_fit_tables_in_one_form_with_their_producers(self):
        odo = tp.convert_window_terms(DATA / "window_terms_50_51.csv", run="44short", recording="44_short")
        tmp = Path(tempfile.mkdtemp())
        try:
            pl.write_rows(tmp / "both.csv", odo + self.fit)
            back = pl.read_rows(tmp / "both.csv")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
        self.assertEqual({r["producer"] for r in back}, {"odometry", "revisit_fit"})
        self.assertEqual(len(back), len(odo) + len(self.fit))
        r = one(odo, window=50, state="guess", source="ndt_indoor", quantity="pull_turn", unknown="yaw")
        self.assertAlmostEqual(r["value"], 0.892512757)
        self.assertEqual(r["unit"], "deg")
        self.assertEqual(one(odo, window=50, state="guess", source="ndt_indoor", quantity="pull_shift",
                             unknown="side")["value"], 0.00475045411)
        self.assertEqual(tp.load_input(DATA / "window_terms_50_51.csv")[0]["producer"], "odometry")


# ---------------------------------------------------------------------------------------------------------------
# 1.6 The queries on made-up rows (D9, D10)
# ---------------------------------------------------------------------------------------------------------------

class TermProbeQueries(unittest.TestCase):
    def test_who_moves_and_holds(self):
        snaps = [planted({"A": along([0.3]), "B": along([-0.1])}, [148.5], update=u) for u in (1, 2)]
        table = query("who", [tp.run_probes(snaps, ["share"])], unknown="along")
        got = {r["source"]: r for r in table.rows}
        self.assertAlmostEqual(got["A"]["move"], 0.6)
        self.assertEqual((got["A"]["role"], got["B"]["role"]), ("moves", "holds"))
        self.assertAlmostEqual(got["(net)"]["move"], 0.4)

    def test_fights_ranks_the_planted_fight_first(self):
        snap = planted({"A": along([0.2, 1.0, 0.2]), "B": along([-0.1, -0.99, 0.1])}, [0.5, 2.5, 4.5])
        table = query("fights", [tp.run_probes([snap], ["share"])])
        self.assertEqual(len(table.rows), 2)
        self.assertEqual((table.rows[0]["t0"], table.rows[0]["pushes"], table.rows[0]["holds"]), (2.0, "A", "B"))
        self.assertAlmostEqual(table.rows[0]["fight"], 99.0, places=6)

    def test_dominates(self):
        snap = planted({"A": along([0.9, 0.1]), "B": along([0.05, 0.4])}, [0.5, 2.5])
        table = query("dominates", [tp.run_probes([snap], ["share"])], source="A", min=0.5)
        self.assertEqual([(r["t0"], r["unknown"]) for r in table.rows], [(0.0, "along")])
        self.assertAlmostEqual(table.rows[0]["part"], 0.9 / 0.95)

    def test_taken_lists_where_and_by_which_limit(self):
        snap = planted({"A": along([0.3, 0.5])}, [0.5, 2.5], limits=[("cap", [1.0, 0.2]),
                                                                   ("reversal_damping", [0.5, 1.0])])
        table = query("taken", [tp.run_probes([snap], ["step_taken"])], unknown="along")
        got = {r["t0"]: r for r in table.rows}
        self.assertAlmostEqual(got[2.0]["taken:cap"], 0.4)
        self.assertEqual(got[2.0]["taken:reversal_damping"], 0.0)
        self.assertAlmostEqual(got[0.0]["taken:reversal_damping"], 0.15)
        self.assertEqual(got[0.0]["taken:cap"], 0.0)
        totals = {r["limit"]: r["took"] for r in table.sections[0].rows}
        self.assertAlmostEqual(totals["cap"], 0.4)
        self.assertAlmostEqual(totals["reversal_damping"], 0.15)

    def _compare_runs(self):
        def run(name, a_148, drop, recording="rec9"):
            snaps = []
            for u in (1, 2):
                items = [pl.Item(f"p{i}", gradient=np.zeros(6), node=i % 2, partner=f"s{i}", weight=1.0)
                         for i in range(4) if not (drop and u == 2 and i == 2)]
                snaps.append(planted({"A": along([0.2, a_148 if u == 2 else 0.1]), "B": along([-0.1, 0.05])},
                                     [146.5, 148.5], items={"A": items}, run=name, update=u, level=2,
                                     recording=recording))
            return tp.run_probes(snaps, ["share", "pairs"], t_range=(146.0, 150.0))
        return run

    def test_compare_finds_one_dropped_pair_and_one_doubled_share_and_nothing_else(self):
        run = self._compare_runs()
        table = query("compare", [run("A", 0.3, False), run("B", 0.6, True)], range=(146.0, 150.0))
        self.assertEqual(len(table.rows), 2, text_of(table))
        share = one(table.rows, kind="share")
        self.assertEqual((share["source"], share["unknown"], share["t0"], share["solve"]), ("A", "along", 148.0,
                                                                                          "fit L2 u2"))
        self.assertAlmostEqual(share["A"], 0.3)
        self.assertAlmostEqual(share["B"], 0.6)
        pair = one(table.rows, kind="pair")
        self.assertEqual((pair["pair"], pair["status"], pair["solve"]), ("p2", "dropped", "fit L2 u2"))
        self.assertIn("pairs kept (same partner): 7", text_of(table))

    def test_compare_refuses_different_recordings_with_the_cause(self):
        run = self._compare_runs()
        with self.assertRaises(pl.QueryRefused) as e:
            query("compare", [run("A", 0.3, False), run("B", 0.3, False, recording="rec6")])
        self.assertIn("different recordings", str(e.exception))
        self.assertIn("rec9", str(e.exception))
        self.assertIn("rec6", str(e.exception))
        early = planted({"A": along([0.1])}, [10.5], run="C", recording="rec9")
        with self.assertRaises(pl.QueryRefused) as e:
            query("compare", [run("A", 0.3, False), tp.run_probes([early], ["share"])])
        self.assertIn("different times", str(e.exception))

    def test_course_marks_the_turn_and_lists_the_reversal_damping_apart_from_the_cap(self):
        solved = [0.2, 0.2, 0.2, -0.2, -0.2]
        reversal = [1.0, 1.0, 1.0, 0.5, 0.25]
        snaps = [planted({"A": along([0.05, s]), "B": along([0.0, 0.0])}, [146.5, 148.5], update=u + 1,
                         limits=[("cap", [1.0, 0.8]), ("reversal_damping", [1.0, reversal[u]])])
                 for u, s in enumerate(solved)]
        rows = tp.run_probes(snaps, ["share", "step_taken"])
        table = query("course", [rows], moment=148.4)
        self.assertEqual([r["solve"] for r in table.rows], [f"fit L1 u{u}" for u in range(1, 6)])
        self.assertEqual([r["turn"] for r in table.rows], ["", "", "", "turn", ""])
        self.assertEqual([r["factor:reversal_damping"] for r in table.rows], reversal)
        self.assertEqual([r["factor:cap"] for r in table.rows], [0.8] * 5)
        for r, s, f in zip(table.rows, solved, reversal):
            self.assertAlmostEqual(r["wanted"], s)
            self.assertAlmostEqual(r["applied"], s * 0.8 * f)
            self.assertAlmostEqual(r["A"], s * 0.8 * f)

    def test_warn_ranks_the_planted_moments_first_and_states_no_verdict(self):
        times = [1.0, 3.0, 5.0, 7.0, 9.0, 11.0]
        snaps = []
        for u in range(1, 7):
            a = [0.1, 0.1, 0.1, 1.0, 0.1, 0.1]                  # stretch 6-8 s: stuck, A against B
            b = [-0.01, -0.01, -0.01, -0.99, -0.01, -0.01]
            a[5] = 0.2 if u % 2 else -0.2                       # stretch 10-12 s: back and forth every update
            cap = [1.0, 1.0, 0.1, 1.0, 1.0, 1.0]                # stretch 4-6 s: the cap takes 90 %
            snaps.append(planted({"A": along(a), "B": along(b)}, times, update=u, level=2,
                                 limits=[("cap", cap)]))
        rows = tp.run_probes(snaps, ["share", "fight", "step_taken"])
        table = query("warn", [rows], unknown="along")
        by_fight, by_taken, by_back = table.sections
        self.assertEqual((by_fight.rows[0]["rank"], by_fight.rows[0]["t0"]), (1, 6.0))
        self.assertEqual(by_taken.rows[0]["t0"], 4.0)
        self.assertAlmostEqual(by_taken.rows[0]["score"], 0.9)
        self.assertEqual((by_back.rows[0]["t0"], by_back.rows[0]["score"]), (10.0, 5.0))
        self.assertEqual(by_back.rows[1]["score"], 0.0)
        text = text_of(table)
        self.assertIn("a ranking only", text)
        self.assertNotRegex(text.lower(), r"\b(pass|fail|passed|failed|ok)\b")

    def test_cli_reads_an_old_table(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = tp.main(["who", str(DATA / "revisit_terms_146_150.csv"), "--range", "148,148", "--unknown",
                            "along"])
        self.assertEqual(code, 0)
        self.assertIn("pairs of another visit, sideways", out.getvalue())


# ---------------------------------------------------------------------------------------------------------------
# The master review findings of 2026-12-03, R6-R11 (docs/code-review-tracker.md)
# ---------------------------------------------------------------------------------------------------------------

class TermProbeReviewFindings(unittest.TestCase):
    def test_r6_a_range_keeps_only_the_stretches_it_reaches_half_open(self):
        snap = planted({"A": along([0.3, 0.05])}, [147.0, 148.5])     # stretches [146,148) and [148,150)
        rows = tp.run_probes([snap], ["share"])
        for rng in ((148.0, 149.0), (148.0, 148.0)):
            table = query("who", [rows], range=rng, unknown="along")
            got = {r["source"]: r["move"] for r in table.rows}
            self.assertAlmostEqual(got["A"], 0.05, msg=rng)
        out = io.StringIO()
        tmp = Path(tempfile.mkdtemp())
        try:
            pl.write_rows(tmp / "rows.csv", rows)
            with contextlib.redirect_stdout(out):
                self.assertEqual(tp.main(["who", str(tmp / "rows.csv"), "--range", "148,149", "--unknown", "along"]),
                                 0)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
        self.assertNotIn("0.35", out.getvalue())
        self.assertEqual(query("who", [rows], range=(147.0, 147.5), unknown="along").rows[0]["move"], 0.3)
        self.assertEqual([r["t0"] for r in pl.select(rows, probe="share", quantity="nodes", t_range=(148.0, 148.0))],
                         [148.0])

    def test_r7_travel_is_flattened_and_a_travel_without_a_horizontal_part_reads_not_measured(self):
        snap = planted({"A": np.array([[0.0, 0.0, 0.5]])}, [0.5], travel=(0.8, 0.0, 0.6))
        got = pl.node_components(snap, snap.solved)
        self.assertEqual(got["along"][0], 0.0)
        self.assertEqual(got["side"][0], 0.0)
        self.assertEqual(got["up"][0], 0.5)
        tilted = planted({"A": np.array([[0.3, 0.4, 0.0]])}, [0.5], travel=(0.3, 0.4, 0.5))
        self.assertAlmostEqual(pl.node_components(tilted, tilted.solved)["along"][0], 0.5, places=15)
        for travel in ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)):
            snap = planted({"A": np.array([[0.2, 0.1, 0.5]])}, [0.5], travel=travel)
            rows = tp.run_probes([snap], ["share"])
            self.assertFalse(rows_where(rows, probe="share", unknown="along"), travel)
            self.assertFalse(rows_where(rows, probe="share", unknown="side"), travel)
            self.assertEqual(one(rows, probe="share", unknown="up", quantity="share")["value"], 0.5)
            self.assertIn("NOT MEASURED (no rows): along, side", text_of(query("who", [rows])))

    def test_r8_a_node_without_columns_does_not_pull_a_limit_factor_below_one(self):
        snap = planted({"A": along([0.3, 0.2])}, [0.5, 1.5])
        columns = [c for c in snap.columns if c.node == 0] + [pl.Column("bias_x")]
        n = len(columns)
        snap = pl.Snapshot(producer="revisit_fit", run="A", settings_hash="h0", commit="c0", stage="fit",
                           times=[0.5, 1.5], travel=np.tile((1.0, 0.0, 0.0), (2, 1)), columns=columns,
                           sources=[pl.Source("A", normal=np.eye(n), gradient=np.r_[0.3, 0.0, 0.0, 0.0])],
                           solved=np.r_[0.3, 0.0, 0.0, 0.0], applied=np.r_[0.3, 0.0, 0.0, 0.0],
                           limits=[("cap", np.ones(n))], solve=dict(level=1, update=1))
        rows = tp.run_probes([snap], ["step_taken"])
        means = pl.Means(rows)
        factor = one(rows, probe="step_taken", source="cap", quantity="factor", unknown="along")
        self.assertEqual(means(factor), 1.0)
        self.assertEqual(one(query("course", [rows], moment=1.0).rows)["factor:cap"], 1.0)
        self.assertEqual(one(rows, probe="step_taken", quantity="nodes")["value"], 2.0)     # shares: missing = 0

    def test_r9_warn_ranks_a_stretch_by_its_fight_per_covering_solve(self):
        snaps = []
        for u in range(1, 5):
            times = [1.0, 5.0] if u <= 2 else [5.0]           # [0,2) in two solves, [4,6) in four
            snaps.append(planted({"A": along([1.0] * len(times)), "B": along([-0.99] * len(times))}, times,
                                 level=None, update=u))
        table = query("warn", [tp.run_probes(snaps, ["share", "fight"])], unknown="along")
        scores = {r["t0"]: r["score"] for r in table.sections[0].rows}
        self.assertAlmostEqual(scores[0.0], 99.0, places=6)
        self.assertAlmostEqual(scores[4.0], 99.0, places=6)

    def test_r10_old_fit_stretches_are_contiguous(self):
        fit = tp.convert_revisit_terms(DATA / "revisit_terms_146_150.csv", run="span_fix", stage="fit")
        self.assertEqual(sorted({(r["t0"], r["t1"]) for r in fit if r["t0"] not in (None, "")}),
                         [(146.0, 148.0), (148.0, 150.0)])
        rows_out, sources, limits = tp.find_queries()["course"].course(fit, 147.9, "along")
        self.assertTrue(rows_out)
        self.assertTrue(all(r["t0"] == 146.0 and "applied" in r for r in rows_out))

    def test_r11_a_node_just_below_a_boundary_is_on_the_same_side_at_every_length(self):
        t = 2.0 - 1.5e-9
        self.assertEqual(pl.stretch_index(t, 1.0), 1)
        self.assertEqual(pl.stretch_index(t, 2.0), 0)
        self.assertEqual(pl.stretch_index(2.0 - 0.5e-9, 2.0), 1)                 # within the nudge: the next one
        snap = planted({"A": along([1 / 8, 1 / 4, 1 / 2])}, [0.5, t, 2.5])
        fine = {r["t0"]: r["value"] for r in rows_where(tp.run_probes([snap], ["share"], stretch_s=1.0),
                                                        probe="share", quantity="share", unknown="along")}
        coarse = {r["t0"]: r["value"] for r in rows_where(tp.run_probes([snap], ["share"], stretch_s=2.0),
                                                          probe="share", quantity="share", unknown="along")}
        self.assertEqual(fine, {0.0: 1 / 8, 1.0: 1 / 4, 2.0: 1 / 2})
        self.assertEqual(coarse, {0.0: fine[0.0] + fine[1.0], 2.0: fine[2.0]})


class TermProbeSolveSnapshotFile(unittest.TestCase):
    """The C++ stages' solve snapshot file (tools/solve_snapshot_file.py) and the probe window_pull (per-term-probes
    tasks 4.2, 4.3): the file reads back what was written, window_pull gives the table's weight and pull, and
    `term_probes.py run` runs probes on a file and lists the records the stage could not compute."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        import solve_snapshot_file as ssf
        self.ssf = ssf

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def record(self, window=3, state="result"):
        # two nodes, one velocity column: 13 unknowns; two sources whose sum is positive definite
        columns = [(k, n) for n in range(2) for k in pl.NODE_KINDS] + [("v_start_x", -1)]
        rng = np.random.default_rng(window)
        A = rng.normal(size=(13, 13))
        B = rng.normal(size=(13, 13))
        N1, N2 = A @ A.T + 13 * np.eye(13), B @ B.T
        g1, g2 = rng.normal(size=13), rng.normal(size=13)
        solved = np.linalg.solve(N1 + N2, g1 + g2)
        damping = np.full(13, 0.5)
        motions = [rng.normal(size=13) for _ in range(12)]
        motions[11] = np.zeros(13)  # turn_vertical not defined
        return dict(window=window, state=state, time_s=21.5, times=[21.5, 21.6], along=[0.0, 1.0, 0.0], columns=columns,
                    lm_factor=5.0, sources=[("ndt_indoor", N1, g1), ("edge_position", N2, g2)], solved=solved,
                    applied=solved * damping, damping=damping, motions=motions)

    def test_round_trip_reads_every_part(self):
        rec = self.record()
        path = self.tmp / "solve_snapshots.bin"
        self.ssf.write_snapshots(path, [rec, dict(window=4, state="guess", time_s=22.0, failure="near fi = 90 deg")],
                                 run="r1", settings_hash="ab" * 8)
        failures = []
        snaps = list(self.ssf.read_snapshots(path, failures))
        self.assertEqual(failures, [(4, "guess", "near fi = 90 deg")])
        self.assertEqual(len(snaps), 1)
        s = snaps[0]
        self.assertEqual((s.producer, s.run, s.settings_hash, s.stage), ("odometry", "r1", "ab" * 8, "odometry"))
        self.assertEqual(s.solve["window"], 3)
        self.assertEqual(s.columns[12].kind, "v_start_x")
        self.assertIsNone(s.columns[12].node)
        self.assertEqual(s.solve_unit("v_start_x"), "m/s")
        np.testing.assert_array_equal(s.sources[0].normal_matrix(), rec["sources"][0][1])
        np.testing.assert_array_equal(s.sources[1].gradient_vector(), rec["sources"][1][2])
        np.testing.assert_array_equal(s.applied, rec["applied"])
        np.testing.assert_array_equal(s.limits[0][1], rec["damping"])
        np.testing.assert_array_equal(s.motions["curve_sideways"], rec["motions"][7])
        np.testing.assert_array_equal(s.travel[1], [0.0, 1.0, 0.0])

    def test_reads_the_file_the_cpp_writer_wrote(self):
        # tests/data/term_probes/solve_snapshots_fixture.bin is written by tests/solve_snapshot_file_test.cpp's record
        failures = []
        path = ROOT / "tests" / "data" / "term_probes" / "solve_snapshots_fixture.bin"
        snaps = list(self.ssf.read_snapshots(path, failures))
        self.assertEqual(failures, [(8, "guess", "a node within 3 deg of fi = +-90 deg")])
        self.assertEqual(len(snaps), 1)
        s = snaps[0]
        self.assertEqual((s.producer, s.run, s.stage), ("odometry", "lo_solve_snapshot_fixture/fixture", "odometry"))
        self.assertEqual(len(s.settings_hash), 16)
        self.assertEqual({k: s.solve[k] for k in ("window", "state", "time_s", "lm_factor")},
                         {"window": 7, "state": "result", "time_s": 12.5, "lm_factor": 2.0})
        self.assertEqual([(c.kind, c.node) for c in s.columns], [("x", 0), ("v_start_x", None)])
        np.testing.assert_array_equal(s.times, [12.5])
        np.testing.assert_array_equal(s.travel, [[0.0, 1.0, 0.0]])
        self.assertEqual([src.name for src in s.sources], ["edge_position"])
        np.testing.assert_array_equal(s.sources[0].normal_matrix(), [[2.0, 0.5], [0.5, 3.0]])
        np.testing.assert_array_equal(s.sources[0].gradient_vector(), [0.1, -0.2])
        np.testing.assert_array_equal(s.solved, [0.3, -0.4])
        np.testing.assert_array_equal(s.applied, [0.15, -0.4])
        self.assertEqual(s.limits[0][0], "damping")
        np.testing.assert_array_equal(s.limits[0][1], [0.5, 1.0])
        self.assertEqual(list(s.motions)[0], "shift_along")
        np.testing.assert_allclose(s.motions["turn_vertical"], [1.2, -0.12], rtol=1e-15)

    def test_not_a_snapshot_file_is_refused(self):
        path = self.tmp / "x.bin"
        path.write_bytes(b"NOTSOLVE" + bytes(8))
        with self.assertRaises(self.ssf.SnapshotFileError):
            list(self.ssf.read_snapshots(path))

    def test_window_pull_gives_the_tables_weight_and_pull(self):
        rec = self.record()
        path = self.tmp / "solve_snapshots.bin"
        self.ssf.write_snapshots(path, [rec])
        rows = tp.run_probes(list(self.ssf.read_snapshots(path)), ["window_pull"])
        N, g = rec["sources"][0][1], rec["sources"][0][2]
        m = rec["motions"][4]  # stretch_sideways
        w = one(rows, probe="window_pull", source="ndt_indoor", quantity="weight_stretch", unknown="side")
        p = one(rows, probe="window_pull", source="ndt_indoor", quantity="pull_stretch", unknown="side")
        self.assertAlmostEqual(w["value"], m @ N @ m, delta=1e-12 * abs(m @ N @ m))
        self.assertAlmostEqual(p["value"], (m @ g) / (m @ N @ m), delta=1e-12)
        self.assertEqual(w["unit"], "1/m2")
        # an undefined turn gives no rows; every defined motion a weight and a pull for each source
        self.assertEqual(rows_where(rows, probe="window_pull", quantity="weight_turn", unknown="yaw"), [])
        self.assertEqual(len(rows_where(rows, probe="window_pull", quantity="weight_turn")), 4)
        self.assertEqual(len(rows_where(rows, probe="window_pull")), 2 * 2 * 11)

    def test_run_command_writes_rows_and_lists_failures(self):
        path = self.tmp / "solve_snapshots.bin"
        self.ssf.write_snapshots(path, [self.record(3, "guess"), self.record(3, "result"),
                                        dict(window=5, state="result", time_s=30.0, failure="no node")])
        out = self.tmp / "rows.csv"
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            self.assertEqual(tp.main(["run", str(path), "--probes", "window_pull,share", "--out", str(out)]), 0)
        self.assertIn("window 5 (result) not computed: no node", err.getvalue())
        rows = pl.read_rows(out)
        self.assertEqual(len(rows_where(rows, probe="run_info")), 1)
        self.assertEqual({r["state"] for r in rows_where(rows, probe="window_pull")}, {"guess", "result"})
        self.assertTrue(rows_where(rows, probe="share", unknown="v_start_x"))


if __name__ == "__main__":
    unittest.main()
