"""Tests of tools/passage_stations.py on made-up readings, points and faces; no recorded data or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import passage_stations as ps

D = np.array([1.0, 0.0, 0.0])
RULE = ps.Rule()


def readings(ratio, axes=None, rest=None, dur=0.36):
    n = len(ratio)
    axes = np.tile(D, (n, 1)) if axes is None else np.asarray(axes, float)
    return dict(W=n, present=np.ones(n, bool), rest=np.zeros(n, bool) if rest is None else np.asarray(rest, bool),
                ratio=np.asarray(ratio, float), weak=axes, dur=np.full(n, dur)), np.arange(n) * dur, (np.arange(n) + 1) * dur


def view(faces, seen=0.0, blocking=()):
    return [dict(p=float(p), seen=[seen], n=3, blocking=p in blocking) for p in faces]


def group(t, faces, seen=0.0, blocking=()):
    return dict(t=(t, t + 1.0), faces=view(faces, seen, blocking), epochs=[dict(t=t)], offsets=[0.0])


class Stretches(unittest.TestCase):
    def test_a_straight_blind_run(self):
        rd, a, b = readings([0.5] * 5 + [0.01] * 30 + [0.5] * 5)
        s = ps.blind_stretches(rd, a, b, RULE)
        self.assertEqual([(x["first"], x["last"]) for x in s], [(5, 34)])
        self.assertAlmostEqual(abs(s[0]["direction"] @ D), 1.0)

    def test_a_look_along_the_passage_stays_inside(self):
        rd, a, b = readings([0.01] * 20 + [0.5] * 5 + [0.01] * 20)
        self.assertEqual([(x["first"], x["last"]) for x in ps.blind_stretches(rd, a, b, RULE)], [(0, 44)])

    def test_a_bend_ends_a_stretch(self):
        turned = np.array([np.cos(np.radians(60)), np.sin(np.radians(60)), 0.0])
        rd, a, b = readings([0.01] * 40, axes=[D] * 20 + [turned] * 20)
        self.assertEqual([(x["first"], x["last"]) for x in ps.blind_stretches(rd, a, b, RULE)], [(0, 19), (20, 39)])

    def test_short_or_mostly_seeing_runs_are_not_stretches(self):
        rd, a, b = readings([0.01] * 8)  # under 5 s of weak windows
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])
        rd, a, b = readings(([0.01] * 3 + [0.5] * 12) * 5)  # weak for a fifth of its windows
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])

    def test_rest_is_never_weak(self):
        rd, a, b = readings([0.01] * 30, rest=[True] * 30)
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])


class Faces(unittest.TestCase):
    def tube(self, rng, n=6000, half_w=0.5, length=30.0):
        # the side walls and floor of a passage along x, seen from the origin
        x = rng.uniform(0.3, length, n)
        y = np.where(rng.random(n) < 0.5, -half_w, half_w)
        z = rng.uniform(-1.2, 1.1, n)
        return np.column_stack([x, y, z])

    def test_an_end_wall_far_away(self):
        rng = np.random.default_rng(1)
        wall = np.column_stack([np.full(60, 25.0) + rng.normal(0, 0.01, 60), rng.uniform(-0.5, 0.5, 60), rng.uniform(-1.2, 1.1, 60)])
        f = ps.far_faces(np.vstack([self.tube(rng, length=24.0), wall]), D, RULE)
        self.assertEqual(len(f), 1)
        self.assertAlmostEqual(f[0]["d"], 25.0, delta=0.05)

    def test_side_walls_cut_at_a_range_limit_are_not_a_face(self):
        rng = np.random.default_rng(2)
        x = self.tube(rng, n=20000, length=60.0)
        x = x[np.linalg.norm(x, axis=1) <= 40.0]
        self.assertEqual(ps.far_faces(x, D, RULE), [])

    def test_a_wall_close_by_is_found_by_its_normal(self):
        rng = np.random.default_rng(3)
        wall = np.column_stack([np.full(4000, 2.5) + rng.normal(0, 0.003, 4000), rng.uniform(-0.5, 0.5, 4000), rng.uniform(-1.2, 1.1, 4000)])
        side = self.tube(rng, n=4000, length=2.5)
        f = ps.near_faces(np.vstack([side, wall]), D, RULE)
        self.assertEqual(len(f), 1)
        self.assertAlmostEqual(f[0]["d"], 2.5, delta=0.05)
        self.assertEqual(ps.near_faces(side, D, RULE), [])


def wall(p, seen=0.0, stop=0, beyond=0, cover=0.0, closes=False, far=False):
    """A view's face with what the rays down the middle said about it (round 2). far=True: its flags from face_flags."""
    f = dict(p=float(p), seen=[seen], n=3, blocking=False, stop=stop, beyond=beyond, cover=cover, closes=closes,
             side=int(np.sign(seen - p)), far=far)
    return f


def wgroup(t, faces):
    if any(f["far"] for f in faces):
        ps.face_flags(faces, RULE)
    return dict(t=(t, t + 1.0), faces=faces, epochs=[dict(t=t)], offsets=[0.0])


class Identity(unittest.TestCase):
    """Round 2: a face is more than its distance (the Livox 4 control of stations/results.md)."""

    def test_a_face_that_stops_the_middle_is_not_one_seen_through(self):
        # two faces agree by distance at +6 m, but B's face at 4 stops every ray down the middle and A's face at 10
        # is seen through: they are not one face, and one agreeing face is not a join
        a = wgroup(0.0, [wall(10.0, stop=100, beyond=400), wall(13.0), wall(25.0, stop=50, beyond=0)])
        b = wgroup(30.0, [wall(4.0, stop=900, beyond=0, cover=0.3), wall(7.0)])
        self.assertFalse(ps.same_face_possible(a["faces"][0], b["faces"][0], RULE))
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_one_closing_wall_joins_two_views(self):
        # the entry sees the start wall behind and the far wall 40.76 m ahead; the far turn sees one wall that closes
        # the passage 1.79 m ahead: the passage has one end that way
        a = wgroup(0.0, [wall(-3.9, stop=2700, cover=0.7, closes=True), wall(14.8, stop=11, beyond=51),
                         wall(40.76, stop=71, closes=True)])
        b = wgroup(40.0, [wall(1.79, stop=6900, beyond=125, cover=0.74, closes=True)])
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(len(joins), 1)
        self.assertTrue(joins[0]["single"])
        self.assertAlmostEqual(joins[0]["shift"], 38.97, places=6)

    def test_two_possible_pairings_refuse_a_single_wall_join_in_either_order(self):
        # the review's case: A sees one closing wall at +20 (from 17), B two that close the same way (+2 from 0, +6
        # from 5); shifts 18 and 14 both fit one wall with no contradiction: refused, whichever view comes first
        a = wgroup(0.0, [wall(20.0, seen=17.0, stop=500, cover=0.7, closes=True)])
        b = wgroup(30.0, [wall(2.0, seen=0.0, stop=500, cover=0.7, closes=True),
                          wall(6.0, seen=5.0, stop=500, cover=0.7, closes=True)])
        self.assertEqual(len(ps.single_wall_shifts(a["faces"], b["faces"], RULE)), 2)
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])
        self.assertEqual(ps.build_map([b, a], RULE)[2], [])

    def test_a_single_wall_join_does_not_depend_on_the_order_of_the_views(self):
        # the entry sees both ends, the far turn one; reversed, the same relative place
        entry = wgroup(0.0, [wall(-3.9, stop=2700, cover=0.7, closes=True), wall(40.76, stop=71, far=True)])
        turn = wgroup(40.0, [wall(1.79, stop=6900, beyond=125, cover=0.74, closes=True)])
        for order in ([entry, turn], [turn, entry]):
            comp, origin, joins, _, _ = ps.build_map(order, RULE)
            self.assertEqual(len(joins), 1)
            k_entry, k_turn = order.index(entry), order.index(turn)
            self.assertAlmostEqual(origin[k_turn] - origin[k_entry], 38.97, places=6)

    def test_a_pairing_that_puts_a_closing_wall_in_front_of_a_seen_wall_is_impossible(self):
        # A saw a wall at 40.76 from 0; B's closing wall placed at 20 would have hidden it
        a = wgroup(0.0, [wall(20.0, stop=30, beyond=300), wall(40.76, stop=71, far=True)])
        b = wgroup(30.0, [wall(1.79, stop=6900, cover=0.74, closes=True)])
        n, bad, _, _ = ps.score_shift(ps.face_flags(a["faces"], RULE), b["faces"], 18.21, RULE)
        self.assertGreater(bad, 0)

    def test_a_matched_wall_still_hides_what_lies_behind_it(self):
        # the review's case: A's closing wall at 5 is matched by B's face at 5, but B saw a face at 10 from 0 through it
        a = wgroup(0.0, [wall(5.0, stop=500, cover=0.7, closes=True)])
        b = wgroup(30.0, [wall(5.0), wall(10.0)])
        n, bad, _, _ = ps.score_shift(a["faces"], b["faces"], 0.0, RULE)
        self.assertEqual(n, 1)
        self.assertGreater(bad, 0)

    def test_rays_that_cross_the_middle_and_end_off_to_the_side_are_seen_through(self):
        # the review's case: a face 4 m ahead in a 2 m wide passage; 40 rays end 12 m away and 1.5 m to the side,
        # crossing the face's plane 0.5 m from the middle; 21 rays end at the face
        rng = np.random.default_rng(3)
        at_face = np.column_stack([np.full(21, 4.0), rng.uniform(-0.3, 0.3, 21), rng.uniform(-0.3, 0.3, 21)])
        past = np.column_stack([np.full(40, 12.0), np.full(40, 1.5), rng.uniform(-0.3, 0.3, 40)])
        stop, beyond, _ = ps.middle_stats(np.vstack([at_face, past]), D, 1.0, 4.0, at_face, (2.0, 2.6), RULE)
        self.assertEqual((stop, beyond), (21, 40))
        self.assertTrue(ps.seen_through(dict(stop=stop, beyond=beyond), RULE))

    def test_flags_are_recomputed_after_a_merge(self):
        # an end that, merged with another view, has 20 stops and 15 crossings and a face further on its side: no end
        f = dict(p=10.0, seen=[0.0], n=3, blocking=False, stop=20, beyond=15, cover=0.0, far=True, end=True, closes=True)
        g = dict(p=14.0, seen=[0.0], n=3, blocking=False, stop=5, beyond=0, cover=0.0, far=True)
        ps.face_flags([f, g], RULE)
        self.assertFalse(f["end"])
        self.assertFalse(f["closes"])

    def test_two_epochs_are_not_one_view_by_a_face_that_stops_in_one_and_is_seen_through_in_the_other(self):
        def epoch(t, stop, beyond):
            return dict(t=t, faces=[dict(d=10.0, speed=float("nan"), n=40, obs=1, far=True, across=1.0, vertical=1.0,
                                         stop=stop, beyond=beyond, cover=0.0, side=-1)])
        self.assertEqual(len(ps.groups_of([epoch(0.25, 40, 0), epoch(0.75, 0, 40)], (2.0, 2.6), RULE)), 2)
        self.assertEqual(len(ps.groups_of([epoch(0.25, 40, 0), epoch(0.75, 40, 0)], (2.0, 2.6), RULE)), 1)

    def test_a_closing_wall_seen_from_the_other_side_is_another_wall(self):
        self.assertFalse(ps.same_face_possible(wall(-4.0, closes=True), wall(3.0, seen=0.0, closes=True), RULE))
        self.assertTrue(ps.same_face_possible(wall(-4.0, closes=True), wall(-3.0, seen=1.0, closes=True), RULE))

    def test_a_far_face_with_no_rays_down_the_middle_is_no_end(self):
        # the furthest face of a view, nothing seen beyond it, but no ray down the middle ended at it either: the line
        # of sight was never open (a blind view), so it is not an end of the passage
        def epoch(stop):
            return dict(t=0.25, faces=[dict(d=-7.75, speed=float("nan"), n=40, obs=1, far=True, across=2.0, vertical=2.0,
                                            stop=stop, beyond=0, cover=0.0)])
        blind = ps.groups_of([epoch(0)], (3.0, 2.6), RULE)[0]["faces"][0]
        seen = ps.groups_of([epoch(40)], (3.0, 2.6), RULE)[0]["faces"][0]
        self.assertFalse(blind["end"])
        self.assertTrue(seen["end"])


class Joins(unittest.TestCase):
    def test_four_faces_seen_from_both_ends(self):
        a = group(0.0, [10.0, 13.0, 17.5, 30.0])
        b = group(40.0, [4.0, 7.0, 11.5, 24.0])  # the sensor 6 m further on
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(len(joins), 1)
        self.assertAlmostEqual(joins[0]["shift"], 6.0, places=6)
        self.assertEqual(comp[0], comp[1])

    def test_identical_doors_at_even_spacing_are_not_joined(self):
        # doors every 3 m; B is truly 4 m further on and sees one door A did not: a shift of 1 m fits four doors, the
        # true 4 m only three
        a = group(0.0, [3.0, 6.0, 9.0, 12.0])
        b = group(40.0, [2.0, 5.0, 8.0, 11.0])
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(joins, [])
        self.assertEqual(len(refused), 1)

    def test_two_competing_shifts_are_not_joined(self):
        a = group(0.0, [5.0, 9.0, 20.0, 24.0])
        b = group(60.0, [2.0, 6.0, 12.0, 16.0])  # +3 fits two faces, +8 fits two others
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_a_shift_that_hides_a_seen_wall_is_impossible(self):
        # A saw an end wall at 30 (blocking). B's end wall at 10: the shift that would put it at 25, in front of A's
        # wall, competes with the true one (20) on face count; it is discarded, the true one is taken
        a = group(0.0, [12.0, 15.0, 30.0], blocking=(30.0,))
        b = group(60.0, [-8.0, 0.0, 10.0], seen=0.0, blocking=(10.0,))
        best, runner = ps.best_shift(a["faces"], b["faces"], RULE)
        self.assertAlmostEqual(best["shift"], 20.0, places=6)
        n, bad, _, _ = ps.score_shift(a["faces"], b["faces"], 15.0, RULE)
        self.assertGreater(bad, 0)

    def test_a_shift_where_two_faces_agree_only_between_pair_distances_is_found(self):
        # task 2.13 (Codex's case): A at 0, 2.18, 10, 12; B at 0, 2. +10 fits two faces; near +0.09 two faces agree
        # too (residuals -0.09 and +0.09), though neither pair's own distance (0.00, 0.18) brings two in: a competitor
        a = view([0.0, 2.18, 10.0, 12.0])
        b = view([0.0, 2.0])
        self.assertTrue(any(abs(s - 0.09) < 0.011 for s in ps.agreeing_spans([0.0, 2.18, 10.0, 12.0], [0.0, 2.0], 0.10, 2)))
        best, runner = ps.best_shift(a, b, RULE)
        self.assertAlmostEqual(best["shift"], 10.0, places=6)
        self.assertEqual(runner["matches"], 2)
        self.assertAlmostEqual(runner["shift"], 0.09, delta=0.011)
        self.assertEqual(ps.build_map([group(0.0, [0.0, 2.18, 10.0, 12.0]), group(40.0, [0.0, 2.0])], RULE)[2], [])

    def test_a_stretch_found_between_pairs_is_scored_where_its_faces_agree(self):
        # three faces each 0.06 m off in turn: no pair's distance brings all three within 0.10 m, the stretch does
        pa, pb = [0.0, 3.0, 7.12], [0.0, 3.06, 7.0]
        spans = ps.agreeing_spans(pa, pb, 0.10, 2)
        self.assertTrue(any(len(ps.match(np.array(pa), np.array(pb), s, 0.10)) == 3 for s in spans))

    def test_doors_with_one_distinct_closing_wall_join_on_the_true_shift(self):
        # S11: doors every 3 m and, beyond the last, a wall that closes the passage; B is 3 m further on. Every other
        # shift that fits doors would put one closing wall in front of a face the other view saw
        a = wgroup(0.0, [wall(3.0), wall(6.0), wall(9.0), wall(12.0), wall(14.0, closes=True)])
        b = wgroup(40.0, [wall(0.0, seen=-1.0), wall(3.0), wall(6.0), wall(9.0), wall(11.0, closes=True)])
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(len(joins), 1)
        self.assertAlmostEqual(joins[0]["shift"], 3.0, places=6)
        # without the closing wall the doors alone are ambiguous (0 m fits three of them)
        for f in a["faces"] + b["faces"]:
            f["closes"] = False
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_three_chance_faces_do_not_win_over_the_true_two(self):
        # S11: +3 brings three faces into agreement by chance, the true +10 two: neither is joined, both are reported
        a, b = group(0.0, [5.0, 8.0, 11.0, 40.0, 46.0]), group(60.0, [2.0, 5.0, 8.0, 30.0, 36.0])
        comp, origin, joins, refused, maps = ps.build_map([a, b], RULE)
        self.assertEqual(joins, [])
        cands = ps.candidate_report([a, b], comp, origin, maps, joins, refused, [], RULE)
        shifts = {round(q["shift"], 2): q["matches"] for q in cands[0]["shifts"]}
        self.assertEqual((shifts.get(3.0), shifts.get(10.0)), (3, 2))

    def test_a_chance_match_far_from_its_place_is_vetoed(self):
        # Codex's case: two small views, a two-face match at +18 m with nothing to compete with it, where the
        # placement puts their shift at 0 +- 1 m: vetoed and reported; the same match where the place agrees is joined
        a, b = group(0.0, [10.0, 13.0]), group(57.0, [-8.0, -5.0])
        report = {}
        comp, origin, joins, refused, maps = ps.build_map([a, b], RULE, report, predict=lambda *_: (0.0, 1.0))
        self.assertEqual(joins, [])
        self.assertEqual(len(report["vetoed"]), 1)
        self.assertAlmostEqual(report["vetoed"][0]["shift"], 18.0, places=6)
        cands = ps.candidate_report([a, b], comp, origin, maps, joins, refused, report["vetoed"], RULE, lambda *_: (0.0, 1.0))
        self.assertEqual(cands[0]["why"], "vetoed by the place")
        joins = ps.build_map([a, b], RULE, {}, predict=lambda *_: (17.0, 1.0))[2]
        self.assertEqual(len(joins), 1)
        self.assertAlmostEqual(joins[0]["predicted"], 17.0)

    def test_a_duplicated_view_adds_no_evidence(self):
        # Codex's case: the same view twice joins itself at 0 and changes nothing else: a true join stays, a refused
        # one stays refused
        for faces_a, faces_b, joined in (([10.0, 13.0, 17.5, 30.0], [4.0, 7.0, 11.5, 24.0], True),
                                         ([3.0, 6.0, 9.0, 12.0], [2.0, 5.0, 8.0, 11.0], False)):
            a, copy, b = group(0.0, faces_a), group(0.0, faces_a), group(40.0, faces_b)
            plain = ps.build_map([a, b], RULE)
            doubled = ps.build_map([a, copy, b], RULE)
            self.assertEqual(doubled[0][0], doubled[0][1])
            self.assertAlmostEqual(doubled[1][1] - doubled[1][0], 0.0, places=6)
            self.assertEqual(doubled[0][2] == doubled[0][0], joined)
            if joined:
                self.assertAlmostEqual(doubled[1][2] - doubled[1][0], plain[1][1] - plain[1][0], places=6)

    def test_a_missing_outline_is_told_from_a_seen_obstruction(self):
        # Codex's case: a blocking face with its outline hides by the share of the sightlines it fills, reported with
        # its share and sample count; one without an outline hides by its place only, reported as such
        u = np.linspace(-0.4, 0.4, 9)
        square = np.array([(x, y) for x in u for y in u], np.float32)
        seen = dict(p=10.0, seen=[0.0], n=3, blocking=False, hit=square * 2, through=np.zeros((0, 2), np.float32))
        for hit, kind, share in ((square, "hides", 1.0), (None, "hides (no outline: by place)", None)):
            hider = dict(p=5.0, seen=[0.0], n=3, blocking=True)
            if hit is not None:
                hider.update(hit=hit, through=np.zeros((0, 2), np.float32))
            why = []
            n, bad, _, _ = ps.score_shift([hider], [seen], 0.0, RULE, why)
            self.assertEqual(bad, 1)
            self.assertEqual(why[0]["kind"], kind)
            self.assertEqual(why[0]["share"], share)
            self.assertEqual(why[0]["samples"], 0 if hit is None else 81)

    def test_a_join_of_two_views_at_a_stretchs_end_moves_nothing_outside_them(self):
        # task 2.14 (Livox 3): a stretch of 20 s walked at 1 m/s by the odometry; the placement, from one join of two
        # views 2 s apart near the end, would have it walk 0.2 m/s before them. Outside the join's span the stretch
        # keeps the odometry's travel; inside, the placement's increments
        grid = np.arange(0.0, 20.05, 0.1)
        kind = np.array(["walk"] * (len(grid) - 1))
        along = grid * 1.0
        x = np.where(grid < 16.0, grid * 0.2, 3.2 + (grid - 16.0) * 0.85)
        y, free = ps.keep_unspanned(grid, kind, x, along, [(16.0, 18.0)])
        self.assertEqual([(round(a, 2), round(b, 2)) for a, b in free], [(0.0, 16.0), (18.0, 20.0)])
        k16, k18 = int(round(16.0 / 0.1)), int(round(18.0 / 0.1))
        self.assertAlmostEqual(y[k16], along[k16], places=9)  # walked as the odometry walked it
        self.assertAlmostEqual(y[k18] - y[k16], x[k18] - x[k16], places=9)  # the join's own span as placed
        self.assertAlmostEqual(y[-1] - y[k18], along[-1] - along[k18], places=9)
        # every walking step spanned: the placement as it is
        z, free = ps.keep_unspanned(grid, kind, x, along, [(0.0, 20.0)])
        self.assertEqual(free, [])
        self.assertTrue(np.array_equal(z, x))

    def test_a_join_beyond_a_walkers_reach_is_refused(self):
        a = group(0.0, [10.0, 13.0, 17.5, 30.0])
        b = group(2.0, [4.0 - 34.0, 7.0 - 34.0, 11.5 - 34.0, 24.0 - 34.0])  # 40 m in 2 s
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_one_near_face_links_two_epochs_only_at_its_own_speed(self):
        f = lambda d, v: dict(d=d, speed=v, far=False)
        a, b = dict(t=10.0, faces=[f(2.0, 1.0)]), dict(t=10.5, faces=[f(1.5, 1.0)])
        self.assertTrue(ps.continuous(a, b, ps.tie(a, b, RULE, min_faces=1), RULE))
        b2 = dict(t=10.5, faces=[f(3.2, 1.0)])  # another face 1.2 m further: not the same one
        self.assertFalse(ps.continuous(a, b2, ps.tie(a, b2, RULE, min_faces=1), RULE))


def grid2(lat, up, step=0.05):
    """Points of an outline: (lateral, height) on a grid over the given ranges."""
    u, v = np.meshgrid(np.arange(lat[0], lat[1] + 1e-9, step), np.arange(up[0], up[1] + 1e-9, step))
    return np.column_stack([u.ravel(), v.ravel()]).astype(np.float32)


SECTION = ((-0.8, 0.8), (-1.3, 1.3))   # the passage about the sensor: 1.6 m wide, 2.6 m high


def outlined(p, hit, through=None, seen=0.0, blocking=False):
    return dict(p=float(p), seen=[seen], n=3, blocking=blocking, hit=hit,
                through=np.zeros((0, 2), np.float32) if through is None else through)


class Sightline(unittest.TestCase):
    """D26 of revisit-joint-fit: a face hides only where it stands in the sightline (recording 9: the wall of a side
    opening, beside the passage, refused the join of the view at 154 s)."""

    def side_opening(self, with_outlines=True):
        across = grid2(*SECTION, step=0.1)
        a = dict(t=(0.0, 1.0), epochs=[dict(t=0.0)], offsets=[0.0],
                 faces=[outlined(p, across) for p in (10.0, 17.0, 30.0)])
        # B stands 25 m on, at a side opening: the opening's wall faces along the passage 1.27 m ahead, 1.4-3.2 m to the
        # side, large enough to count as blocking; the rays down the passage go on past it
        wall = outlined(1.27, grid2((-3.2, -1.4), (-1.0, 0.8)), through=grid2((-0.6, -0.3), (0.5, 1.2)), blocking=True)
        b = dict(t=(40.0, 41.0), epochs=[dict(t=40.0)], offsets=[0.0],
                 faces=[outlined(p - 25.0, across) for p in (10.0, 17.0, 30.0)] + [wall])
        if not with_outlines:
            for f in a["faces"] + b["faces"]:
                for k in ("hit", "through"):
                    f.pop(k)
        return a, b

    def test_the_wall_of_a_side_opening_does_not_refuse_the_join(self):
        a, b = self.side_opening()
        report = {}
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE, report)
        self.assertEqual(len(joins), 1)
        self.assertAlmostEqual(joins[0]["shift"], 25.0, places=6)
        self.assertEqual(report["contradicted"], [])

    def test_without_outlines_the_place_alone_hides_and_the_refusal_is_reported(self):
        a, b = self.side_opening(with_outlines=False)
        report = {}
        joins = ps.build_map([a, b], RULE, report)[2]
        self.assertEqual(joins, [])
        (c,) = report["contradicted"]
        self.assertAlmostEqual(c["shift"], 25.0, places=6)
        self.assertEqual(c["matches"], 3)
        self.assertTrue(any(w.get("kind", "").startswith("hides") and abs(w["hider"] - 26.27) < 1e-6 for w in c["why"]))

    def doorway(self, seen_face_hit):
        # A wall across the passage at 20 m with a doorway (0.8 m wide, 2 m high); rays were seen passing the doorway
        solid = grid2(*SECTION)
        door = (np.abs(solid[:, 0]) < 0.4) & (solid[:, 1] < 0.7)
        wall = outlined(20.0, solid[~door], through=grid2((-0.35, 0.35), (-1.25, 0.65)), blocking=True)
        # B's sensor stands 25 m on (beyond the wall) and saw a face 15 m back, at 10 m: the wall lies between them
        g = outlined(-15.0, seen_face_hit)
        return [wall], [g]

    def test_a_wall_with_a_doorway_hides_nothing_behind_the_doorway(self):
        A, B = self.doorway(grid2((-0.9, 0.9), (-1.2, 0.0)))     # a third of it at the wall: inside the doorway
        why = []
        self.assertEqual(ps.score_shift(A, B, 25.0, RULE, why)[1], 0)
        self.assertEqual(why, [])

    def test_a_wall_with_a_doorway_hides_what_is_behind_its_solid_part(self):
        A, B = self.doorway(grid2((1.5, 2.4), (-1.2, 1.2)))      # at the wall 0.5-0.8 m to the side: the solid part
        why = []
        self.assertEqual(ps.score_shift(A, B, 25.0, RULE, why)[1], 1)
        self.assertEqual(why[0]["kind"], "hides")
        self.assertAlmostEqual(why[0]["hider"], 20.0)
        self.assertAlmostEqual(why[0]["hidden"], 10.0)

    def test_a_merge_keeps_the_outlines_of_both_views(self):
        a, b = self.side_opening()
        _, _, joins, _, maps = ps.build_map([a, b], RULE)
        (m,) = maps.values()
        f30 = [f for f in m if abs(f["p"] - 30.0) < 0.05][0]
        self.assertIn("hit", f30)
        self.assertNotIn("filled", f30)


class Bridged(unittest.TestCase):
    def test_a_span_without_a_station_is_reported_with_its_sigma_and_the_views_not_joined(self):
        groups = [dict(t=(0.0, 1.0), epochs=[dict(t=0.0), dict(t=0.5), dict(t=1.0)]),
                  dict(t=(5.0, 6.0), epochs=[dict(t=5.0), dict(t=5.5)]),
                  dict(t=(10.0, 10.5), epochs=[dict(t=10.0), dict(t=10.5)])]
        comp = [0, 1, 0]
        grid = np.arange(0.0, 11.0, 0.1)
        sigma = np.minimum(np.abs(grid - 1.0), np.abs(grid - 10.0)) * 0.2
        (b,) = ps.bridged_spans(groups, comp, grid, sigma, RULE)
        self.assertEqual((b["t0"], b["t1"]), (1.0, 10.0))
        self.assertAlmostEqual(b["sigma"], 0.9, delta=0.02)
        self.assertEqual(b["unjoined"], ["view 1 (5.00-6.00 s)"])


class Placement(unittest.TestCase):
    def test_a_walk_between_two_stations_is_one_walk(self):
        grid = np.arange(0.0, 30.0, 0.1)
        kind = np.array(["held"] * 20 + ["walk"] * 260 + ["held"] * 19)
        x, sig, res = ps.place(grid, kind, np.zeros(len(grid) - 1), [(1.0, 29.0, 20.0, 0.05)], 0.0, RULE)
        self.assertAlmostEqual(x[290] - x[10], 20.0, delta=0.05)
        self.assertTrue(np.all(np.diff(x) > -1e-3))            # no reversal
        self.assertGreater(sig[150], 10 * sig[290])              # the middle is the least sure

    def test_standing_is_held_and_no_station_means_a_large_sigma(self):
        grid = np.arange(0.0, 20.0, 0.1)
        kind = np.array(["held"] * 20 + ["standing"] * 50 + ["walk"] * 129)
        x, sig, _ = ps.place(grid, kind, np.zeros(len(grid) - 1), [], 0.0, RULE)
        self.assertLess(abs(x[70] - x[20]), 1e-6)
        self.assertGreater(sig[-1], 1.0)


if __name__ == "__main__":
    unittest.main()
