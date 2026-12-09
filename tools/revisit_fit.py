"""Agreement between visits of a place, for any trajectory of a recording (change revisit-joint-fit; no dMapper run).

  python tools/revisit_fit.py check <loop_closure_capture.bin> <recording folder> --range T0 T1 [--range T0 T1 ...]
         [--trajectory FOLDER] [--hold T0 T1 ...] [--out FOLDER] [--set NAME=VALUE ...] [--no-gyro] [--between]
  python tools/revisit_fit.py fit   <loop_closure_capture.bin> <recording folder> --range T0 T1 [--range ...] --out FOLDER
         [--stations FOLDER [--stretch N ...]] [--trajectory FOLDER] [--hold T0 T1 ...] [--gauge T] [--set NAME=VALUE ...]
         [--resume STATE [--first-level L]] [--last-level L] [--force-memory]
  python tools/revisit_fit.py motion <loop_closure_capture.bin> <recording folder> --range T0 T1 [--range ...]
         [--trajectory FOLDER] [--out FOLDER] [--set NAME=VALUE ...]
  python tools/revisit_fit.py probes <loop_closure_capture.bin> <recording folder> --saved FIT_FOLDER --update L.I [...]
         --out FOLDER --set probes=NAME,NAME [--set probe_range=T0,T1] [--set probe_stretch_s=S] [--stations FOLDER]
         [--trajectory FOLDER] [--hold T0 T1 ...] [--force-memory]

Probes (change per-term-probes): fit with --set probes=NAME,NAME (the probes of tools/probes/, and term_share, the term
table), probe_range=T0,T1 and probe_stretch_s=S (default 2) hands each update's linear problem to the probes and writes
their rows to probe_rows.csv; every other file is the same with any probe on or off. probes assembles updates of a saved
fit again from its revisit_state.npz and revisit_moves.npz (no fitting) and runs the probes on them, from the fit's own
inputs; the gyro bias and the accelerometer offset before each update are the moves' own (a fit saved before 2026-12-06
holds none per update: the stage's final ones are taken).

check: the points of the time ranges are placed with the trajectory (the capture's nodes, or a trajectory folder
written by the trajectory tools, one row per node), gathered into small oriented patches (the points of one voxel in
one knot interval, kept if they lie on a plane), and patches of the same place seen at different times are compared:
the distance along the normal from the earlier to the later one, for views of the same pass (0.3 to 5 s apart) and of
another visit (12 s or more apart), by direction (vertical, along the travel, sideways). --hold: the patches of those
times are measured against everything else. Also: how far the trajectory's rotations depart from the integrated gyro.

fit: every visit moves. A correction of the trajectory (a small rotation about the sensor and a translation on knots
every knot_s, linear between) is fitted to pairs of patches seen at different times (both sides move; a patch's weight
over all its pairs is capped), to the gyro between knots (its bias drifting on knots every bias_knot_s, tied to the
readings where the sensor rests), to the accelerometer between knots at all times (design D15: over windows of
force_window_s on either side of every knot, the change of the mean velocity from the positions against the specific
force rotated by the attitudes, with an accelerometer offset unknown; it holds the tilt, standing or walking), and,
with --stations (the --out folder of passage_stations.py), to the stations as measurements along the passage with
their sigma; a direction no patch faces keeps its prior and is flagged. --hold: those views give no pairs and are
measured against the rest afterwards. Writes a trajectory folder, revisit_fit.csv (knots), revisit_pairs.csv (levels).

A portion's fit (change passage-fit-portions): --stretch names the stations' blind stretches of the range (their
stretches.csv); each knot takes the direction of the stretch it lies in (else of the one nearest in time), turned with
the start where the start is turned against the stations' trajectory, and only those stretches' placements are read.
--set end_handle_s=10: the walk before and after the one range moves rigidly with the handle (the fitted nodes of the
first / last 10 s: their mean rotation and the shift that goes with it), blended in over the handle; the trajectory
folder holds the whole walk, revisit_pieces.csv each piece's motion, its lever and the pose across the end. The saved
state names its start, range and stretches; --resume refuses another's. Before each update's pair rows and normal
matrix the fit compares their size with the free memory and stops, writing nothing, unless --force-memory. Above
--set dense_max_unknowns (12000) an update's normal matrix is solved sparse and the sigmas at the end come from solves for
the knots' blocks (design D8); up to it the dense solve and the full inverse, as before. Above it the guard counts the
sparse factor's reservation (750 bytes per matrix entry; before the matrix exists 2000 entries per unknown) against the
free commit, and runs again before the factor with the matrix's own entries.
check --between (two ranges): only pairs with one view in each; revisit_check.csv gains the later range's displacement
against the earlier along the travel, sideways and vertical, with its sigma and the pairs facing each direction.

motion: no points are read. How far the trajectory's own motion departs from the accelerometer: over windows of 1, 2
and 5 s the change of the mean velocity from one half of the window to the other, from the positions and from the
specific force rotated by the trajectory's attitudes (gravity removed). A tilt error of the attitudes shows as a
horizontal mismatch (1 degree: 0.17 m/s2); it is reported as tilt along the walk's extent (positive: the map rises
toward the far end) and across it, per stretch of time, raw and with a constant accelerometer offset removed, and with
the IMU's samples shifted in time (the mismatch must be least near 0). check prints its summary too.

The numbers are agreement between views of this recording, not accuracy. A class without enough patches is
NOT MEASURED. Nothing names a floor, a wall or a passage direction: classes come from gravity and the travel.
"""
import argparse
import csv
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import loop_fine_time as ft  # noqa: E402
import loop_graph as lg  # noqa: E402


@dataclass(frozen=True)
class Rule:
    knot_s: float = 0.2           # a block: the points of one voxel in one knot interval are one patch
    voxel_m: float = 0.15         # the finest voxel (the cache holds about 54k points per second: 0.1 m is too thin)
    min_points: int = 6           # at the finest voxel; a larger voxel needs as many more as its face is larger
    planar_m: float = 0.025       # scatter along the normal at most this, at every voxel size: a plane is thin whatever its
                                  # size; a sliver of two surfaces at the edge of what the sensor sees is as thick as it is cut
    support_share: float = 0.15   # in-plane spread (second axis) at least this share of the voxel
    min_gap_s: float = 0.3        # a patch is never compared with one closer in time
    same_pass_s: float = 5.0      # same pass: at most this far apart
    visit_gap_s: float = 12.0     # another visit: at least this far apart (the fine-time rule's separation)
    normal_deg: float = 25.0      # normals of a pair agree within
    tangent_share: float = 0.75   # a pair's offset in the plane, at most this share of the voxel
    reach_m: float = 1.5          # check: how far along the normal the other patch is looked for
    class_deg: float = 35.0       # a direction class: the normal within this angle of the axis
    region_s: float = 2.0         # the report's rows: by the time of the earlier (or held) view, in steps of this
    min_pairs: int = 20           # fewer patches in a class: NOT MEASURED
    min_info: float = 5.0         # displacement vector: an axis held by less than this many facing patches: NOT MEASURED
    min_voxels: int = 5           # check --between (design D6): a direction whose pairs come from fewer distinct voxels: NOT MEASURED
    gyro_span_s: float = 0.5      # rotations against the gyro are compared over spans of this length
    motion_bin_s: float = 5.0     # the motion against the accelerometer is reported per stretch of this length
    motion_guard_s: float = 0.25  # ... and its time-shift guard uses windows of this half length
    motion_guard_ms: float = 20.0  # ... over shifts up to this, in steps of a fifth of it
    # the fit
    pair_sigma_m: float = 0.01        # floor of a pair's distance sigma
    max_iterations: int = 30          # per level, at most (design D16): a level ends when its update is under
    settle_m: float = 0.002           # this translation and
    settle_deg: float = 0.01          # this rotation; one that reaches max_iterations is reported as not settled
    term_table: bool = True           # per update and stretch of the walk, the share of each term in the solved move
    #                                   (revisit_terms.csv); it reads the update, it changes no result
    dense_max_unknowns: int = 12000   # design D8: up to this many unknowns an update's normal matrix is dense (numpy's solve,
    #                                   the full inverse at the end); above it sparse (scipy's SuperLU), and at the end only the
    #                                   blocks the report needs, by solves
    local_cap_s: float = 0.0          # 0: an update beyond the cap is divided as a whole by its worst knot (a knot anywhere in
    #                                   the walk brakes every other). > 0: per knot, by an envelope of the knots' own excess
    #                                   that falls linearly to none over this many seconds on either side (within a chain)
    reversal_damping: bool = True     # design D29: an update that reverses the last one is shortened. False: every update
    #                                   is taken whole (the coarse levels, whose job is to cross a start that is far off)
    returns_sample: int = 2000        # returns followed through the updates (how far they still move over the last four)
    stretch_s: float = 2.0            # design D30: the applied moves are read per stretch of the walk of this length ...
    stretch_updates: int = 4          # ... over the last this many updates of a level: at rest, back and forth, or still
    cycle_ratio: float = 0.5          # moving; back and forth where the net move is below this share of the distance moved
    sigma_bin_s: float = 5.0          # the sigma of far places: one place per stretch of this length, and every stop
    gyro_arw_deg_sqrt_s: float = 0.0224   # the settings' largest axis
    gyro_scale: float = 0.005         # scale error of the gyro, of the angle turned between two knots
    gyro_floor_deg: float = 0.02      # per knot interval
    bias_sigma_deg_s: float = 0.5     # prior of the gyro bias about its start value where no rest is read
    bias_knot_s: float = 10.0         # the gyro bias on knots this far apart at most, linear between (design D15)
    bias_rw_deg_s_sqrt_s: float = 0.005   # its random walk at least this (the Livox settings' gyro_bias_rw); more if the rests say so
    bias_rest_sigma_deg_s: float = 0.01   # the bias where the sensor rests: the mean gyro there, within this
    rest_gyro_scatter_deg_s: float = 2.0  # a rest: blocks of 1 s whose gyro scatters less than this on every axis (the
    #                                       Mid-360S at rest: up to 0.85 deg/s on recording 9, 0.73 on 6; a hand's tremor adds
    #                                       about 1), whose force size scatters less than this share of its size at rest
    rest_force_share: float = 0.025       # (at rest: 0.015 on recording 9, 0.010 on 6; walking 0.02 to 0.07), and over which
    rest_turn_deg: float = 1.0            # the trajectory turns less than this (a slow steady turn has a quiet gyro: design
    #                                       D19; loose: the odometry's own trajectory turns 0.3-0.4 deg/s at recording 9's
    #                                       end rest, an error the fit is to remove; a steady 2 deg/s turn is refused)
    rest_min_s: float = 3.0               # ... at least this long in a row
    motion_limit_deg: float = 0.3         # the motion check lists its stretches beyond this (R21) ...
    motion_list: int = 5                  # ... and at least this many of its largest, with their times
    force_window_s: float = 2.0       # the accelerometer term: windows of this half length, centred every half of it (0: off;
    #                                   an even number of knot intervals, design D36); chosen from the check, task 2.14
    force_sigma_mps2: float = 0.02    # its sigma per window: a setting, not a measurement (design D18)
    force_independent_mps2: float = 0.004  # the part of that sigma a window shares with no other (design D36): read on
    #                                   recording 9's accepted fits, at most 0.002 on the axes the pairs hold, taken twice
    #                                   that (experiments/passages/chain/bench/accel_correlation.py)
    accel_density_mps2_sqrt_hz: float = 0.0013  # the settings' noise density: the sigma is never below what it integrates to
    force_offset_sigma_mps2: float = 0.1   # the accelerometer offset's prior about zero (the settings' initial sigma)
    force_guard_ms: float = 10.0      # the term is off when the time-shift guard finds its least beyond this
    still_min_s: float = 1.0          # the gauge: a standing moment at least this long
    step_sigma_m: float = 0.05        # random walk of the translation correction per knot interval (not along a passage)
    step_sigma_deg: float = 0.05      # the same for the rotation, only without a gyro
    walk_acc_mps2: float = 1.0        # along a passage: second difference of the correction (as the stations' placement)
    station_sigma_max_m: float = 0.25  # a placement sigma up to this is a station view
    gauge_sigma_m: float = 0.001
    gauge_sigma_deg: float = 0.01
    weak_ratio: float = 1.0           # a direction is held by the prior where the pairs' information is below this share of the rest's
    beyond_factor: float = 3.0        # the start is too far off: counterparts found only between the gate and this many gates
    # the coarse tie along the travel (before the levels)
    tie_window_s: float = 2.0
    tie_step_s: float = 1.0
    tie_reach_m: float = 6.0          # slides tried along the travel, either way
    tie_slide_m: float = 0.1
    tie_height_m: float = 1.35        # a counterpart may lie this far along the normal (the height is not known yet)
    tie_agree_m: float = 0.03         # patches of a block agree on one offset within this
    tie_min_patches: int = 100        # vertical-facing patches of a window with a counterpart, at least
    tie_min_purity: float = 0.6
    tie_margin: float = 0.05          # the best slide's lead over the best 0.5 m or more away
    tie_apart_m: float = 0.5
    tie_run: int = 3                  # windows in a row that agree, at least
    tie_run_spread_m: float = 0.3     # windows in a row agree within this
    tie_sigma_m: float = 0.15
    # what one view saw through, another may not fill (design D11)
    tie_turnaround: bool = False      # the shape tie (D10) compares with views 12 s back in any direction (True: the other
                                      # direction 4 s back, as free space does; it gave a wrong tie at a far turn)
    tie_axis_from_points: bool = False  # the shape tie slides along the travel (True: the main direction of what the window
                                        # sees; with it a stair's tie of +2.6 m was lost)
    tie_gap_s: float = 4.0            # earlier views: another visit (visit_gap_s back) or a turn-around (opposite travel), this far back
    through_min_rays: int = 3         # a voxel is seen through if this many rays cross it ...
    through_margin_m: float = 0.3     # ... on their way to an end this much further on
    through_back_m: float = 8.0       # rays are followed back from their end this far at most
    through_stride: int = 2           # every n-th point's ray
    tie_conflict_min: int = 3         # slides within this many contradictions of the least are possible, or within
    tie_conflict_share: float = 0.25  # this share of the least (a remaining fault), or within
    tie_conflict_rise_share: float = 0.05  # this share of the curve's rise (its median above its least)
    tie_conflict_rise: int = 30       # the curve's median must rise this much above its least: else it does not bound
    tie_bound_m: float = 0.6          # possible slides no wider than this bound the place
    clear_ratio: float = 0.5          # a pair is kept only if the nearest counterpart in a block is nearer than this share of the next
    held_ratio: float = 0.002         # a knot's motion (rotation and translation) is held by the pairs in a direction whose
                                      # information (less what the normals' noise alone would give) is at least this share of the best's
    stay_sigma_m: float = 0.3         # the start is believed within this (per knot) in the motions the pairs do not hold ...
    stay_sigma_deg: float = 2.0       # ... and within this for its rotation
    stay_from_stations: bool = False  # along the stations' direction the start is believed only as well as the stations
    #                                   place it there (their stated sigma at the knot, every view, at least stay_sigma_m):
    #                                   a bridge the stations place 1.5 m off must not be held at 0.3 m against the IMU
    free_space_round: bool = True     # the free-space round after the first fit (design D11)
    # the walk beyond the range (change passage-fit-portions, design D3)
    end_handle_s: float = 0.0         # 0: the nodes beyond are carried with the nearest fitted node (design D25). > 0: with the
    #                                   rigid motion of the fitted nodes of this many seconds at that end of the range (their
    #                                   mean rotation and the shift that goes with it), blended in over those seconds
    piece_move_warn_m: float = 1.0    # a warning when a carried piece's shift exceeds this ...
    piece_turn_warn_m: float = 0.10   # ... or the spread of the handle's rotation times the distance to its farthest node


# ---- constants of the coarse tie along the travel (design D10) are in Rule below the fit's ----
# levels of the fit: (voxel as a multiple of voxel_m, gate along the normal [m]). Small faces need the fine voxel with a
# long gate (a step edge 0.9 m off), so the two are set apart.
LEVELS = ((4.0, 1.5), (2.0, 1.0), (1.0, 1.0), (1.0, 0.3), (1.0, 0.1))


PAIR_CHUNK = 20000  # patches looked from at a time in find_pairs
GRAVITY = 9.80665  # [m/s2]
MOTION_WINDOWS = (1.0, 2.0, 5.0)  # half lengths of the windows of the motion against the accelerometer [s]
AXES = ("vertical", "along", "sideways")
SEPARATIONS = ("same pass", "another visit")


# ---- rotations -------------------------------------------------------------------------------------------------------------
def rot_exp(v):
    """Rotation vectors (n, 3) -> matrices (n, 3, 3)."""
    v = np.atleast_2d(np.asarray(v, float))
    th = np.linalg.norm(v, axis=1)
    k = np.divide(v, th[:, None], out=np.zeros_like(v), where=th[:, None] > 1e-12)
    K = np.zeros((len(v), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -k[:, 2], k[:, 1], k[:, 2], -k[:, 0], -k[:, 1], k[:, 0]
    s, c = np.sin(th)[:, None, None], np.cos(th)[:, None, None]
    return np.eye(3) + s * K + (1 - c) * (K @ K)


def rot_log(R):
    """Matrices (n, 3, 3) -> rotation vectors (n, 3) (angles below pi)."""
    R = np.asarray(R, float).reshape(-1, 3, 3)
    w = np.column_stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]])
    s = 0.5 * np.linalg.norm(w, axis=1)
    c = 0.5 * (np.trace(R, axis1=1, axis2=2) - 1.0)
    th = np.arctan2(s, c)
    f = np.divide(th, 2.0 * s, out=np.full_like(th, 0.5), where=s > 1e-9)
    return w * f[:, None]


# ---- inputs ----------------------------------------------------------------------------------------------------------------
@dataclass
class Track:
    t: np.ndarray       # (N,) node times [s]
    pose: np.ndarray    # (N, 4, 4)
    unix: np.ndarray    # (N,) unix stamps of the nodes [ns]
    first: np.ndarray   # (W + 1,) first node of each window
    cap: object = None  # the capture it came from (for writing a trajectory folder)


def load_track(capture, trajectory=None):
    cap = lg.read_capture(capture)
    pose = cap.node_pose.copy()
    if trajectory is not None:
        rows = np.loadtxt(Path(trajectory) / "trajectory_lio_0.csv", skiprows=1, usecols=range(1, 13))
        if len(rows) != len(pose):
            raise SystemExit(f"{trajectory}: {len(rows)} rows, the capture has {len(pose)} nodes (a trajectory folder of the trajectory tools is needed)")
        stamps = np.loadtxt(Path(trajectory) / "trajectory_lio_0.csv", skiprows=1, usecols=0, dtype=np.int64)
        off = np.abs(stamps - np.rint(cap.node_t * 1e9).astype(np.int64))
        if off.max() > 1000:
            raise SystemExit(f"{trajectory}: its time stamps differ from the capture's nodes by up to {off.max() / 1e6:.3f} ms (another recording or run)")
        pose[:, :3, :4] = rows.reshape(-1, 3, 4)
    unix = np.asarray(cap.node_unix_ns, float)
    unix = unix * 1e9 if unix.max() < 1e12 else unix
    return Track(t=cap.node_t, pose=pose, unix=unix, first=cap.win_first_node, cap=cap)


def load_points(track, recording, ranges):
    """The cached points of the time ranges. -> (node (n,) global, xyz (n, 3) in the node's frame, t (n,))"""
    cache = Path(recording) / "cache"
    start = track.t[track.first[:-1]]
    end = np.r_[start[1:], track.t[-1]]
    node, xyz, tt = [], [], []
    for w in range(len(start)):
        if not any(end[w] > a and start[w] < b for a, b in ranges):
            continue
        r = np.fromfile(cache / f"intermediate_points_{w}.cache", ft.CACHE_POINT)
        n_nodes = track.first[w + 1] - track.first[w]
        ok = (r["node"] >= 0) & (r["node"] < n_nodes) & np.any([(r["t"] >= a) & (r["t"] < b) for a, b in ranges], axis=0)
        node.append(track.first[w] + r["node"][ok].astype(np.int64))
        xyz.append(r["xyz"][ok].astype(float))
        tt.append(r["t"][ok].astype(float))
    if not node:
        raise SystemExit("no points in the time ranges")
    return np.concatenate(node), np.concatenate(xyz), np.concatenate(tt)


def place(pose, node, xyz):
    """-> (world points (n, 3), the sensor's place for each point (n, 3))"""
    return np.einsum("nij,nj->ni", pose[node, :3, :3], xyz) + pose[node, :3, 3], pose[node, :3, 3]


# ---- patches ---------------------------------------------------------------------------------------------------------------
def form_patches(X, S, t, rule=Rule(), voxel=None):
    """The points of one voxel in one knot interval are a group; a group on a plane is a patch. -> dict of arrays per
    group: c (centroid), n (normal toward the sensor), sn (scatter along the normal), spread, cnt, block, tm (mean
    time), iv (voxel index), ok (a patch), and the moments about the voxel's centre (m1, m2) for pooling."""
    voxel = rule.voxel_m if voxel is None else voxel
    block = np.floor(t / rule.knot_s).astype(np.int64)
    iv = np.floor(X / voxel).astype(np.int64)
    lo = iv.min(axis=0)
    iv0 = iv - lo
    dims = iv0.max(axis=0) + 1
    nv = int(dims[0]) * int(dims[1]) * int(dims[2])
    vkey = (iv0[:, 0] * dims[1] + iv0[:, 1]) * dims[2] + iv0[:, 2]
    b0 = int(block.min())
    uk, inv, cnt = np.unique((block - b0) * nv + vkey, return_inverse=True, return_counts=True)
    G = len(uk)
    q = X - (iv + 0.5) * voxel

    def total(w):
        return np.bincount(inv, weights=w, minlength=G)

    m1 = np.column_stack([total(q[:, i]) for i in range(3)])
    m2 = np.column_stack([total(q[:, i] * q[:, j]) for i, j in ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))])
    tm = total(t) / cnt
    sensor = np.column_stack([total(S[:, i]) for i in range(3)]) / cnt[:, None]
    gv = uk % nv
    giv = np.column_stack([gv // (dims[1] * dims[2]), (gv // dims[2]) % dims[1], gv % dims[2]]) + lo
    mean, normal, sn, spread = plane_of(cnt, m1, m2)
    c = (giv + 0.5) * voxel + mean
    normal = normal * np.where(np.sum((sensor - c) * normal, axis=1) < 0, -1.0, 1.0)[:, None]
    ok = (cnt >= rule.min_points * (voxel / rule.voxel_m) ** 2) & (sn <= rule.planar_m) & (spread >= rule.support_share * voxel)
    return dict(c=c, n=normal, sn=sn, spread=spread, cnt=cnt, block=uk // nv + b0, tm=tm, iv=giv, ok=ok, m1=m1, m2=m2, voxel=voxel, group=inv,
                sensor=sensor)


def plane_of(cnt, m1, m2):
    """From moments about a common origin: mean, the direction of least scatter, the scatter along it, the spread along
    the second axis."""
    mean = m1 / cnt[:, None]
    C = np.zeros((len(cnt), 3, 3))
    for k, (i, j) in enumerate(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
        C[:, i, j] = C[:, j, i] = m2[:, k] / cnt - mean[:, i] * mean[:, j]
    vals, vecs = np.linalg.eigh(C)
    return mean, vecs[:, :, 0], np.sqrt(np.maximum(vals[:, 0], 0.0)), np.sqrt(np.maximum(vals[:, 1], 0.0))


def find_pairs(P, rule=Rule(), reach=None, held=None, raw=False, _src=None):
    """For each patch (the subject's reference), the patches of other times at the same place: looked for along its
    normal within `reach`, with the normal within normal_deg and the in-plane offset within the voxel. Per patch and
    other block the nearest one; per patch and separation class the median over the other blocks.
    Without `held`: the earlier patch against later ones, d = how far the later lies along the earlier's normal.
    With `held` (per group, bool): held patches against all others, d = how far the held lies along the normal.
    raw: every pair (the earlier patch a, the later b; per a and other block the nearest), any separation from the gap
    on: dict(a, b, d, n (the pair's normal), dt).
    -> dict(a (group index), sep (0 same pass, 1 another visit), d, blocks)"""
    reach = rule.reach_m if reach is None else reach
    voxel = P["voxel"]
    idx = np.flatnonzero(P["ok"])
    if len(idx) == 0:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    c, n, tm, blk, iv = P["c"][idx], P["n"][idx], P["tm"][idx], P["block"][idx], P["iv"][idx]
    lo = iv.min(axis=0)
    dims = iv.max(axis=0) - lo + 1
    vk = ((iv[:, 0] - lo[0]) * dims[1] + (iv[:, 1] - lo[1])) * dims[2] + (iv[:, 2] - lo[2])
    order = np.argsort(vk, kind="stable")
    uv, start, count = np.unique(vk[order], return_index=True, return_counts=True)
    src = np.arange(len(idx)) if held is None else np.flatnonzero(held[idx])
    if _src is None and len(src) > PAIR_CHUNK:
        # in pieces of the patches looked from: every step below is per patch, and the candidates of a whole
        # recording at once do not fit in memory
        parts = [find_pairs(P, rule, reach, held, raw, src[i:i + PAIR_CHUNK]) for i in range(0, len(src), PAIR_CHUNK)]
        parts = [q for q in parts if len(q["a"])]
        if not parts:
            return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
        return {k: np.concatenate([q[k] for q in parts]) for k in parts[0]}
    if _src is not None:
        src = _src
    A, B = [], []
    K = int(np.ceil(reach / voxel))
    for k in range(-K, K + 1):
        tgt = np.floor((c[src] + k * voxel * n[src]) / voxel).astype(np.int64) - lo
        inb = np.all((tgt >= 0) & (tgt < dims), axis=1)
        tk = (tgt[inb, 0] * dims[1] + tgt[inb, 1]) * dims[2] + tgt[inb, 2]
        j = np.minimum(np.searchsorted(uv, tk), len(uv) - 1)
        hit = uv[j] == tk
        a, s0, m = src[inb][hit], start[j[hit]], count[j[hit]]
        tot = int(m.sum())
        if tot == 0:
            continue
        rep = np.repeat(np.arange(len(a)), m)
        A.append(a[rep])
        B.append(order[s0[rep] + np.arange(tot) - np.repeat(np.cumsum(m) - m, m)])
    if not A:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    a, b = np.concatenate(A), np.concatenate(B)
    _, first = np.unique(a * len(idx) + b, return_index=True)
    a, b = a[first], b[first]
    dt = tm[b] - tm[a]
    if held is None:
        keep = dt >= rule.min_gap_s
        sign = 1.0
    else:
        keep = (np.abs(dt) >= rule.min_gap_s) & ~held[idx][b]
        sign = -1.0
    a, b, dt = a[keep], b[keep], np.abs(dt[keep])
    nb = n[a] + n[b]
    cosine = np.sum(n[a] * n[b], axis=1)
    nb = nb / np.maximum(np.linalg.norm(nb, axis=1), 1e-12)[:, None]
    delta = c[b] - c[a]
    d = np.sum(nb * delta, axis=1)
    tang = np.linalg.norm(delta - d[:, None] * nb, axis=1)
    keep = (cosine >= np.cos(np.radians(rule.normal_deg))) & (tang <= rule.tangent_share * voxel) & (np.abs(d) <= reach)
    a, b, dt, d, nb = a[keep], b[keep], dt[keep], sign * d[keep], nb[keep]
    if raw:
        o = np.lexsort((np.abs(d), blk[b], a))
        a, b, d, dt, nb = a[o], b[o], d[o], dt[o], nb[o]
        if len(a) == 0:
            return dict(a=a, b=b, d=d, n=nb, dt=dt)
        head = np.r_[True, (a[1:] != a[:-1]) | (blk[b][1:] != blk[b][:-1])]
        # the next candidate of the same patch in the same block (another surface along the normal): if it is about as
        # near, the pair is ambiguous and dropped (two like faces one spacing apart, the sensor half a spacing off)
        nxt = np.r_[np.abs(d[1:]), np.inf]
        nxt = np.where(np.r_[head[1:], True], np.inf, nxt)
        clear = np.abs(d) <= np.maximum(rule.clear_ratio * nxt, 2.0 * rule.pair_sigma_m)
        keep = head & clear
        return dict(a=idx[a[keep]], b=idx[b[keep]], d=d[keep], n=nb[keep], dt=dt[keep])
    sep = np.where(dt <= rule.same_pass_s, 0, np.where(dt >= rule.visit_gap_s, 1, -1))
    keep = sep >= 0
    a, b, d, sep = a[keep], b[keep], d[keep], sep[keep]
    if len(a) == 0:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    # per (a, other block): the nearest
    o = np.lexsort((np.abs(d), blk[b], a))
    a, b, d, sep = a[o], b[o], d[o], sep[o]
    head = np.r_[True, (a[1:] != a[:-1]) | (blk[b][1:] != blk[b][:-1])]
    a, d, sep = a[head], d[head], sep[head]
    # per (a, separation): the median over the other blocks
    o = np.lexsort((d, sep, a))
    a, d, sep = a[o], d[o], sep[o]
    head = np.flatnonzero(np.r_[True, (a[1:] != a[:-1]) | (sep[1:] != sep[:-1])])
    size = np.diff(np.r_[head, len(a)])
    return dict(a=idx[a[head]], sep=sep[head], d=d[head + size // 2], blocks=size)


# ---- the travel, the places ----------------------------------------------------------------------------------------------
def travel_of(track, times):
    """The horizontal direction of travel and the path length at `times`, from the positions smoothed over 1 s; where
    the sensor moves less than 0.15 m/s the last direction is kept."""
    step = 0.1
    g = np.arange(track.t[0], track.t[-1] + step, step)
    p = np.column_stack([np.interp(g, track.t, track.pose[:, i, 3]) for i in range(3)])
    k = np.ones(11) / 11.0
    ps = np.column_stack([np.convolve(np.pad(p[:, i], 5, mode="edge"), k, mode="valid") for i in range(3)])
    v = np.gradient(ps, step, axis=0)
    v[:, 2] = 0.0
    speed = np.linalg.norm(v, axis=1)
    moving = speed >= 0.15
    last = np.maximum.accumulate(np.where(moving, np.arange(len(g)), -1))
    nxt = np.flatnonzero(moving)
    last = np.where(last < 0, nxt[0] if len(nxt) else 0, last)
    direction = v[last] / np.maximum(speed[last], 1e-9)[:, None]
    if not len(nxt):
        direction[:] = (1.0, 0.0, 0.0)
    path = np.r_[0.0, np.cumsum(np.where(moving[1:], speed[1:] * step, 0.0))]
    j = np.clip(np.rint((np.asarray(times) - g[0]) / step).astype(int), 0, len(g) - 1)
    return direction[j], path[j]


def axis_of(normal, travel, rule=Rule()):
    """Per patch: the axis its normal is within class_deg of (0 vertical, 1 along the travel, 2 sideways, -1 none), and
    the sign of the normal along that axis."""
    side = np.cross(np.array([0.0, 0.0, 1.0]), travel)
    comp = np.column_stack([normal[:, 2], np.sum(normal * travel, axis=1), np.sum(normal * side, axis=1)])
    k = np.argmax(np.abs(comp), axis=1)
    val = comp[np.arange(len(k)), k]
    return np.where(np.abs(val) >= np.cos(np.radians(rule.class_deg)), k, -1), np.sign(val)


def class_displacement(normals, d, axes, cluster, rule=Rule(), passes=4):
    """Design D6: the displacement per direction, each from the pairs whose normal faces it (within class_deg) only: a
    wall's pairs say nothing of a move along the wall, and in a joint solve their normals' noise pulls that component
    toward zero (4 % on the made-up passage). The other components, from their own classes, are taken off first (a few
    passes in turn). Robust as `displacement`; the sigma counts the clusters (the earlier patch's voxel) as the
    independent evidence: the sandwich over the clusters' summed gradients, with the small-sample factor G/(G-1) for G
    clusters (the summed gradients sum to zero at the solution: G clusters leave G-1 degrees of freedom). A direction
    held by less than min_info in squared cosines, or whose pairs come from fewer than min_voxels clusters: nan (value
    and sigma; the others are fitted as before). -> (components (3,), sigmas (3,))"""
    proj = normals @ axes.T
    facing = np.abs(proj) >= np.cos(np.radians(rule.class_deg))
    cls = np.where(facing.any(axis=1), np.argmax(np.abs(proj), axis=1), -1)
    held = np.array([np.sum(proj[cls == k, k] ** 2) >= rule.min_info for k in range(3)])
    comp, sigma = np.zeros(3), np.full(3, np.nan)
    w = np.ones(len(d))
    for _ in range(passes):
        for k in np.flatnonzero(held):
            m = cls == k
            p, rest = proj[m, k], d[m] - proj[m] @ np.where(np.arange(3) == k, 0.0, comp)
            wk = np.ones(m.sum())
            for _ in range(8):
                s = float(np.sum(wk * p * rest) / np.sum(wk * p * p))
                r = p * s - rest
                scale = max(1.4826 * np.median(np.abs(r)), 0.005)
                wk = np.where(np.abs(r) <= 2.0 * scale, 1.0, 2.0 * scale / np.maximum(np.abs(r), 1e-12))
            comp[k], w[m] = s, wk
    for k in np.flatnonzero(held):
        m = cls == k
        p = proj[m, k]
        r = p * comp[k] - (d[m] - proj[m] @ np.where(np.arange(3) == k, 0.0, comp))
        _, c = np.unique(cluster[m], axis=0, return_inverse=True)
        g = np.bincount(np.asarray(c).ravel(), weights=w[m] * p * r)
        G = len(g)
        if G >= max(rule.min_voxels, 2):
            sigma[k] = float(np.sqrt(G / (G - 1) * np.sum(g ** 2)) / np.sum(w[m] * p * p))
    comp[~held | ~np.isfinite(sigma)] = np.nan
    return comp, sigma


def displacement(normals, d, axes, rule=Rule()):
    """The one displacement that explains the distances d along the normals, robustly, in the axes that patches face:
    an axis is held if the patches within class_deg of it sum to at least min_info (in squared cosines); the others
    are nan and take no part. -> (components along `axes` (3 unit rows), their sigmas)"""
    comp, sigma = np.full(3, np.nan), np.full(3, np.nan)
    proj = normals @ axes.T
    facing = np.abs(proj) >= np.cos(np.radians(rule.class_deg))
    held = np.sum(np.where(facing, proj * proj, 0.0), axis=0) >= rule.min_info
    if not held.any() or len(d) < 3:
        return comp, sigma
    A = proj[:, held]
    w = np.ones(len(d))
    for _ in range(8):
        s = np.linalg.solve((A * w[:, None]).T @ A, (A * w[:, None]).T @ d)
        r = A @ s - d
        scale = max(1.4826 * np.median(np.abs(r)), 0.005)
        w = np.where(np.abs(r) <= 2.0 * scale, 1.0, 2.0 * scale / np.maximum(np.abs(r), 1e-12))
    comp[held] = s
    sigma[held] = scale * np.sqrt(np.diag(np.linalg.inv(A.T @ A)))
    return comp, sigma


# ---- the report ------------------------------------------------------------------------------------------------------------
def agreement(P, pairs, track, rule=Rule()):
    """Rows per time step of the earlier (or held) view, separation and axis: n, the median of the signed distance (the
    later, or the held, along +axis), the median and the 90th percentile of its size; and per step and separation the
    displacement vector. The step's label carries the path length there (this trajectory's). Time steps, not places:
    the trajectories that are compared put the same view at different places.
    -> (rows, vectors); a row: dict(place, sep, axis, n, signed, size, p90); n < min_pairs: nan values."""
    a, sep, d = pairs["a"], pairs["sep"], pairs["d"]
    travel, path = travel_of(track, P["tm"][a])
    axis, sgn = axis_of(P["n"][a], travel, rule)
    ckey = np.floor(P["tm"][a] / rule.region_s).astype(np.int64)
    rows, vectors = [], []
    for ck in [None] + sorted(set(ckey.tolist())):
        mc = np.ones(len(a), bool) if ck is None else ckey == ck
        label = "all" if ck is None else f"{ck * rule.region_s:g} s, {np.median(path[mc]):.0f} m"
        for s in (0, 1):
            ms = mc & (sep == s)
            for ax in range(3):
                m = ms & (axis == ax)
                v = d[m] * sgn[m]
                if m.sum() < rule.min_pairs:
                    rows.append(dict(place=label, sep=s, axis=ax, n=int(m.sum()), signed=np.nan, size=np.nan, p90=np.nan))
                else:
                    rows.append(dict(place=label, sep=s, axis=ax, n=int(m.sum()), signed=float(np.median(v)),
                                     size=float(np.median(np.abs(v))), p90=float(np.percentile(np.abs(v), 90))))
            if ms.sum() >= rule.min_pairs:
                tr = travel[ms].mean(axis=0)
                tr = tr / max(np.linalg.norm(tr), 1e-9)
                axes = np.array([[0.0, 0.0, 1.0], tr, np.cross([0.0, 0.0, 1.0], tr)])
                comp, sig = displacement(P["n"][a][ms], d[ms], axes, rule)
            else:
                comp, sig = np.full(3, np.nan), np.full(3, np.nan)
            vectors.append(dict(place=label, sep=s, n=int(ms.sum()), comp=comp, sigma=sig))
    return rows, vectors


def thickness(P, track, rule=Rule()):
    """Per voxel seen in two visits (its blocks at least visit_gap_s apart, one of them a patch): the scatter along the
    normal of all its points together, by the axis of that normal. -> rows dict(axis, n, median, p90), and the median
    scatter of single patches."""
    key = P["iv"][:, 0] * 1000003 * 1000003 + P["iv"][:, 1] * 1000003 + P["iv"][:, 2]
    uk, inv = np.unique(key, return_inverse=True)
    V = len(uk)
    cnt = np.bincount(inv, weights=P["cnt"], minlength=V)
    m1 = np.column_stack([np.bincount(inv, weights=P["m1"][:, i], minlength=V) for i in range(3)])
    m2 = np.column_stack([np.bincount(inv, weights=P["m2"][:, i], minlength=V) for i in range(6)])
    tmin = np.full(V, np.inf)
    tmax = np.full(V, -np.inf)
    np.minimum.at(tmin, inv, P["tm"])
    np.maximum.at(tmax, inv, P["tm"])
    anyok = np.bincount(inv, weights=P["ok"], minlength=V) > 0
    two = anyok & (tmax - tmin >= rule.visit_gap_s) & (cnt >= 2 * rule.min_points)
    _, normal, sn, _ = plane_of(cnt[two], m1[two], m2[two])
    t_first = tmin[two]
    travel, _ = travel_of(track, t_first)
    axis, _ = axis_of(normal, travel, rule)
    rows = []
    for ax in range(3):
        m = axis == ax
        rows.append(dict(axis=ax, n=int(m.sum()), median=float(np.median(sn[m])) if m.sum() >= rule.min_pairs else np.nan,
                         p90=float(np.percentile(sn[m], 90)) if m.sum() >= rule.min_pairs else np.nan))
    single = float(np.median(P["sn"][P["ok"]])) if P["ok"].any() else np.nan
    return rows, single


def imu_index(track, imu):
    """The IMU sample of each node (the nodes are IMU samples)."""
    k = np.clip(np.searchsorted(imu["unix_ns"], track.unix), 0, len(imu["unix_ns"]) - 1)
    k = np.where((k > 0) & (np.abs(imu["unix_ns"][np.maximum(k - 1, 0)] - track.unix) < np.abs(imu["unix_ns"][k] - track.unix)), k - 1, k)
    if np.max(np.abs(imu["unix_ns"][k] - track.unix)) > 2.5e6:
        raise SystemExit("the nodes' stamps are not IMU samples of this recording (more than 2.5 ms apart)")
    return k


def rest_size(acc):
    """The size of the specific force at rest, in the accelerometer's unit: the median size in the quietest twentieth of
    the recording's blocks of 250 samples."""
    size = np.linalg.norm(acc, axis=1)
    n = len(size) // 250
    if n < 20:
        return float(np.median(size))
    blocks = size[:n * 250].reshape(n, 250)
    quiet = np.argsort(blocks.std(axis=1))[:max(n // 20, 1)]
    return float(np.median(blocks[quiet]))


def twice_integrated(q, dt):
    """q (n - 1, ...) constant on the intervals between n nodes -> its second integral at the nodes (zero and at rest
    at the first node; the constants cancel in every difference used)."""
    step = dt.reshape((-1,) + (1,) * (q.ndim - 1))
    zero = np.zeros_like(q[:1])
    v = np.concatenate([zero, np.cumsum(q * step, axis=0)])
    return np.concatenate([zero, np.cumsum(v[:-1] * step + 0.5 * q * step ** 2, axis=0)])


def extent_axis(track, ranges):
    """The horizontal unit vector from where the first range starts to the farthest place of the ranges."""
    m = np.any([(track.t >= a) & (track.t < b) for a, b in ranges], axis=0)
    p = track.pose[m, :2, 3]
    far = p[np.argmax(np.linalg.norm(p - p[0], axis=1))] - p[0]
    if np.linalg.norm(far) < 0.5:
        return np.array([1.0, 0.0, 0.0])
    return np.r_[far / np.linalg.norm(far), 0.0]


def motion_against_accelerometer(track, imu, ranges, window_s, shift_s=None):
    """The trajectory's motion against the accelerometer over windows of half length window_s, centred every half of
    it inside the ranges: the mean velocity of the second half minus that of the first, over the time between the
    halves' middles (an acceleration), from the positions minus from the specific force (sample k covers the interval
    that starts at node k; rotated by the attitudes, gravity removed, integrated twice). shift_s: the IMU's samples are
    read that much later (interpolated; None: the nodes' own samples).
    -> dict(t (n,), m (n, 3) [m/s2] in the world, A (n, 3, 3): an accelerometer offset b [m/s2, body] changes m by A @ b)"""
    t, R, p = track.t, track.pose[:, :3, :3], track.pose[:, :3, 3]
    if shift_s is not None:
        f = np.column_stack([np.interp(track.unix + shift_s * 1e9, imu["unix_ns"], imu["acc"][:, c]) for c in range(3)])
    else:
        f = imu["acc"][imu_index(track, imu)]
    unit = GRAVITY / rest_size(imu["acc"])
    dt = np.diff(t)
    Rm = 0.5 * (R[:-1] + R[1:])
    a = np.einsum("nij,nj->ni", Rm, f[:-1]) * unit - np.array([0.0, 0.0, GRAVITY])
    x, XR = twice_integrated(a, dt), twice_integrated(Rm, dt)
    T = float(window_s)
    centres = [np.arange(lo + T, hi - T + 1e-9, T / 2.0) for lo, hi in ranges if hi - lo >= 2.0 * T]
    tc = np.concatenate(centres) if centres else np.zeros(0)
    tc = tc[(tc - T >= t[0]) & (tc + T <= t[-1])]
    i, j, k = (np.clip(np.searchsorted(t, tc + d), 0, len(t) - 1) for d in (-T, 0.0, T))
    ok = (i < j) & (j < k)
    i, j, k = i[ok], j[ok], k[ok]

    def change(q):
        shape = (-1,) + (1,) * (q.ndim - 1)
        return ((q[k] - q[j]) / (t[k] - t[j]).reshape(shape) - (q[j] - q[i]) / (t[j] - t[i]).reshape(shape)) / (0.5 * (t[k] - t[i])).reshape(shape)

    return dict(t=t[j], m=change(p) - change(x), A=change(XR))


def accelerometer_offset(mo):
    """The constant offset [m/s2, body] that takes the most of the mismatch away (rows beyond three robust sigmas of the
    first solution left out once)."""
    A, m = mo["A"].reshape(-1, 3), mo["m"].ravel()
    if len(m) < 30:
        return np.zeros(3)
    b = -np.linalg.lstsq(A, m, rcond=None)[0]
    r = (mo["m"] + mo["A"] @ b)
    size = np.linalg.norm(r, axis=1)
    keep = size <= 3.0 * 1.4826 * np.median(size) + 1e-12
    if 30 <= keep.sum() < len(keep):
        b = -np.linalg.lstsq(mo["A"][keep].reshape(-1, 3), mo["m"][keep].ravel(), rcond=None)[0]
    return b


def tilt_of(m, axis):
    """A horizontal mismatch as a tilt of the attitudes [deg]: (toward the axis: positive when what lies ahead along the
    axis is placed too high; across it: positive when what lies to the left of the axis is placed too high)."""
    left = np.cross([0.0, 0.0, 1.0], axis)
    return np.degrees(m @ axis / GRAVITY), np.degrees(m @ left / GRAVITY)


def motion_table(track, imu, ranges, rule=Rule(), windows=MOTION_WINDOWS, offset=None, shift_s=None):
    """Per window length and stretch of motion_bin_s: the tilt the accelerometer asks for, raw and with a constant
    accelerometer offset removed (fitted per window length unless given).
    -> dict(axis, offset {T: b}, rows [dict(window, t0, n, rise, across, rise_raw, across_raw, vertical [m/s2], scatter [deg])])"""
    axis = extent_axis(track, ranges)
    out = dict(axis=axis, offset={}, rows=[])
    for T in windows:
        mo = motion_against_accelerometer(track, imu, ranges, T, shift_s)
        if len(mo["t"]) == 0:
            continue
        b = accelerometer_offset(mo) if offset is None else np.asarray(offset, float)
        out["offset"][T] = b
        left = mo["m"] + mo["A"] @ b
        rise, across = tilt_of(left, axis)
        rise_raw, across_raw = tilt_of(mo["m"], axis)
        for lo, hi in ranges:
            for t0 in np.arange(lo, hi, rule.motion_bin_s):
                w = (mo["t"] >= t0) & (mo["t"] < min(t0 + rule.motion_bin_s, hi))
                if not w.any():
                    continue
                med = np.median(rise[w])
                out["rows"].append(dict(window=T, t0=float(t0), n=int(w.sum()), rise=float(med), across=float(np.median(across[w])),
                                        rise_raw=float(np.median(rise_raw[w])), across_raw=float(np.median(across_raw[w])),
                                        vertical=float(np.median(left[w, 2])),
                                        scatter=float(1.4826 * np.median(np.abs(rise[w] - med))) if w.sum() >= 3 else np.nan))
    return out


def time_shift_guard(track, imu, ranges, rule=Rule()):
    """The size of the horizontal mismatch over short windows with the IMU's samples shifted in time.
    -> (shifts [ms], rms [m/s2], the shift of the least or None when the curve does not turn inside the shifts)"""
    shifts = np.linspace(-rule.motion_guard_ms, rule.motion_guard_ms, 11)
    rms = []
    for sh in shifts:
        mo = motion_against_accelerometer(track, imu, ranges, rule.motion_guard_s, sh * 1e-3)
        h = mo["m"][:, :2] - np.median(mo["m"][:, :2], axis=0) if len(mo["t"]) else np.zeros((0, 2))
        rms.append(float(np.sqrt(np.mean(np.sum(h ** 2, axis=1)))) if len(h) >= 30 else np.nan)
    rms = np.array(rms)
    if not np.all(np.isfinite(rms)):
        return shifts, rms, None
    q = int(np.argmin(rms))
    if q in (0, len(rms) - 1) or rms.max() - rms[q] < 0.02 * rms[q]:
        return shifts, rms, None
    c = np.polyfit(shifts[q - 1:q + 2], rms[q - 1:q + 2], 2)
    return shifts, rms, float(-c[1] / (2.0 * c[0]))


def largest_stretches(rows, window, rule=Rule()):
    """The stretches of one window length beyond motion_limit_deg (rise or across), and at least the motion_list
    largest, largest first. -> [(t0, rise, across)] and the number beyond the limit"""
    rows = [r for r in rows if r["window"] == window]
    size = lambda r: max(abs(r["rise"]), abs(r["across"]))
    over = sum(size(r) > rule.motion_limit_deg for r in rows)
    top = sorted(rows, key=lambda r: -size(r))[:max(over, rule.motion_list)]
    return [(r["t0"], r["rise"], r["across"]) for r in top], over


def print_motion(track, imu, ranges, rule=Rule(), log=print, table=True):
    out = motion_table(track, imu, ranges, rule)
    shifts, rms, best = time_shift_guard(track, imu, ranges, rule)
    out["guard"] = (shifts, rms, best)
    T0 = MOTION_WINDOWS[0]
    b0 = out["offset"].get(T0)
    if b0 is not None:  # how far the reading itself moves with the IMU's samples shifted to both ends of the guard
        ends = [motion_table(track, imu, ranges, rule, (T0,), b0, sh * 1e-3)["rows"] for sh in (-rule.motion_guard_ms, rule.motion_guard_ms)]
        out["shift_effect"] = max(max(abs(x["rise"] - y["rise"]), abs(x["across"] - y["across"])) for x, y in zip(*ends))
    log("the motion against the accelerometer (tilt the accelerometer asks for; positive rise: the map rises along "
        f"{out['axis'][0]:+.2f} {out['axis'][1]:+.2f}; a constant accelerometer offset removed):")
    for T in out["offset"]:
        rows = [r for r in out["rows"] if r["window"] == T]
        b = out["offset"][T]
        rise, across = np.array([r["rise"] for r in rows]), np.array([r["across"] for r in rows])
        log(f"  windows of +-{T:g} s: offset {b[0]:+.3f} {b[1]:+.3f} {b[2]:+.3f} m/s2; per {rule.motion_bin_s:g} s stretch (n {len(rows)}): "
            f"rise median {np.median(rise):+.2f}, largest {rise[np.argmax(np.abs(rise))]:+.2f} deg; across median {np.median(across):+.2f}, "
            f"largest {across[np.argmax(np.abs(across))]:+.2f} deg; scatter of one window "
            + (f"{np.nanmedian(sc):.2f} deg" if np.isfinite(sc := np.array([r['scatter'] for r in rows])).any() else "NOT MEASURED"))
        top, over = largest_stretches(out["rows"], T, rule)
        log(f"    beyond {rule.motion_limit_deg:g} deg: {over} of {len(rows)} stretches; largest (rise / across): "
            + ", ".join(f"{t0:.0f}-{t0 + rule.motion_bin_s:.0f} s {ri:+.2f} / {ac:+.2f}" for t0, ri, ac in top))
    if table and out["rows"]:
        Ts = list(out["offset"])
        log("       t [s]   " + "  ".join(f"rise +-{T:g}s" for T in Ts) + "   " + "  ".join(f"across +-{T:g}s" for T in Ts) + "   [deg]")
        for t0 in sorted({r["t0"] for r in out["rows"]}):
            by = {r["window"]: r for r in out["rows"] if r["t0"] == t0}
            log(f"    {t0:7.1f}   " + "  ".join(f"{by[T]['rise']:+9.2f}" if T in by else "        -" for T in Ts) + "   "
                + "  ".join(f"{by[T]['across']:+11.2f}" if T in by else "          -" for T in Ts))
    log(f"  time-shift guard (windows of +-{rule.motion_guard_s:g} s): horizontal mismatch " + ", ".join(f"{sh:+.0f} ms {r:.3f}" for sh, r in zip(shifts, rms))
        + (f" m/s2; least at {best:+.1f} ms" if best is not None else " m/s2; NOT MEASURED (the curve does not turn inside the shifts)")
        + (f"; the reading of a stretch (windows of +-{T0:g} s) differs by up to {out['shift_effect']:.2f} deg between -{rule.motion_guard_ms:g} and +{rule.motion_guard_ms:g} ms"
           if "shift_effect" in out else ""))
    return out


def write_motion(path, out):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["window_s", "t0_s", "n", "rise_deg", "across_deg", "rise_raw_deg", "across_raw_deg", "vertical_mps2", "scatter_deg"])
        for r in out["rows"]:
            w.writerow([r["window"], f"{r['t0']:.1f}", r["n"]] + [f"{r[c]:.4f}" for c in ("rise", "across", "rise_raw", "across_raw", "vertical", "scatter")])


def rotation_against_gyro(track, imu, ranges, rule=Rule()):
    """Over spans of gyro_span_s inside the ranges: the angle between the trajectory's rotation and the integrated gyro
    (gyro sample k covers the interval that ends at node k), as measured and after a constant rate is removed.
    -> dict(n, raw (median, p90, max) [deg], rate (the constant) [deg/s], left (median, p90, max) [deg])"""
    k = imu_index(track, imu)
    R = track.pose[:, :3, :3]
    step = rot_exp(imu["gyro"][k[1:]] * np.diff(track.t)[:, None])  # node j-1 -> j
    out = []
    for a, b in ranges:
        t0 = a
        while t0 + rule.gyro_span_s <= b:
            i, j = np.searchsorted(track.t, [t0, t0 + rule.gyro_span_s])
            if j > i and j < len(track.t):
                G = np.eye(3)
                for s in range(i, j):
                    G = G @ step[s]
                out.append(np.r_[rot_log((G.T @ (R[i].T @ R[j]))[None])[0], track.t[j] - track.t[i]])
            t0 += rule.gyro_span_s
    e = np.array(out)
    if len(e) == 0:
        return dict(n=0)
    ang = np.degrees(np.linalg.norm(e[:, :3], axis=1))
    rate = np.sum(e[:, :3], axis=0) / np.sum(e[:, 3])
    left = np.degrees(np.linalg.norm(e[:, :3] - rate * e[:, 3:4], axis=1))
    q = lambda x: (float(np.median(x)), float(np.percentile(x, 90)), float(np.max(x)))
    return dict(n=len(e), raw=q(ang), rate=np.degrees(rate), left=q(left))


def held_mask(P, holds, rule=Rule()):
    mid = (P["block"] + 0.5) * rule.knot_s
    return np.any([(mid >= a) & (mid < b) for a, b in holds], axis=0) if holds else np.zeros(len(mid), bool)


def fmt(v, unit=100.0, width=7):
    return f"{'NOT MEAS':>{width}s}" if not np.isfinite(v) else f"{v * unit:+{width}.1f}"


def size(v, unit=100.0):
    return "NOT MEAS" if not np.isfinite(v) else f"{v * unit:.1f}"


def print_report(title, rows, vectors, rule, log=print):
    log(title)
    log("  seen at, path   separation     axis        n   signed [cm]  size [cm]  p90 [cm]")
    for r in rows:
        if r["place"] != "all" and r["sep"] == 0:
            continue  # per place only the other visit; the pooled lines show the same pass
        log(f"  {r['place']:>12s}   {SEPARATIONS[r['sep']]:13s}  {AXES[r['axis']]:9s} {r['n']:6d}   {fmt(r['signed'], width=9)}  {fmt(r['size'], width=9)} {fmt(r['p90'], width=9)}")
    log("  displacement of the later (or held) view, one vector per step [cm]: vertical, along the travel, sideways (sigma)")
    for v in vectors:
        if v["place"] != "all" and v["sep"] == 0:
            continue
        log(f"  {v['place']:>12s}   {SEPARATIONS[v['sep']]:13s} n {v['n']:6d}: "
            + "  ".join(f"{AXES[i]} {fmt(v['comp'][i])} ({size(v['sigma'][i])})" for i in range(3)))


BETWEEN_AXES = (1, 2, 0)   # the order the check between two ranges reports: along the travel, sideways, vertical


def between_ranges(P, track, ranges, rule=Rule()):
    """Design D6 (change passage-fit-portions): only pairs with one view in each of the two ranges (a pair within one
    range, however far apart in time, does not count); the one displacement of the later range against the earlier along
    the travel (the earlier views' mean), sideways and vertical, each from the pairs facing it (class_displacement), with
    their number and its sigma with the earlier patch's voxel as the unit of evidence (the pairs of one voxel are not
    independent; a direction whose pairs come from fewer than min_voxels voxels: nan).
    -> dict(n (all such pairs), comp (3,) [m], sigma (3,), count (3,), voxels (3,)) in AXES order; a direction no surface
    faces: nan"""
    (a0, b0), (a1, b1) = sorted(tuple(r) for r in ranges)
    pr = find_pairs(P, rule, raw=True)
    side = lambda g: np.where((P["tm"][g] >= a0) & (P["tm"][g] < b0), 0, np.where((P["tm"][g] >= a1) & (P["tm"][g] < b1), 1, -1))
    keep = (side(pr["a"]) == 0) & (side(pr["b"]) == 1)   # a is the earlier view: in the earlier range, b in the later
    a, n, d = pr["a"][keep], pr["n"][keep], pr["d"][keep]
    out = dict(n=int(keep.sum()), comp=np.full(3, np.nan), sigma=np.full(3, np.nan), count=np.zeros(3, int), voxels=np.zeros(3, int))
    if len(a) < 3:
        return out
    travel, _ = travel_of(track, P["tm"][a])
    tr = travel.mean(axis=0)
    tr = tr / max(np.linalg.norm(tr), 1e-9)
    axes = np.array([[0.0, 0.0, 1.0], tr, np.cross([0.0, 0.0, 1.0], tr)])
    facing = np.abs(n @ axes.T) >= np.cos(np.radians(rule.class_deg))
    out["count"] = facing.sum(axis=0).astype(int)
    out["voxels"] = np.array([len(np.unique(P["iv"][a[facing[:, k]]], axis=0)) for k in range(3)])
    out["comp"], out["sigma"] = class_displacement(n, d, axes, P["iv"][a], rule)
    return out


def check(track, node, xyz, t, rule=Rule(), holds=(), imu=None, ranges=(), log=print, between=False):
    X, S = place(track.pose, node, xyz)
    P = form_patches(X, S, t, rule)
    log(f"{len(t)} points, {len(P['cnt'])} groups (voxel {rule.voxel_m} m, block {rule.knot_s} s), {int(P['ok'].sum())} patches "
        f"({P['cnt'][P['ok']].sum() / len(t) * 100:.0f} % of the points); agreement between views, not accuracy")
    out = dict(P=P)
    if between:
        bt = between_ranges(P, track, ranges, rule)
        out["between"] = bt
        log(f"the later range against the earlier, only pairs with one view in each ({bt['n']} pairs), displacement [cm] (sigma, "
            "pairs facing): " + ", ".join(f"{AXES[ax]} {fmt(bt['comp'][ax])} ({size(bt['sigma'][ax])}, {bt['count'][ax]})"
                                          for ax in BETWEEN_AXES))
    pairs = find_pairs(P, rule)
    out["rows"], out["vectors"] = agreement(P, pairs, track, rule)
    print_report("the later view against the earlier (distance along the normal, signed along +axis: up, the travel, left of it)",
                 out["rows"], out["vectors"], rule, log)
    th, single = thickness(P, track, rule)
    out["thickness"] = th
    log(f"thickness of voxels seen in two visits (scatter along the normal of all points; a single patch: {single * 100:.1f} cm): "
        + "; ".join(f"{AXES[r['axis']]} n {r['n']} median {size(r['median'])} p90 {size(r['p90'])} cm" for r in th))
    if holds:
        held = held_mask(P, holds, rule)
        hp = find_pairs(P, rule, held=held)
        out["held_rows"], out["held_vectors"] = agreement(P, hp, track, rule)
        log(f"withheld {', '.join(f'{a:g}-{b:g} s' for a, b in holds)}: {int((held & P['ok']).sum())} patches, {len(np.unique(hp['a']))} with a counterpart")
        print_report("the withheld views against all others", out["held_rows"], out["held_vectors"], rule, log)
        for s in (0, 1):
            m = hp["sep"] == s
            if m.sum() >= rule.min_pairs:
                log(f"  withheld, {SEPARATIONS[s]}, all directions: n {int(m.sum())}, median size {np.median(np.abs(hp['d'][m])) * 100:.1f} cm, "
                    f"p90 {np.percentile(np.abs(hp['d'][m]), 90) * 100:.1f} cm")
            else:
                log(f"  withheld, {SEPARATIONS[s]}, all directions: n {int(m.sum())}: NOT MEASURED")
    if imu is not None:
        g = rotation_against_gyro(track, imu, ranges, rule)
        out["gyro"] = g
        if g["n"]:
            log(f"rotations against the integrated gyro over {rule.gyro_span_s} s spans (n {g['n']}): median {g['raw'][0]:.2f}, p90 {g['raw'][1]:.2f}, "
                f"max {g['raw'][2]:.2f} deg; a constant rate of {g['rate'][0]:+.3f} {g['rate'][1]:+.3f} {g['rate'][2]:+.3f} deg/s removed: "
                f"median {g['left'][0]:.2f}, p90 {g['left'][1]:.2f}, max {g['left'][2]:.2f} deg")
        out["motion"] = print_motion(track, imu, ranges, rule, log, table=False)
    return out


def write_rows(path, out):
    """revisit_check.csv; with the check between two ranges (design D6) the columns sigma_m and voxels and one row per
    direction (subject between: the later range's displacement against the earlier, its sigma, the pairs facing it and
    the distinct voxels they come from; voxels nan where a between result carries none)."""
    bt = out.get("between")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["subject", "place", "separation", "axis", "n", "signed_m", "size_m", "p90_m"] + (["sigma_m", "voxels"] if bt is not None else []))
        for subject, key in (("later", "rows"), ("withheld", "held_rows")):
            for r in out.get(key, []):
                w.writerow([subject, r["place"], SEPARATIONS[r["sep"]], AXES[r["axis"]], r["n"]] + [f"{r[k]:.4f}" for k in ("signed", "size", "p90")]
                           + (["", "nan"] if bt is not None else []))
        if bt is not None:
            # the witness's displacement and sigma with every digit (%.17g: read back as the same floats): the chain judges
            # them (change passage-fit-three-flaws, design D4); the other rows are a report, 4 decimals
            voxels = bt.get("voxels")
            for ax in BETWEEN_AXES:
                w.writerow(["between", "all", "between ranges", AXES[ax], int(bt["count"][ax]), f"{bt['comp'][ax]:.17g}", "", "",
                            f"{bt['sigma'][ax]:.17g}", int(voxels[ax]) if voxels is not None else "nan"])


# ---- the coarse tie along the travel (design D10) ----------------------------------------------------------------------
def window_axis(P, track, t0, rule=Rule()):
    """The axis along which a window is slid: the main horizontal direction of what the window sees (the passage's,
    also while the sensor turns about on the spot), signed like the travel."""
    m = P["ok"] & (P["tm"] >= t0) & (P["tm"] < t0 + rule.tie_window_s)
    travel, _ = travel_of(track, [t0 + 0.5 * rule.tie_window_s])
    travel = travel[0]
    if m.sum() < 30:
        return travel
    q = P["c"][m][:, :2] - P["c"][m][:, :2].mean(axis=0)
    vals, vecs = np.linalg.eigh(q.T @ q)
    if vals[1] < 2.0 * vals[0]:
        return travel
    ax = np.array([vecs[0, 1], vecs[1, 1], 0.0])
    return ax * (1.0 if ax @ travel >= 0 else -1.0)


def earlier_views(P, track, t0, axis, rule=Rule(), turnaround=True):
    """Per patch: seen by another visit of the window's place: at least tie_gap_s before the window, while travelling
    the other way along the window's axis (an out-and-back; a loop that comes back the same way is not covered)."""
    tm = P["tm"]
    if not turnaround:
        return tm <= t0 - rule.visit_gap_s
    travel, _ = travel_of(track, tm)
    # travelling the other way: at a stop the sensor turns and looks back at ground passed long before on the same pass,
    # which time alone would count as another visit (a false tie of 2 m at a stop came from that)
    return (tm <= t0 - rule.tie_gap_s) & (travel @ axis < -0.5)


def grid_of(lo_pt, hi_pt, voxel, pad=60):
    lo = np.floor(lo_pt / voxel).astype(np.int64) - pad
    dims = np.floor(hi_pt / voxel).astype(np.int64) + pad - lo + 1
    return lo, dims


def keys_in(X, lo, dims, voxel):
    iv = np.floor(X / voxel).astype(np.int64) - lo
    ok = np.all((iv >= 0) & (iv < dims), axis=1)
    return np.where(ok, (iv[:, 0] * dims[1] + iv[:, 1]) * dims[2] + iv[:, 2], -1)


def seen_through(S, X, lo, dims, voxel, rule=Rule()):
    """Keys of the voxels that at least through_min_rays rays cross on their way to an end at least through_margin_m
    further on, and in which and next to which the views have no point (a ray skimming its own floor is not free)."""
    if len(X) == 0:
        return np.zeros(0, np.int64)
    rng = np.linalg.norm(X - S, axis=1)
    u = (S - X) / np.maximum(rng, 1e-9)[:, None]
    step = 0.5 * voxel
    n = np.clip(np.floor((np.minimum(rng, rule.through_back_m) - rule.through_margin_m) / step).astype(int), 0, None)
    size = int(np.prod(dims))
    out = []
    for i0 in range(0, len(X), 100000):
        nn = n[i0:i0 + 100000]
        ray = np.repeat(np.arange(i0, i0 + len(nn)), nn)
        k = np.arange(int(nn.sum())) - np.repeat(np.cumsum(nn) - nn, nn)
        key = keys_in(X[ray] + (rule.through_margin_m + k * step)[:, None] * u[ray], lo, dims, voxel)
        good = key >= 0
        out.append(np.unique(ray[good].astype(np.int64) * size + key[good]) % size)  # a ray counts once per voxel
    key, cnt = np.unique(np.concatenate(out), return_counts=True)
    occ = np.unique(keys_in(X, lo, dims, voxel))
    occ = occ[occ >= 0]
    nz, nyz = int(dims[2]), int(dims[1] * dims[2])
    near = np.unique(np.concatenate([occ + d for d in (0, 1, -1, nz, -nz, nyz, -nyz)]))
    free = key[cnt >= rule.through_min_rays]
    return free[~np.isin(free, near)]


def conflict_curve(P, pts, track, t0, slides, axis, rule=Rule()):
    """Contradictions of each slide of the window [t0, t0 + tie_window_s) along `axis`: the window's patches in space
    the earlier views saw through, and the earlier views' patches in space the window saw through. `pts`: the points
    (X, S, t) the patches came from. -> counts per slide, or None if the window has too few patches."""
    X, S, t = pts
    voxel = P["voxel"]
    ok = P["ok"]
    w = ok & (P["tm"] >= t0) & (P["tm"] < t0 + rule.tie_window_s)
    if w.sum() < rule.tie_min_patches:
        return None
    reach = rule.tie_reach_m + 1.0
    lo_pt = P["c"][w].min(axis=0) - reach
    hi_pt = P["c"][w].max(axis=0) + reach
    e = ok & earlier_views(P, track, t0, axis, rule) & np.all((P["c"] >= lo_pt) & (P["c"] <= hi_pt), axis=1)
    if e.sum() < rule.tie_min_patches:
        return None
    pw = (t >= t0) & (t < t0 + rule.tie_window_s)
    inbox = np.all((X >= lo_pt) & (X <= hi_pt), axis=1)
    tr, _ = travel_of(track, t[::rule.through_stride])
    early_t = np.zeros(len(t), bool)
    early_t[::rule.through_stride] = (t[::rule.through_stride] <= t0 - rule.tie_gap_s) & (tr @ axis < -0.5)
    sel_w = np.zeros(len(t), bool)
    sel_w[::rule.through_stride] = True
    lo, dims = grid_of(lo_pt, hi_pt, voxel, pad=4)
    free_w = seen_through(S[pw & sel_w & inbox], X[pw & sel_w & inbox], lo, dims, voxel, rule)
    free_e = seen_through(S[early_t & inbox], X[early_t & inbox], lo, dims, voxel, rule)
    cw, ce = P["c"][w], P["c"][e]
    out = np.zeros(len(slides), dtype=np.int64)
    for i, sl in enumerate(slides):
        out[i] = np.isin(keys_in(cw + sl * axis, lo, dims, voxel), free_e).sum() + np.isin(keys_in(ce - sl * axis, lo, dims, voxel), free_w).sum()
    return out


def bound_of(slides, conflicts, rule=Rule()):
    """The slides a conflict curve leaves possible, and whether they bound the place: (lo, hi, bounds)."""
    least = int(conflicts.min())
    rise = float(np.median(conflicts)) - least
    allow = least + max(rule.tie_conflict_min, rule.tie_conflict_share * least, rule.tie_conflict_rise_share * rise)
    possible = slides[conflicts <= allow]
    rises = rise >= rule.tie_conflict_rise
    lo, hi = float(possible.min()), float(possible.max())
    inside = lo > slides[0] + 2.5 * rule.tie_slide_m and hi < slides[-1] - 2.5 * rule.tie_slide_m
    return lo, hi, bool(inside and rises and hi - lo <= rule.tie_bound_m and np.all(np.diff(np.flatnonzero(conflicts <= allow)) == 1))


def slide_scores(P, track, t0, rule=Rule()):
    """For the window [t0, t0 + tie_window_s): its vertical-facing patches slid along its axis (window_axis) and
    matched to the patches of earlier views (earlier_views). -> (slides, purity per slide, the travel direction) or None
    if the window or the earlier views have too few patches. Purity: the share of the window's patches that have a
    counterpart and agree with their 0.2 s block's most common offset along gravity."""
    from scipy.spatial import cKDTree
    ok = P["ok"]
    c, n, tm, blk = P["c"][ok], P["n"][ok], P["tm"][ok], P["block"][ok]
    vertical = np.abs(n[:, 2]) >= np.cos(np.radians(rule.class_deg))
    w = vertical & (tm >= t0) & (tm < t0 + rule.tie_window_s)
    if rule.tie_axis_from_points:
        travel = window_axis(P, track, t0, rule)
    else:
        travel = travel_of(track, [t0 + 0.5 * rule.tie_window_s])[0][0]
    early = vertical & earlier_views(P, track, t0, travel, rule, rule.tie_turnaround)[ok]
    if early.sum() < rule.tie_min_patches or w.sum() < rule.tie_min_patches:
        return None
    ce, ne = c[early], n[early]
    tree = cKDTree(ce)
    cw, nw, bw = c[w], n[w], blk[w]
    voxel = P["voxel"]
    K = np.arange(-int(np.ceil(rule.tie_height_m / voxel)), int(np.ceil(rule.tie_height_m / voxel)) + 1) * voxel
    slides = np.arange(-rule.tie_reach_m, rule.tie_reach_m + 1e-9, rule.tie_slide_m)
    edges = np.arange(-rule.tie_height_m - 0.01, rule.tie_height_m + 0.02, 0.02)
    blocks = np.unique(bw)
    bi = np.searchsorted(blocks, bw)
    purity = np.zeros(len(slides))
    cos_min = np.cos(np.radians(rule.normal_deg))
    for i, sl in enumerate(slides):
        cs = cw + sl * travel
        probe = (cs[:, None, :] + K[None, :, None] * nw[:, None, :]).reshape(-1, 3)
        dist, j = tree.query(probe, distance_upper_bound=rule.tangent_share * voxel)
        hit = np.isfinite(dist).reshape(len(cw), len(K))
        jj = np.where(hit, j.reshape(len(cw), len(K)), 0)
        good = hit & (np.einsum("mkj,mj->mk", ne[jj], nw) >= cos_min)
        dd = np.where(good, np.einsum("mkj,mj->mk", ce[jj] - cs[:, None, :], nw), np.inf)
        # the offset along gravity (a floor's normal points up, a ceiling's down: one sign for both)
        d = dd[np.arange(len(cw)), np.argmin(np.abs(dd), axis=1)] * np.sign(nw[:, 2])
        got = np.isfinite(d)
        if got.sum() < rule.tie_min_patches:
            continue
        # per block: the most common offset (2 cm bins, three in a row), and how many lie within tie_agree_m of it
        hist = np.zeros((len(blocks), len(edges) - 1))
        np.add.at(hist, (bi[got], np.clip(np.searchsorted(edges, d[got]) - 1, 0, len(edges) - 2)), 1.0)
        smooth = hist[:, :-2] + hist[:, 1:-1] + hist[:, 2:]
        centre = edges[np.argmax(smooth, axis=1) + 1] + 0.01
        # of all the window's patches, not only of those with a counterpart: a slide to where the earlier visit saw
        # little leaves a few featureless patches that agree among themselves
        purity[i] = np.sum(np.abs(d[got] - centre[bi[got]]) <= rule.tie_agree_m) / len(cw)
    return slides, purity, travel


def along_ties(P, track, ranges, rule=Rule(), log=print, pts=None):
    """Ties along the travel from the shape of the ground (see design D10): tie_run windows or more in a row whose best
    slides agree within tie_run_spread_m, at least one of them clear (a purity of tie_min_purity and a lead of
    tie_margin over the best slide tie_apart_m or more away). One window alone is not believed, however clear; windows
    over flat ground have no clear one among them. A best slide at the end of the search is no vote.
    -> [dict(t, slide, direction, windows)]: at time t the trajectory is to be moved by slide * direction."""
    votes = []
    for a, b in ranges:
        for t0 in np.arange(a, b - rule.tie_window_s + 1e-9, rule.tie_step_s):
            r = slide_scores(P, track, t0, rule)
            if r is None:
                continue
            slides, purity, travel = r
            k = int(np.argmax(purity))
            away = np.abs(slides - slides[k]) >= rule.tie_apart_m
            lead = purity[k] - float(purity[away].max())
            inside = abs(slides[k]) <= rule.tie_reach_m - 2 * rule.tie_slide_m and purity[k] > 0
            clear = inside and purity[k] >= rule.tie_min_purity and lead >= rule.tie_margin
            text = f"    tie window {t0:6.1f}-{t0 + rule.tie_window_s:6.1f} s: purity best {slides[k]:+5.1f} m ({purity[k]:.2f}, lead {lead:+.2f})"
            vote = (float(slides[k]), clear) if inside else None
            curve = conflict_curve(P, pts, track, t0, slides, travel, rule) if pts is not None else None
            if curve is not None:
                lo, hi, bounds = bound_of(slides, curve, rule)
                text += f"; free space: least {int(curve.min())} (at 0: {int(curve[np.argmin(np.abs(slides))])}), possible {lo:+.1f} to {hi:+.1f} m"
                if bounds:
                    vote = (0.5 * (lo + hi), True)
                    text += " (bounds)"
                elif vote is not None and not (lo - 1e-9 <= vote[0] <= hi + 1e-9):
                    vote = None
                    text += " (excludes the purity best)"
            log(text + ("" if vote is None else f"  <- {'clear ' if vote[1] else ''}vote {vote[0]:+.2f}"))
            if vote is not None:
                votes.append((t0, vote[0], travel, vote[1]))
    ties, run = [], []

    def close(run):
        if len(run) >= rule.tie_run and any(v[3] for v in run):
            sl = np.array([v[1] for v in run])
            ties.append(dict(t=float(np.mean([v[0] for v in run])) + 0.5 * rule.tie_window_s, slide=float(np.median(sl)),
                             direction=np.mean([v[2] for v in run], axis=0), windows=len(run)))

    for v in votes:
        if run and (v[0] - run[-1][0] > rule.tie_step_s + 1e-6 or abs(v[1] - np.median([x[1] for x in run])) > rule.tie_run_spread_m
                    or float(v[2] @ run[-1][2]) < 0.9):
            close(run)
            run = []
        run.append(v)
    close(run)
    for tie in ties:
        log(f"  tie at {tie['t']:.1f} s: slide {tie['slide']:+.2f} m along the travel ({tie['windows']} windows in a row)")
    if not ties:
        log(f"  no tie along the travel (no {rule.tie_run} windows in a row agree on a slide with a clear one among them)")
    return ties


def apply_ties(track, ties, anchors, ranges):
    """The trajectory with the ties' slides: at each tie its slide along its direction, zero at the anchors' times
    (station views), linear in time between, constant before the first and after the last, inside each range.
    -> (poses, the shift applied per node (N, 3))"""
    pose = track.pose.copy()
    shift = np.zeros((len(track.t), 3))
    for a, b in ranges:
        pts = sorted([(tie["t"], tie["slide"] * tie["direction"]) for tie in ties if a <= tie["t"] < b]
                     + [(float(x), np.zeros(3)) for x in anchors if a <= x < b], key=lambda q: q[0])
        if not any(np.any(v != 0.0) for _, v in pts):
            continue
        tt = np.array([q[0] for q in pts])
        vv = np.array([q[1] for q in pts])
        m = (track.t >= a) & (track.t < b)
        for i in range(3):
            shift[m, i] = np.interp(track.t[m], tt, vv[:, i])
    pose[:, :3, 3] += shift
    return pose, shift


# ---- the joint fit ---------------------------------------------------------------------------------------------------------
class FitStopped(Exception):
    """The fit has too little evidence to go on; nothing is written."""


@dataclass
class Inertial:
    gyro: np.ndarray            # (N, 3) rad/s per node: the sample of the interval that ends at the node
    acc: np.ndarray             # (N, 3) per node: the sample of the interval that starts at the node, any unit (its
    #                             size at rest is taken as g)
    still: list                 # [(t0, t1)] where the walker stands (the gauge's candidates)
    bias: np.ndarray = None     # start value of the gyro bias [rad/s] where no rest is read
    rests: list = field(default_factory=list)  # [(t [s], the mean gyro there [rad/s] (3,), length [s])] where the sensor rests
    force: bool = True          # the accelerometer term (False: the time stamps failed the guard)
    unit: float = None          # m/s2 per unit of acc (None: g over its size at rest)
    gyro_scale: np.ndarray = None  # (3,) the scale the gyro was multiplied by as read (load_imu; None: not scaled)


class BiasKnots:
    """The gyro bias on knots evenly spaced at most `step` apart over [t0, t1], linear between, constant beyond."""

    def __init__(self, t0, t1, step):
        n = max(int(np.ceil((t1 - t0) / step - 1e-9)), 1)
        self.time = t0 + np.arange(n + 1) * (max(t1 - t0, 1e-6) / n)
        self.B = len(self.time)

    def weights(self, t):
        x = np.clip((np.asarray(t, float) - self.time[0]) / (self.time[-1] - self.time[0]) * (self.B - 1), 0.0, self.B - 1)
        m0 = np.minimum(np.floor(x).astype(np.int64), self.B - 2)
        return m0, m0 + 1, x - m0

    def at(self, values, t):
        m0, m1, g = self.weights(t)
        return (1.0 - g)[:, None] * values[m0] + g[:, None] * values[m1]


class _Bk(BiasKnots):
    """Bias knots at given times (a fit's result)."""

    def __init__(self, time):
        self.time, self.B = np.asarray(time, float), len(time)


@dataclass
class Along:
    direction: np.ndarray       # (3,) horizontal unit vector: the stations measure the place along it
    t: np.ndarray               # (m,) times of station views
    sigma: np.ndarray           # (m,) their sigma [m]
    all_t: np.ndarray = None    # (n,) times of every placement view, the ones above station_sigma_max_m too
    all_sigma: np.ndarray = None  # (n,) their sigma [m] (the start's uncertainty along, design: stay_from_stations)
    view_direction: np.ndarray = None  # (m, 3) with --stretch: each station view's direction (its stretch's); None: `direction`
    stretches: tuple = ()       # with --stretch (change passage-fit-portions, design D2): dict(number, t0, t1, direction (3,),
    #                             turn_deg (the turn of the start against the stations' trajectory there)); the direction per
    #                             knot is that of the stretch it lies in, else of the one nearest in time


def knot_directions(times, along):
    """The direction along the passage at each time (design D2): `along.direction` everywhere without stretches; with
    them the direction of the stretch the time lies in, else of the stretch nearest in time. -> (n, 3), None without along"""
    if along is None:
        return None
    times = np.asarray(times, float)
    if not along.stretches:
        return np.tile(along.direction, (len(times), 1))
    t0 = np.array([s_["t0"] for s_ in along.stretches])
    t1 = np.array([s_["t1"] for s_ in along.stretches])
    gap = np.maximum(t0[None, :] - times[:, None], times[:, None] - t1[None, :])   # <= 0 inside
    which = np.argmin(np.maximum(gap, 0.0), axis=1)
    return np.array([along.stretches[k]["direction"] for k in which], float).reshape(len(times), 3)


def direction_groups(dirs, index):
    """The entries of `index` (knot numbers) grouped by the direction at them. -> [(direction (3,), the entries)], one
    group (all entries, in order) where every knot has the same direction."""
    if len(index) == 0:
        return []
    uniq, inv = np.unique(dirs[index], axis=0, return_inverse=True)
    inv = np.asarray(inv).ravel()
    return [(uniq[g], index[inv == g]) for g in range(len(uniq))]


def along_with_views(along, t_more, sigma_more):
    """The stations with more views (the coarse ties) at their own knots' direction. As before this change, the
    placement views of the start's prior (all_t, all_sigma) are not carried (an open question of the hand-back)."""
    vd = None if along.view_direction is None else np.r_[along.view_direction, knot_directions(t_more, along)].reshape(-1, 3)
    return Along(direction=along.direction, t=np.r_[along.t, t_more], sigma=np.r_[along.sigma, sigma_more], view_direction=vd,
                 stretches=along.stretches)


class Knots:
    """Knots every knot_s on the global time grid over the ranges; consecutive ids form a chain."""

    def __init__(self, ranges, ks):
        ids = sorted(set().union(*[range(int(np.floor(a / ks)), int(np.floor((b - 1e-9) / ks)) + 2) for a, b in ranges]))
        self.ks = ks
        self.ids = np.array(ids, dtype=np.int64)
        self.time = self.ids * ks
        self.K = len(ids)
        self.lut = np.full(self.ids[-1] + 2, -1, dtype=np.int64)
        self.lut[self.ids] = np.arange(self.K)
        self.next = np.r_[np.diff(self.ids) == 1, False]   # knot q and q + 1 are neighbours in a chain
        self.chain = np.r_[0, np.cumsum(np.diff(self.ids) != 1)]

    def weights(self, t):
        """-> (q0, q1, f): the two knots around each time and the share of the second; q0 = -1 outside the knots."""
        u = np.asarray(t, float) / self.ks
        j = np.floor(u).astype(np.int64)
        inside = (j >= 0) & (j + 1 < len(self.lut))
        q0 = np.where(inside, self.lut[np.clip(j, 0, len(self.lut) - 1)], -1)
        q1 = np.where(inside, self.lut[np.clip(j + 1, 0, len(self.lut) - 1)], -1)
        ok = (q0 >= 0) & (q1 >= 0)
        return np.where(ok, q0, -1), np.where(ok, q1, -1), u - j


def corrected_nodes(track, knots, ranges):
    """The nodes the correction reaches: inside the ranges and between two knots. -> (idx, q0, q1, f)"""
    inside = np.any([(track.t >= a) & (track.t < b) for a, b in ranges], axis=0)
    idx = np.flatnonzero(inside)
    q0, q1, f = knots.weights(track.t[idx])
    ok = q0 >= 0
    return idx[ok], q0[ok], q1[ok], f[ok]


def corrected(track, knots, theta, u, ranges):
    """The start trajectory with the correction: per node inside the ranges, R' = Exp(theta(t)) R, p' = p + u(t)."""
    pose = track.pose.copy()
    idx, q0, q1, f = corrected_nodes(track, knots, ranges)
    f = f[:, None]
    th = (1 - f) * theta[q0] + f * theta[q1]
    pose[idx, :3, :3] = rot_exp(th) @ track.pose[idx, :3, :3]
    pose[idx, :3, 3] += (1 - f) * u[q0] + f * u[q1]
    return pose


def carry_outside(track, pose, knots, ranges):
    """Design D25: the nodes the correction does not reach carried rigidly with the nearest node it reaches (its
    correction as one rigid motion), so no node interval at an end of a range carries the whole correction."""
    pose = pose.copy()
    idx = corrected_nodes(track, knots, ranges)[0]
    if len(idx) == 0:
        return pose
    rest = np.setdiff1d(np.arange(len(track.t)), idx)
    j = np.clip(np.searchsorted(track.t[idx], track.t[rest]), 1, len(idx) - 1) if len(idx) > 1 else np.zeros(len(rest), int)
    if len(idx) > 1:
        j = np.where(np.abs(track.t[idx[j - 1]] - track.t[rest]) <= np.abs(track.t[idx[j]] - track.t[rest]), j - 1, j)
    e = idx[j]
    dR = pose[e, :3, :3] @ np.transpose(track.pose[e, :3, :3], (0, 2, 1))
    pose[rest, :3, :3] = dR @ track.pose[rest, :3, :3]
    pose[rest, :3, 3] = pose[e, :3, 3] + np.einsum("nij,nj->ni", dR, track.pose[rest, :3, 3] - track.pose[e, :3, 3])
    return pose


def carry_with_handle(t, start, fitted, idx, handle_s, rule=Rule(), log=print):
    """Design D3 (change passage-fit-portions): the walk before and after the fitted nodes `idx` (one range, contiguous)
    moved by one rigid motion per side, that of the handle: the fitted nodes of the first / last handle_s (at most half
    the fitted span). Its rotation is the mean of the correction's rotation vectors over the handle, its shift the least
    squares one that goes with it (the mean of fitted position - rotation @ start position). Over the handle the
    correction goes linearly in time from the fit's own (the handle's inner end) to that motion (the end node), so the
    pose of the first node beyond relative to the end node is the start's own.
    -> (poses (N, 4, 4), [one dict per side that has nodes beyond: what revisit_pieces.csv holds])"""
    pose = fitted.copy()
    if len(idx) == 0:
        return pose, []
    th = rot_log(fitted[idx, :3, :3] @ np.transpose(start[idx, :3, :3], (0, 2, 1)))   # the correction per fitted node
    uu = fitted[idx, :3, 3] - start[idx, :3, 3]
    h = min(float(handle_s), 0.5 * float(t[idx[-1]] - t[idx[0]]))
    pieces = []
    for side in ("before", "after"):
        if side == "before":
            beyond, end = np.arange(0, idx[0]), 0
            w = 1.0 - (t[idx] - t[idx[0]]) / h if h > 0 else np.where(np.arange(len(idx)) == 0, 1.0, -1.0)
        else:
            beyond, end = np.arange(idx[-1] + 1, len(t)), len(idx) - 1
            w = 1.0 - (t[idx[-1]] - t[idx]) / h if h > 0 else np.where(np.arange(len(idx)) == len(idx) - 1, 1.0, -1.0)
        if len(beyond) == 0:
            continue
        hm = w >= 0.0
        w = np.clip(w, 0.0, 1.0)
        m = th[hm].mean(axis=0)
        Rm = rot_exp(m[None])[0]
        s = (fitted[idx[hm], :3, 3] - start[idx[hm], :3, 3] @ Rm.T).mean(axis=0)
        # the blend over the handle (w = 0 at its inner end: the fit's own correction; 1 at the end node: the motion)
        k = idx[hm]
        wk = w[hm][:, None]
        tb = (1.0 - wk) * th[hm] + wk * m
        ub = (1.0 - wk) * uu[hm] + wk * (start[k, :3, 3] @ Rm.T + s - start[k, :3, 3])
        pose[k, :3, :3] = rot_exp(tb) @ start[k, :3, :3]
        pose[k, :3, 3] = start[k, :3, 3] + ub
        rigid = np.r_[beyond, k[w[hm] == 1.0]]
        pose[rigid, :3, :3] = Rm @ start[rigid, :3, :3]
        pose[rigid, :3, 3] = start[rigid, :3, 3] @ Rm.T + s
        # the report (design D3)
        e = idx[end]
        first = beyond[-1] if side == "before" else beyond[0]
        spread = float(np.sqrt(np.mean(np.sum((th[hm] - m) ** 2, axis=1))))
        far = float(np.linalg.norm(start[beyond, :3, 3] - start[e, :3, 3], axis=1).max())
        shift = pose[e, :3, 3] - start[e, :3, 3]
        a, b = (first, e) if side == "before" else (e, first)
        across = lambda P: np.linalg.inv(P[a]) @ P[b]
        D = np.linalg.inv(across(start)) @ across(pose)
        span = np.r_[k, first] if side == "after" else np.r_[first, k]
        span = np.sort(span)
        rate = lambda P: rot_log(np.transpose(P[span[:-1], :3, :3], (0, 2, 1)) @ P[span[1:], :3, :3]) / np.diff(t[span])[:, None]
        blend_rate = float(np.degrees(np.linalg.norm(rate(pose) - rate(start), axis=1).max())) if len(span) > 1 else 0.0
        piece = dict(side=side, t_end=float(t[e]), handle_t0=float(t[k].min()), handle_t1=float(t[k].max()), handle_nodes=int(len(k)),
                     nodes=int(len(beyond)), t_far=float(t[beyond[0]] if side == "before" else t[beyond[-1]]), shift=shift,
                     turn_deg=np.degrees(m), spread_deg=float(np.degrees(spread)), far_m=far, lever_m=spread * far,
                     blend_rate_deg_s=blend_rate, across=np.r_[D[:3, 3], np.degrees(rot_log(D[None, :3, :3])[0])])
        piece["warn_move"] = bool(np.linalg.norm(shift) > rule.piece_move_warn_m)
        piece["warn_turn"] = bool(piece["lever_m"] > rule.piece_turn_warn_m)
        log(f"  the walk {side} the range ({piece['nodes']} nodes to {piece['t_far']:.1f} s) moved with the handle "
            f"{piece['handle_t0']:.2f}-{piece['handle_t1']:.2f} s: shift {shift[0]:+.3f} {shift[1]:+.3f} {shift[2]:+.3f} m at {t[e]:.2f} s, turn "
            f"about the vertical {piece['turn_deg'][2]:+.3f} deg, tilt {piece['turn_deg'][0]:+.3f} {piece['turn_deg'][1]:+.3f} deg; the "
            f"rotation's spread over the handle {piece['spread_deg']:.3f} deg, its lever to the farthest node ({far:.1f} m) "
            f"{piece['lever_m'] * 100:.1f} cm; the blend's largest rate against the start {blend_rate:.3f} deg/s; the pose across the "
            "end against the start's " + " ".join(f"{v:+.2e}" for v in piece["across"]) + " (m, deg)")
        if piece["warn_move"]:
            log(f"  WARNING: the walk {side} the range is shifted by {np.linalg.norm(shift):.2f} m, beyond piece_move_warn_m "
                f"{rule.piece_move_warn_m:g} m (written)")
        if piece["warn_turn"]:
            log(f"  WARNING: the walk {side} the range is turned with a lever of {piece['lever_m'] * 100:.1f} cm (the handle's "
                f"rotation spread {piece['spread_deg']:.3f} deg over {far:.1f} m), beyond piece_turn_warn_m {rule.piece_turn_warn_m:g} m (written)")
        pieces.append(piece)
    return pose, pieces


def written_pose(track, fitted, knots, ranges, rule=Rule(), log=print):
    """The whole walk as written: the fitted nodes, and the nodes the correction does not reach carried with the nearest
    fitted node (end_handle_s = 0, design D25) or with the handle (design D3, one range). -> (poses, pieces)"""
    if rule.end_handle_s <= 0:
        return carry_outside(track, fitted, knots, ranges), []
    if len(ranges) != 1:
        raise SystemExit(f"end_handle_s > 0 needs one range, not {len(ranges)}")
    idx = corrected_nodes(track, knots, ranges)[0]
    return carry_with_handle(track.t, track.pose, fitted, idx, rule.end_handle_s, rule, log)


PIECE_COLUMNS = ["side", "t_end", "handle_t0", "handle_t1", "handle_nodes", "nodes", "t_far", "shift_x_m", "shift_y_m", "shift_z_m",
                 "turn_x_deg", "turn_y_deg", "turn_vertical_deg", "spread_deg", "farthest_m", "lever_m", "blend_rate_deg_s",
                 "across_x_m", "across_y_m", "across_z_m", "across_rx_deg", "across_ry_deg", "across_rz_deg", "warn_move", "warn_turn"]


def write_pieces(path, pieces):
    """revisit_pieces.csv: per carried piece its motion, the handle, the lever, the blend's rate and the pose across the
    end against the start's (design D3)."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(PIECE_COLUMNS)
        for p in pieces:
            w.writerow([p["side"], f"{p['t_end']:.3f}", f"{p['handle_t0']:.3f}", f"{p['handle_t1']:.3f}", p["handle_nodes"], p["nodes"],
                        f"{p['t_far']:.3f}"] + [f"{v:.6f}" for v in p["shift"]] + [f"{v:.6f}" for v in p["turn_deg"]]
                       + [f"{p['spread_deg']:.6f}", f"{p['far_m']:.3f}", f"{p['lever_m']:.6f}", f"{p['blend_rate_deg_s']:.6f}"]
                       + [f"{v:.3e}" for v in p["across"]] + [int(p["warn_move"]), int(p["warn_turn"])])


def end_steps(track, pose, knots, ranges):
    """At every end of the corrected nodes: the step of the written trajectory across it (turn [deg], move [m]) and the
    start's own step there. -> [dict(t, turn, turn_start, move, move_start)]"""
    idx = corrected_nodes(track, knots, ranges)[0]
    mark = np.zeros(len(track.t), bool)
    mark[idx] = True
    out = []
    for k in np.flatnonzero(mark[1:] != mark[:-1]):
        step = lambda P: (float(np.degrees(np.linalg.norm(rot_log((P[k, :3, :3].T @ P[k + 1, :3, :3])[None])[0]))),
                          float(np.linalg.norm(P[k + 1, :3, 3] - P[k, :3, 3])))
        (turn, move), (turn0, move0) = step(pose), step(track.pose)
        out.append(dict(t=float(0.5 * (track.t[k] + track.t[k + 1])), turn=turn, turn_start=turn0, move=move, move_start=move0))
    return out


class Rows:
    """Rows of the least-squares problem: sum of w (r + J delta)^2.

    The fit needs only the normal equations and the cost, so the rows are summed into them in chunks of `chunk` rows
    and dropped: keeping all of a level's ~9 million pair rows (with their int64 indices) until the end took 18-19 GB.
    The sums over chunks equal the sum over all rows up to the order of the floating-point additions. `matrix()` gives
    the rows themselves as long as none were summed away (small problems, the tests)."""

    CHUNK = 1_000_000

    def __init__(self, n, chunk=None, gradient_only=False):
        self.n, self.m = n, 0
        self.chunk = chunk or self.CHUNK
        self.gradient_only = gradient_only   # only -J^T w r and the cost are summed (the term table's pair classes)
        self.i, self.j, self.v, self.r, self.w, self.buffered = [], [], [], [], [], 0
        self.NN, self.g, self.c, self.flushed = None, np.zeros(n), 0.0, False

    def add(self, cols, vals, r, w):
        cols, vals = np.atleast_2d(cols), np.atleast_2d(vals)
        k = len(cols)
        if k == 0:
            return
        self.i.append(np.repeat(np.arange(self.buffered, self.buffered + k), cols.shape[1]))
        self.j.append(cols.ravel())
        self.v.append(vals.ravel())
        self.r.append(np.broadcast_to(np.asarray(r, float), (k,)).copy())
        self.w.append(np.broadcast_to(np.asarray(w, float), (k,)).copy())
        self.m += k
        self.buffered += k
        if self.buffered >= self.chunk:
            self._flush()

    def _buffer_matrix(self):
        import scipy.sparse as sp
        J = sp.csr_matrix((np.concatenate(self.v), (np.concatenate(self.i), np.concatenate(self.j))), shape=(self.buffered, self.n))
        return J, np.concatenate(self.r), np.concatenate(self.w)

    def _flush(self):
        if self.buffered == 0:
            return
        J, r, w = self._buffer_matrix()
        if self.gradient_only:
            self.g -= J.T @ (w * r)
        else:
            JW = J.T.multiply(w).tocsr()
            NN = (JW @ J).tocsr()
            self.NN = NN if self.NN is None else (self.NN + NN).tocsr()
            self.g -= JW @ r
        self.c += float(np.sum(w * r ** 2))
        self.i, self.j, self.v, self.r, self.w, self.buffered = [], [], [], [], [], 0
        self.flushed = True

    def cost(self):
        """sum of w r^2 at delta = 0"""
        self._flush()
        return self.c

    def matrix(self):
        """-> (J (sparse, m x n), r (m,), w (m,)); only while no rows were summed away"""
        import scipy.sparse as sp
        if self.flushed:
            raise RuntimeError("Rows.matrix: the rows were summed into the normal equations (more than `chunk` rows)")
        if self.m == 0:
            return sp.csr_matrix((0, self.n)), np.zeros(0), np.zeros(0)
        return self._buffer_matrix()

    def gradient(self):
        """-J^T w r at delta = 0"""
        self._flush()
        return self.g.copy()

    def normal(self, sparse=False):
        import scipy.sparse as sp
        if self.gradient_only:
            raise RuntimeError("Rows.normal: these rows sum the gradient only")
        self._flush()
        if self.NN is None:
            return (sp.csr_matrix((self.n, self.n)) if sparse else np.zeros((self.n, self.n))), np.zeros(self.n)
        return (self.NN if sparse else self.NN.toarray()), self.g.copy()


class SparseNormal:
    """Design D8: an update's normal matrix above rule.dense_max_unknowns unknowns, kept sparse (the damping plus the
    sources' sparse parts) and factored once, on its first solve, by SuperLU (scipy.sparse.linalg.splu: the ordering for
    a symmetric matrix, pivots on the diagonal, as the matrix is positive definite). Up to that size the fit keeps the
    dense matrix and numpy's solve."""

    def __init__(self, N):
        self.N = N.tocsc()
        self.n = self.N.shape[0]
        self.lu = None

    @classmethod
    def of_parts(cls, parts, n):
        import scipy.sparse as sp
        N = 1e-3 * sp.identity(n, format="csr")
        for part in parts.values():
            N = N + part
        return cls(N)

    def solve(self, b):
        """N^-1 b, b (n,) or (n, k)"""
        if self.lu is None:
            from scipy.sparse.linalg import splu
            try:
                self.lu = splu(self.N, permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options=dict(SymmetricMode=True))
            except RuntimeError as e:   # exactly singular
                raise np.linalg.LinAlgError(str(e)) from None
        return self.lu.solve(np.asarray(b, np.float64))

    def fill(self):
        """-> (entries of the factor L + U, entries of the matrix); after the first solve"""
        return int(self.lu.L.nnz + self.lu.U.nnz), int(self.N.nnz)

    def less(self, part):
        return SparseNormal(self.N - part)

    def release(self):
        """Drops the factor (made again on the next solve). SuperLU reserves far more memory than its factor fills
        (SUPERLU_BYTES_PER_ENTRY), so two factors are not kept alive."""
        self.lu = None

    def inverse_blocks(self, K, size=6, batch=256):
        """The diagonal blocks of N^-1 of the first K blocks of `size` unknowns (the knots), by solves for `batch` knots at
        a time; the full inverse is never formed. -> (K, size, size)"""
        out = np.empty((K, size, size))
        for q0 in range(0, K, batch):
            q1 = min(K, q0 + batch)
            E = np.zeros((self.n, size * (q1 - q0)))
            E[size * q0:size * q1] = np.eye(size * (q1 - q0))
            X = self.solve(E)
            for q in range(q0, q1):
                out[q] = X[size * q:size * q + size, size * (q - q0):size * (q - q0) + size]
        return out


def diagonal_blocks(M, K, size=6):
    """The first K diagonal blocks of `size` unknowns of a sparse matrix. -> (K, size, size)"""
    M = M.tocsr()
    return np.array([M[size * q:size * q + size, size * q:size * q + size].toarray() for q in range(K)])


def jacobian_normals(P, pr, use, rule):
    """The direction along which a pair's distance changes when a patch moves, taken from the other views of the place
    in the same pass: the plane of all points of the earlier patch's voxel seen within its visit (blocks less than
    visit_gap_s apart in a row) except the pair's own, so its error is not the error of the pair's distance and another
    visit that still lies apart does not spoil it. Where those do not make a plane (too few, or a sliver) the pair's
    own normal. -> (normal (m, 3), the variance of its direction [rad^2], confirmed (m,): the others gave the plane)"""
    voxel = P["voxel"]
    key = (P["iv"][:, 0] * 1000003 + P["iv"][:, 1]) * 1000003 + P["iv"][:, 2]
    _, vox = np.unique(key, return_inverse=True)
    # a visit of a voxel: its blocks in time order, a new visit after a gap of visit_gap_s
    o = np.lexsort((P["tm"], vox))
    new = np.r_[True, (vox[o][1:] != vox[o][:-1]) | (np.diff(P["tm"][o]) >= rule.visit_gap_s)]
    vid = np.empty(len(vox), dtype=np.int64)
    vid[o] = np.cumsum(new) - 1
    V = int(vid.max()) + 1
    w = use.astype(float)
    cnt = np.bincount(vid, weights=P["cnt"] * w, minlength=V)
    m1 = np.column_stack([np.bincount(vid, weights=P["m1"][:, i] * w, minlength=V) for i in range(3)])
    m2 = np.column_stack([np.bincount(vid, weights=P["m2"][:, i] * w, minlength=V) for i in range(6)])
    blocks = np.bincount(vid, weights=w, minlength=V)
    a, b = pr["a"], pr["b"]
    same = (vid[a] == vid[b])[:, None]
    # the time the other views span: the visit's used patches without the pair's own (a, and b in the same visit), from
    # each visit's three earliest and three latest (Codex's review of 2026-12-01: a pair's own time counted)
    u_ = np.flatnonzero(use)
    ou = u_[np.lexsort((P["tm"][u_], vid[u_]))]
    first = np.searchsorted(vid[ou], np.arange(V), side="left")
    end = np.searchsorted(vid[ou], np.arange(V), side="right")

    def others_time(pick_last):
        out = np.full(len(a), np.nan)
        for r in range(3):
            pos = (end[vid[a]] - 1 - r) if pick_last else (first[vid[a]] + r)
            valid = (pos >= first[vid[a]]) & (pos < end[vid[a]])
            g = np.where(valid, ou[np.clip(pos, 0, len(ou) - 1)], -1)
            own = (g == a) | (same[:, 0] & (g == b))
            take = np.isnan(out) & valid & ~own
            out[take] = P["tm"][g[take]]
        return out

    t_lo, t_hi = others_time(False), others_time(True)
    oc = cnt[vid[a]] - P["cnt"][a] - np.where(same[:, 0], P["cnt"][b], 0)
    o1 = m1[vid[a]] - P["m1"][a] - np.where(same, P["m1"][b], 0.0)
    o2 = m2[vid[a]] - P["m2"][a] - np.where(same, P["m2"][b], 0.0)
    # the others: at least two more blocks of the visit, over at least 2.5 knot intervals (two slivers of the moving
    # edge side by side would confirm one another; over that time the edge has moved on)
    span = np.where(np.isnan(t_hi - t_lo), 0.0, t_hi - t_lo)
    enough = ((oc >= 2 * rule.min_points) & (blocks[vid[a]] - 1 - same[:, 0] >= 2)
              & (span >= 2.5 * rule.knot_s))
    floor = 0.1 * voxel

    def direction_variance(sn, cnt_, spread):
        return sn ** 2 / (np.maximum(cnt_, 1) * np.maximum(spread, floor) ** 2)

    own = 0.25 * (direction_variance(P["sn"][a], P["cnt"][a], P["spread"][a]) + direction_variance(P["sn"][b], P["cnt"][b], P["spread"][b]))
    normal, var = pr["n"].copy(), own
    confirmed = np.zeros(len(a), bool)
    if enough.any():
        _, n_o, sn_o, spread_o = plane_of(oc[enough], o1[enough], o2[enough])
        n_o = n_o * np.where(np.sum(n_o * pr["n"][enough], axis=1) < 0, -1.0, 1.0)[:, None]
        good = ((sn_o <= rule.planar_m) & (spread_o >= rule.support_share * voxel)
                & (np.sum(n_o * pr["n"][enough], axis=1) >= np.cos(np.radians(rule.normal_deg))))
        idx = np.flatnonzero(enough)[good]
        normal[idx] = n_o[good]
        var[idx] = direction_variance(sn_o[good], oc[enough][good], spread_o[good])
        confirmed[idx] = True
    return normal, var, confirmed


def held_directions(P, pr, knots, weight, normal, var, rule):
    """Per knot, the motions the pairs hold: of its translation, and of its rotation about the sensor, each on its own
    (taken together, a translation nothing holds mixes a little with a rotation that is held, and the fit then slides
    along the passage to explain a rotation). The information of the pairs at the knot, for the translation less what
    the noise of their normals alone would give (a wall's noisy normals would otherwise count as faces across the
    travel), in the eigen-directions that reach held_ratio of the best one. A motion no pair holds (the place along a
    featureless passage; the pitch where only walls are matched) is left to the gyro, the stations and the priors.
    -> (projectors of the rotation (K, 3, 3), of the translation (K, 3, 3))"""
    K = knots.K
    eye = np.eye(3)
    T = normal[:, :, None] * normal[:, None, :]
    T = T - var[:, None, None] * (eye - T)
    out = []
    for kind in ("rotation", "translation"):
        H = np.zeros((K, 3, 3))
        for side in (pr["a"], pr["b"]):
            if kind == "rotation":
                j = np.cross(P["c"][side] - P["sensor"][side], normal)
                M = j[:, :, None] * j[:, None, :]
            else:
                M = T
            q0, q1, f = knots.weights(P["tm"][side])
            for q, c in ((q0, 1.0 - f), (q1, f)):
                wc = weight * c * c
                for i in range(3):
                    for k in range(i, 3):
                        acc = np.bincount(q, weights=wc * M[:, i, k], minlength=K)
                        H[:, i, k] += acc
                        if k != i:
                            H[:, k, i] += acc
        vals, vecs = np.linalg.eigh(H)
        top = np.maximum(vals[:, -1], 0.0)
        keep = (vals >= rule.held_ratio * top[:, None]) & (vals > 0.0)
        out.append(np.einsum("kij,kj,klj->kil", vecs, keep.astype(float), vecs))
    return out[0], out[1]


def pair_rows(rows, P, pr, knots, weight, normal, held):
    """r = n . (c_b - c_a); a patch moves with its knots: dc = du + dtheta x (c - sensor). A knot moves only in the
    motions the pairs hold there."""
    held_r, held_t = held
    # in pieces of the pairs: a level's ~9 million rows of 24 entries, built and handed over at once, took 13-17 GB
    for s0 in range(0, len(pr["d"]), rows.chunk):
        s_ = slice(s0, s0 + rows.chunk)
        nrm = normal[s_]
        cols, vals = [], []
        for side, sign in ((pr["b"][s_], 1.0), (pr["a"][s_], -1.0)):
            q0, q1, f = knots.weights(P["tm"][side])
            lever = np.cross(P["c"][side] - P["sensor"][side], nrm)
            for q, w in ((q0, 1.0 - f), (q1, f)):
                cols.append(6 * q[:, None] + np.arange(6))
                vals.append(sign * w[:, None] * np.column_stack([np.einsum("mij,mj->mi", held_r[q], lever), np.einsum("mij,mj->mi", held_t[q], nrm)]))
        rows.add(np.hstack(cols), np.hstack(vals), pr["d"][s_], weight[s_])


def skew(v):
    """(n, 3) -> (n, 3, 3): skew(v) @ x = v x x."""
    v = np.atleast_2d(v)
    z = np.zeros(len(v))
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], 1), np.stack([v[:, 2], z, -v[:, 0]], 1), np.stack([-v[:, 1], v[:, 0], z], 1)], 1)


def gyro_products(track, knots, inertial, bias):
    """Per knot interval q -> q + 1 of a chain: the gyro's rotation over it (bias removed: (3,) or one per node), its
    length and its angle; and per IMU step s (node s -> s + 1) its rotation vector and rotation."""
    nq = np.clip(np.searchsorted(track.t, knots.time), 0, len(track.t) - 1)
    dt = np.diff(track.t)
    b = np.broadcast_to(np.asarray(bias, float), inertial.gyro.shape)
    a = (inertial.gyro[1:] - b[1:]) * dt[:, None]
    step = rot_exp(a)  # node k - 1 -> k
    G = np.tile(np.eye(3), (knots.K, 1, 1))
    for q in np.flatnonzero(knots.next):
        g = np.eye(3)
        for s_ in range(nq[q], nq[q + 1]):
            g = g @ step[s_]
        G[q] = g
    T = np.where(knots.next, track.t[np.r_[nq[1:], nq[-1]]] - track.t[nq], 0.0)
    # the knot after the end of a range finds its node in the next range: that interval spans the gap and is no
    # measurement (it once tied the bias to the gyro integrated over the 15 s between two visits)
    T = np.where(T > 2.0 * knots.ks, 0.0, T)
    return nq, G, T, np.linalg.norm(rot_log(G), axis=1), a, step


def gyro_bias_columns(track, nq, q, a, step, bk, e):
    """The bias knots' columns of the gyro residuals e = Log(G^T X) of the intervals q (design D1 of change
    passage-fit-three-flaws). With G = E_1 ... E_n, E_k = Exp((w_k - b_k) dt_k) and b_k = sum_m c_km beta_m:
        de / d beta_m = J_l^-1(e) sum_k c_km (E_{k+1} ... E_n)^T J_r((w_k - b_k) dt_k) dt_k,
    in one backward pass over each interval's steps (the running product of the later steps), all intervals at once.
    -> (first bias knot (len(q),), values (len(q), 3, 3 W)): the columns of W bias knots from the first, 3 each"""
    dt = np.diff(track.t)
    s0, s1 = nq[q], nq[q + 1]
    m0, m1, f = bk.weights(track.t)
    first = m0[s0 + 1]
    W = int((m1[s1] - first).max()) + 1 if len(q) else 1
    D = np.zeros((len(q), W, 3, 3))
    S = np.tile(np.eye(3), (len(q), 1, 1))   # E_{k+1} ... E_n
    rows_ = np.arange(len(q))
    for j in range(int((s1 - s0).max()) if len(q) else 0):
        on = np.flatnonzero(s1 - s0 > j)
        s_ = s1[on] - 1 - j          # step s_: node s_ -> s_ + 1, its gyro sample and bias at node s_ + 1
        M = np.transpose(S[on], (0, 2, 1)) @ left_jacobian(-a[s_]) * dt[s_][:, None, None]   # J_r(a) = J_l(-a)
        k = s_ + 1
        D[rows_[on], m0[k] - first[on]] += (1.0 - f[k])[:, None, None] * M
        D[rows_[on], m1[k] - first[on]] += f[k][:, None, None] * M
        S[on] = step[s_] @ S[on]
    A = left_jacobian(e, inverse=True)
    vals = np.einsum("nij,nwjk->niwk", A, D).reshape(len(q), 3, 3 * W)
    return first, vals


def gyro_rows(rows, track, knots, theta, bk, bias, inertial, rule, col_b):
    """The gyro between knots, its bias drifting on the bias knots (linear between). -> the largest residual [deg]"""
    nq, G, T, angle, a, step = gyro_products(track, knots, inertial, bk.at(bias, track.t))
    Rk = rot_exp(theta) @ track.pose[nq, :3, :3]
    q = np.flatnonzero(knots.next & (T > 0))
    e = rot_log(np.transpose(G[q], (0, 2, 1)) @ (np.transpose(Rk[q], (0, 2, 1)) @ Rk[q + 1]))
    sig = np.sqrt(np.radians(rule.gyro_arw_deg_sqrt_s) ** 2 * T[q] + (rule.gyro_scale * angle[q]) ** 2 + np.radians(rule.gyro_floor_deg) ** 2)
    # the knots' rotations: from the left, Exp(d) R, so Exp(e) = G^T R_q^T Exp(d) R_{q+1} = Exp(e) Exp(R_{q+1}^T d) and
    # de = J_r^-1(e) R_{q+1}^T d = J_l^-1(e) G^T R_q^T d for theta_{q+1}, the negative for theta_q (change
    # passage-fit-three-flaws, the user's decision of 2026-12-09 on design D2)
    Rt = left_jacobian(e, inverse=True) @ np.transpose(G[q], (0, 2, 1)) @ np.transpose(Rk[q], (0, 2, 1))
    first, bias_vals = gyro_bias_columns(track, nq, q, a, step, bk, e)
    W = bias_vals.shape[2] // 3
    # a bias knot beyond the last (an interval at the end touches fewer than W) takes the last's column with value 0
    bias_cols = col_b + 3 * np.minimum(first[:, None] + np.arange(W), bk.B - 1)
    for c in range(3):
        cols = np.column_stack([6 * (q + 1)[:, None] + np.arange(3), 6 * q[:, None] + np.arange(3), (bias_cols[:, :, None] + np.arange(3)).reshape(len(q), -1)])
        rows.add(cols, np.column_stack([Rt[:, c, :], -Rt[:, c, :], bias_vals[:, c, :]]), e[:, c], 1.0 / sig ** 2)
    return float(np.degrees(np.abs(e).max())) if len(e) else 0.0


def rest_turn(track, t0, t1):
    """How far the trajectory turns between t0 and t1 [deg] (None: fewer than two nodes there)."""
    i0, i1 = np.searchsorted(track.t, [t0, t1])
    if i1 - i0 < 2:
        return None
    R0, R1 = track.pose[i0, :3, :3], track.pose[i1 - 1, :3, :3]
    return float(np.degrees(np.linalg.norm(rot_log((R0.T @ R1)[None])[0])))


def gyro_rests(imu, track, rule=Rule()):
    """Where the sensor rests (design D25, audited on recording 9): blocks of 1 s whose gyro scatters less than
    rest_gyro_scatter_deg_s on every axis, whose force size less than rest_force_share of its size at rest, and over
    which the trajectory turns less than rest_turn_deg (a quiet gyro alone is also a slow steady turn), at least
    rest_min_s in a row; the mean gyro there. The limits hold a hand's tremor: a rest need not be on a table.
    -> [(t [s, the nodes' clock], mean gyro [rad/s] (3,), length [s])]"""
    tt = track.t[0] + (np.asarray(imu["unix_ns"], float) - float(track.unix[0])) * 1e-9
    size = np.linalg.norm(imu["acc"], axis=1)
    ref = rest_size(imu["acc"])
    edges = np.searchsorted(tt, np.arange(tt[0], tt[-1], 1.0))

    def still(a, b):
        turn = rest_turn(track, tt[a], tt[b - 1])
        return turn is not None and turn < rule.rest_turn_deg

    quiet = [b - a >= 10 and np.degrees(imu["gyro"][a:b].std(axis=0)).max() < rule.rest_gyro_scatter_deg_s
             and size[a:b].std() < rule.rest_force_share * ref and still(a, b) for a, b in zip(edges[:-1], edges[1:])]
    on = np.flatnonzero(np.diff(np.r_[0, np.array(quiet, int), 0]))
    out = []
    for s_, e_ in zip(on[::2], on[1::2]):   # blocks s_ .. e_ - 1
        if e_ - s_ >= rule.rest_min_s:
            a, b = edges[s_], edges[e_]
            out.append((float(0.5 * (tt[a] + tt[b - 1])), imu["gyro"][a:b].mean(axis=0), float(tt[b - 1] - tt[a])))
    return out


def bias_walk(inertial, rule):
    """The random walk of the gyro bias per axis [rad/s/sqrt(s)]: the change between the first and the last rest over the
    root of the time between them, never below bias_rw_deg_s_sqrt_s."""
    rw = np.full(3, np.radians(rule.bias_rw_deg_s_sqrt_s))
    r = inertial.rests
    if len(r) >= 2 and r[-1][0] - r[0][0] > 0:
        rw = np.maximum(rw, np.abs(np.asarray(r[-1][1]) - np.asarray(r[0][1])) / np.sqrt(r[-1][0] - r[0][0]))
    return rw


def bias_rows(rows, bk, bias, bias0, inertial, rw, rule, col_b):
    """The bias knots: each tied to the next by the random walk; the bias where the sensor rests to the mean gyro there
    (with no rest read: the first knot to the start value)."""
    m = np.arange(bk.B - 1)
    span = np.diff(bk.time)
    for c in range(3):
        rows.add(np.column_stack([col_b + 3 * (m + 1) + c, col_b + 3 * m + c]), np.tile([1.0, -1.0], (len(m), 1)),
                 bias[m + 1, c] - bias[m, c], 1.0 / (rw[c] ** 2 * span))
    if inertial.rests:
        tr = np.array([r[0] for r in inertial.rests])
        br = np.array([r[1] for r in inertial.rests])
        m0, m1, g = bk.weights(tr)
        now = bk.at(bias, tr)
        for c in range(3):
            rows.add(np.column_stack([col_b + 3 * m0 + c, col_b + 3 * m1 + c]), np.column_stack([1.0 - g, g]), now[:, c] - br[:, c],
                     1.0 / np.radians(rule.bias_rest_sigma_deg_s) ** 2)
    else:
        for c in range(3):
            rows.add([col_b + c], [1.0], bias[0, c] - bias0[c], 1.0 / np.radians(rule.bias_sigma_deg_s) ** 2)


FORCE_GAP_S = 0.05  # a window with a longer gap between nodes, or whose ends lie further than this from its times, is left out


def left_jacobian(v, inverse=False):
    """(n, 3) -> (n, 3, 3): the left Jacobian of SO(3) at each rotation vector (Exp(v + d) = Exp(J d) Exp(v)), or its
    inverse (log(Exp(d) Exp(v)) = v + J^-1 d)."""
    v = np.atleast_2d(v)
    a = np.linalg.norm(v, axis=1)
    small = a < 1e-6
    s_ = np.where(small, 1.0, a)
    K = skew(v)
    K2 = K @ K
    eye = np.eye(3)[None]
    if not inverse:
        c1 = np.where(small, 0.5 - a ** 2 / 24.0, (1.0 - np.cos(s_)) / s_ ** 2)
        c2 = np.where(small, 1.0 / 6.0 - a ** 2 / 120.0, (s_ - np.sin(s_)) / s_ ** 3)
        return eye + c1[:, None, None] * K + c2[:, None, None] * K2
    c2 = np.where(small, 1.0 / 12.0 + a ** 2 / 720.0, 1.0 / s_ ** 2 - (1.0 + np.cos(s_)) / (2.0 * s_ * np.sin(np.where(small, 1.0, s_))))
    return eye - 0.5 * K + c2[:, None, None] * K2


def node_rotation_jacobians(track, knots, theta):
    """How a node's attitude turns when a knot's correction is updated (the update: Exp(theta_q) <- Exp(d) Exp(theta_q);
    a node between knots takes Exp((1 - f) theta_q0 + f theta_q1)). -> (q0, q1 (N,), A0, A1 (N, 3, 3)): the node turns by
    A0 d0 + A1 d1 (left, in the world). Nodes outside the knots: q0 = q1 = -1, A = 0."""
    q0, q1, f = knots.weights(track.t)
    ok = q0 >= 0
    A0, A1 = np.zeros((len(track.t), 3, 3)), np.zeros((len(track.t), 3, 3))
    if theta is None:
        A0[ok] = (1.0 - f[ok])[:, None, None] * np.eye(3)
        A1[ok] = f[ok][:, None, None] * np.eye(3)
        return q0, q1, A0, A1
    th = (1.0 - f[ok])[:, None] * theta[q0[ok]] + f[ok][:, None] * theta[q1[ok]]
    Jt = left_jacobian(th)
    A0[ok] = (1.0 - f[ok])[:, None, None] * (Jt @ left_jacobian(theta[q0[ok]], inverse=True))
    A1[ok] = f[ok][:, None, None] * (Jt @ left_jacobian(theta[q1[ok]], inverse=True))
    return q0, q1, A0, A1


def force_rows(rows, track, pose, knots, ranges, offset, inertial, rule, col_o, theta=None):
    """The accelerometer between knots (design D15, its weight and derivative by D18), for every knot whose neighbours
    force_window_s before and after it lie in its chain: the mean velocity of the window's second half minus that of its
    first, over the time between the halves' middles, from the positions minus from the specific force (sample k covers
    the interval that starts at node k, the measured force less the offset b [m/s2, body] is the true one, rotated by
    the mean of the interval's two node attitudes, gravity removed: the check's quantity). It is the force's mean under
    a triangle peaked at the knot. The derivative: in the positions at the three times; in the attitude of every knot
    inside the window, through each node's attitude (its two knots' weights and the rotation's interpolation and update,
    `node_rotation_jacobians`; theta None: the corrections taken as small); in the offset.
    The windows lie T / 2 apart on the global knot grid (centres at knot ids 0 mod n / 2, design D36), so a window
    shares samples with three neighbours on either side and the positions are read at every T / 2: windows T apart
    (D28) read them only at every T, and a displacement zero at those times (a 1.2 m bump over 2 s centred between
    them on recording 9's return) cost nothing; disjoint windows, 2 T apart (D18), also left each joint unread, and a
    fit met them with a zigzag of the positions along the passage instead of the attitude.
    Overlapping windows' noise is correlated by their kernels' overlap (`force_covariance`; for the triangle about
    0.72 at T / 2, 0.25 at T, 0.03 at 3 T / 2): the rows of a run of overlapping windows are whitened with the Cholesky
    factor of that covariance (stated sigmas on the diagonal), so each sample's force is weighed once and the denser
    windows claim about what the windows of one phase claim of a tilt; the knot interval does not change what the term
    holds. T must be an even number of knot intervals.
    rows None: the residuals only (as read, not whitened).
    -> (the knots' times (n,), residuals (n, 3) [m/s2] before the step)"""
    T = float(rule.force_window_s)
    n = int(round(T / knots.ks))
    if n % 2:
        raise ValueError(f"force_rows: force_window_s {T:g} s is {n} knot intervals; the windows' centres every half of it need an even number")
    fr = force_frame(track, pose, ranges, offset, inertial)
    t, dt, R = fr["t"], fr["dt"], pose[:, :3, :3]
    Rm = 0.5 * (R[:-1] + R[1:])
    qn0, qn1, _ = knots.weights(t)
    if rows is not None:
        q0, q1, A0, A1 = node_rotation_jacobians(track, knots, theta)
        G0, G1 = 0.5 * skew(fr["F0"]), 0.5 * skew(fr["F1"])
        parts = ((q0[:-1], G0 @ A0[:-1]), (q1[:-1], G0 @ A1[:-1]), (q0[1:], G1 @ A0[1:]), (q1[1:], G1 @ A1[1:]))
    centres, resid, made = [], [], []
    for q in range(n, knots.K - n):
        if knots.ids[q] % (n // 2) != 0 or knots.ids[q + n] - knots.ids[q - n] != 2 * n:
            continue
        tc = knots.time[q]
        win = force_window(fr, tc, T)
        if win is None:
            continue
        i, j, k, c, gam, r = win
        if (qn0[i:k + 1] < 0).any():
            continue
        centres.append(tc)
        resid.append(r)
        if rows is None:
            continue
        A = np.einsum("n,nij->ij", c, Rm[i:k])
        base, top = int(qn0[i]), int(qn1[k])
        M = np.zeros((top - base + 1, 3, 3))
        for kq, Mq in parts:
            np.add.at(M, kq[i:k] - base, c[:, None, None] * Mq[i:k])
        qq = np.arange(base, top + 1)
        uq0, uq1, uf = knots.weights(t[[i, j, k]])
        ucols, uvals = np.r_[uq0, uq1], np.r_[gam * (1.0 - uf), gam * uf]
        var = max(rule.force_sigma_mps2 ** 2, rule.accel_density_mps2_sqrt_hz ** 2 * float(np.sum(c ** 2 / dt[i:k])))
        cols = [np.r_[6 * ucols + 3 + comp, (6 * qq[:, None] + np.arange(3)).ravel(), col_o + np.arange(3)] for comp in range(3)]
        vals = [np.r_[uvals, M[:, comp, :].ravel(), A[comp]] for comp in range(3)]
        made.append(dict(i=i, k=k, c=c, cols=np.array(cols), vals=np.array(vals), r=r, var=var))
    if rows is not None:
        whitened_force_rows(rows, made, dt, rule.force_independent_mps2)
    return np.array(centres), np.array(resid).reshape(-1, 3)


def force_frame(track, pose, ranges, offset, inertial):
    """What every accelerometer window reads (`force_window`): the nodes' times and positions, the true force of each
    sample interval k -> k + 1 (the measured force less the offset b [m/s2, body]) rotated by its first node's attitude
    (F0), by its second's (F1) and by their mean (F), the intervals' middles, and the counts of nodes outside the
    ranges and of gaps beyond FORCE_GAP_S before each node."""
    t, R, p = track.t, pose[:, :3, :3], pose[:, :3, 3]
    unit = GRAVITY / rest_size(inertial.acc) if inertial.unit is None else inertial.unit
    dt = np.diff(t)
    f = inertial.acc[:-1] * unit - np.asarray(offset, float)       # the true force of interval k -> k + 1, body
    F0 = np.einsum("nij,nj->ni", R[:-1], f)                        # ... with the attitude of its first node
    F1 = np.einsum("nij,nj->ni", R[1:], f)                         # ... and of its second
    inside = np.any([(t >= a) & (t < b) for a, b in ranges], axis=0)
    return dict(t=t, p=p, dt=dt, F0=F0, F1=F1, F=0.5 * (F0 + F1), mid=t[:-1] + 0.5 * dt,
                outside_before=np.r_[0, np.cumsum(~inside)], gaps_before=np.r_[0, np.cumsum(dt > FORCE_GAP_S)])


def force_window(fr, tc, T):
    """One accelerometer window centred at tc (any time) on the frame `fr` (`force_frame`): its nodes i, j, k at
    tc - T, tc, tc + T, the triangle kernel c over its samples, the positions' coefficients gam and the residual r
    (3,) [m/s2], the change of velocity from the positions less that from the force (design D15). None where a node
    lies more than FORCE_GAP_S from its time, the window leaves the ranges, or it spans a gap."""
    t, p = fr["t"], fr["p"]
    i, j, k = (int(x) for x in np.searchsorted(t, [tc - T, tc, tc + T]))
    if k >= len(t) or not i < j < k:
        return None
    if max(abs(t[i] - (tc - T)), abs(t[j] - tc), abs(t[k] - (tc + T))) > FORCE_GAP_S:
        return None
    if fr["outside_before"][k + 1] - fr["outside_before"][i] or fr["gaps_before"][k] - fr["gaps_before"][i]:
        return None
    s_ = fr["mid"][i:k]
    hat = np.where(s_ < t[j], (s_ - t[i]) / (t[j] - t[i]), (t[k] - s_) / (t[k] - t[j]))
    h = 0.5 * (t[k] - t[i])
    c = fr["dt"][i:k] * hat / h
    gam = np.array([1.0 / (t[j] - t[i]), -1.0 / (t[j] - t[i]) - 1.0 / (t[k] - t[j]), 1.0 / (t[k] - t[j])]) / h
    r = gam[0] * p[i] + gam[1] * p[j] + gam[2] * p[k] - (c @ fr["F"][i:k] - c.sum() * np.array([0.0, 0.0, GRAVITY]))
    return i, j, k, c, gam, r


def motion_reading(track, pose, knots, ranges, offset, inertial, rule):
    """The motion's plausibility on a trajectory (change passage-bridge-placed-first, design D6; no rule acts on it):
    the largest speed over a knot interval of a chain (the positions at the knots' times), and the largest
    accelerometer mismatch |r| (3-D, m/s2) of the windows at their centres (every T / 2, those of `force_rows`) and
    midway between two neighbouring centres, each with its time (the interval's middle, the window's centre). A level
    that bends a 2-3 s stretch by a metre shows here as a speed or a mismatch. offset None: no mismatch (NaN).
    -> dict(speed_mps, speed_t, centre_mps2, centre_t, midway_mps2, midway_t)"""
    nan = float("nan")
    out = dict(speed_mps=nan, speed_t=nan, centre_mps2=nan, centre_t=nan, midway_mps2=nan, midway_t=nan)
    p = pose[:, :3, 3]
    pk = np.column_stack([np.interp(knots.time, track.t, p[:, c]) for c in range(3)])
    q = np.flatnonzero(knots.next)
    if len(q):
        v = np.linalg.norm(pk[q + 1] - pk[q], axis=1) / knots.ks
        b = int(np.argmax(v))
        out.update(speed_mps=float(v[b]), speed_t=float(knots.time[q[b]] + 0.5 * knots.ks))
    if offset is None or inertial is None or rule.force_window_s <= 0:
        return out
    T = float(rule.force_window_s)
    centres, resid = force_rows(None, track, pose, knots, ranges, offset, inertial, rule, 0)
    if len(centres):
        m = np.linalg.norm(resid, axis=1)
        b = int(np.argmax(m))
        out.update(centre_mps2=float(m[b]), centre_t=float(centres[b]))
    fr = force_frame(track, pose, ranges, offset, inertial)
    between = centres[:-1][np.isclose(np.diff(centres), 0.5 * T)] + 0.25 * T
    read = [(tc, force_window(fr, tc, T)) for tc in between]
    read = [(tc, float(np.linalg.norm(w[5]))) for tc, w in read if w is not None]
    if read:
        tc, m = max(read, key=lambda x: x[1])
        out.update(midway_mps2=m, midway_t=float(tc))
    return out


def reading_text(name, rd):
    """One log line of a motion reading (design D6 of change passage-bridge-placed-first)."""
    return (f"  motion reading, {name}: largest speed {rd['speed_mps']:.2f} m/s at {rd['speed_t']:.1f} s; largest accelerometer "
            f"mismatch at the centres {rd['centre_mps2']:.3f} m/s2 at {rd['centre_t']:.1f} s, midway {rd['midway_mps2']:.3f} m/s2 "
            f"at {rd['midway_t']:.1f} s")


READING = ("speed_mps", "speed_t", "centre_mps2", "centre_t", "midway_mps2", "midway_t")


def force_covariance(run, dt, independent=0.0):
    """The covariance of the accelerometer windows `run` (in time order: sample range [i, k), kernel c, stated variance):
    the stated variances on the diagonal, and between every two windows whose samples overlap their kernels'
    correlation over the shared samples (white noise per sample, design D28, D36), scaled by the part of their stated
    sigmas that is not `independent` [m/s2] (an error each window shares with no other): rho sqrt(max(var_a - s^2, 0)
    max(var_b - s^2, 0)). The correlation follows from the kernels; nothing is assumed of the spacing.
    Why the independent part: windows T / 2 apart sample the kernels' response at 1 / T, where the triangle's is zero,
    so from the kernels alone the alternating part of the residuals would have almost no noise (cond 2.65e8 over 232 s)
    and whitening would amplify whatever the model does not describe by up to the square root of that. With s the
    weighting is regularised instead of an exact deconvolution (s = 0: the kernels' covariance exactly). -> (m, m)"""
    m = len(run)
    C = np.diag([w["var"] for w in run])
    energy = [np.sum(w["c"] ** 2 / dt[w["i"]:w["k"]]) for w in run]
    shared = [max(w["var"] - independent ** 2, 0.0) for w in run]
    for a in range(m):
        for b in range(a + 1, m):
            wa, wb = run[a], run[b]
            lo, hi = max(wa["i"], wb["i"]), min(wa["k"], wb["k"])
            if hi <= lo:
                continue
            ca, cb = wa["c"][lo - wa["i"]:hi - wa["i"]], wb["c"][lo - wb["i"]:hi - wb["i"]]
            rho = np.sum(ca * cb / dt[lo:hi]) / np.sqrt(energy[a] * energy[b])
            C[a, b] = C[b, a] = rho * np.sqrt(shared[a] * shared[b])
    return C


def whitened_force_rows(rows, made, dt, independent=0.0, drop=1e-9):
    """The accelerometer windows `made` (in time order: their sample range [i, k), kernel c, rows per component, residual,
    stated variance) added with their noise's correlation (design D28, D36): windows whose samples overlap, directly or
    through others, form a run; in a run the covariance is `force_covariance` with its independent part [m/s2] (banded:
    a window overlaps three neighbours on either side); each component's rows are whitened by the inverse of its Cholesky factor (entries
    below `drop` of the diagonal left out) and added with weight 1."""
    from scipy.linalg import solve_triangular
    runs, run = [], []
    for w in made:
        if run and w["i"] >= max(x["k"] for x in run):
            runs.append(run)
            run = []
        run.append(w)
    if run:
        runs.append(run)
    for run in runs:
        m = len(run)
        C = force_covariance(run, dt, independent)
        W = solve_triangular(np.linalg.cholesky(C), np.eye(m), lower=True)
        R = np.array([w["r"] for w in run])
        for a in range(m):
            use = np.flatnonzero(np.abs(W[a, :a + 1]) > drop * abs(W[a, a]))
            for comp in range(3):
                cols = np.concatenate([run[b]["cols"][comp] for b in use])
                vals = np.concatenate([W[a, b] * run[b]["vals"][comp] for b in use])
                rows.add(cols[None], vals[None], float(W[a, use] @ R[use, comp]), 1.0)


def prior_rows(rows, knots, theta, u, along, gauge, with_gyro, with_force, offset, rule, col_o, stations=None, accel=None):
    """The priors; the stations' rows go to `stations`, the offset's to `accel` when given (the sources are reported
    apart, design D16)."""
    stations = rows if stations is None else stations
    accel = rows if accel is None else accel
    K = knots.K
    q = np.flatnonzero(knots.next)
    up = np.array([0.0, 0.0, 1.0])
    # the direction per knot (design D2: that of the knot's stretch); one group where it is one direction everywhere
    dk = knot_directions(knots.time, along)
    if along is None:
        steps = [(np.array([1.0, 0.0, 0.0]), q), (np.array([0.0, 1.0, 0.0]), q), (up, q)]
    else:   # a step's directions are those of its first knot
        steps = [(e, qg) for d, qg in direction_groups(dk, q) for e in (up, np.cross(up, d))]
    for e, qg in steps:  # random walk of the translation
        cols = np.column_stack([6 * (qg + 1)[:, None] + 3 + np.arange(3), 6 * qg[:, None] + 3 + np.arange(3)])
        rows.add(cols, np.tile(np.r_[e, -e], (len(qg), 1)), (u[qg + 1] - u[qg]) @ e, 1.0 / rule.step_sigma_m ** 2)
    if along is not None:  # along: a walker's acceleration (the direction of the middle knot), and the stations
        q2 = np.flatnonzero(knots.next & np.r_[knots.next[1:], False])
        for d, mid in direction_groups(dk, q2 + 1):
            qg = mid - 1
            cols = np.column_stack([6 * qg[:, None] + 3 + np.arange(3), 6 * (qg + 1)[:, None] + 3 + np.arange(3), 6 * (qg + 2)[:, None] + 3 + np.arange(3)])
            rows.add(cols, np.tile(np.r_[d, -2 * d, d], (len(qg), 1)), (u[qg] - 2 * u[qg + 1] + u[qg + 2]) @ d,
                     1.0 / (rule.walk_acc_mps2 * knots.ks ** 2) ** 2)
        for qs in range(K):
            m = np.abs(along.t - knots.time[qs]) <= 0.5 * knots.ks
            if not m.any():
                continue
            if along.view_direction is None:
                d = along.direction
                stations.add(6 * qs + 3 + np.arange(3), d, u[qs] @ d, 1.0 / float(np.min(along.sigma[m])) ** 2)
                continue
            # each view along its own stretch's direction: one row per direction among the views at the knot
            vm = np.flatnonzero(m)
            for d, vg in direction_groups(along.view_direction, vm):
                stations.add(6 * qs + 3 + np.arange(3), d, u[qs] @ d, 1.0 / float(np.min(along.sigma[vg])) ** 2)
    if not with_gyro:
        cols = np.column_stack([6 * (q + 1)[:, None] + np.arange(3), 6 * q[:, None] + np.arange(3)])
        for c in range(3):
            unit = np.zeros(6)
            unit[c], unit[3 + c] = 1.0, -1.0
            rows.add(cols, np.tile(unit, (len(q), 1)), theta[q + 1, c] - theta[q, c], 1.0 / np.radians(rule.step_sigma_deg) ** 2)
    if with_force:  # the accelerometer offset about zero
        for c in range(3):
            accel.add([col_o + c], [1.0], offset[c], 1.0 / rule.force_offset_sigma_mps2 ** 2)
    # the gauge: place (not along a passage with stations) and heading at one knot
    wg = 1.0 / rule.gauge_sigma_m ** 2
    for e in ([up, np.cross(up, dk[gauge])] if (along is not None and len(along.t)) else [np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), up]):
        rows.add(6 * gauge + 3 + np.arange(3), e, u[gauge] @ e, wg)
    for c in ((2,) if with_force else (0, 1, 2)):  # heading; roll and pitch too where the accelerometer does not hold them
        rows.add([6 * gauge + c], [1.0], theta[gauge, c], 1.0 / np.radians(rule.gauge_sigma_deg) ** 2)


def leg_counts(P, pr, track, sep, rule):
    """Design D25: the pairs of another visit split by the legs' directions (same: the two views travel the same way;
    opposite: an out and a back), each with the distinct patches, voxels and 2 s views it rests on (many pairs on few
    voxels are not many measurements). -> {"same": (pairs, patches, voxels, views), "opposite": (...)}"""
    out = {}
    ta, _ = travel_of(track, P["tm"][pr["a"]])
    tb, _ = travel_of(track, P["tm"][pr["b"]])
    same = np.sum(ta * tb, axis=1) >= 0.0
    for name, m in (("same", (sep == 1) & same), ("opposite", (sep == 1) & ~same)):
        g = np.unique(np.r_[pr["a"][m], pr["b"][m]])
        vox = np.unique(P["iv"][g], axis=0) if len(g) else np.zeros((0, 3))
        views = np.unique(np.floor(P["tm"][g] / rule.region_s))
        out[name] = (int(m.sum()), len(g), len(vox), len(views))
    return out


def class_counts(P, pr, normal, track, rule):
    """Pairs per (separation, axis): separation 0 same pass, 1 another visit, 2 between; axis 0..2, 3 none, the axis
    the given normal (N, 3) faces (in the fit the confirmed normal, the one the fit uses; master review R3)."""
    travel, _ = travel_of(track, P["tm"][pr["a"]])
    axis, _ = axis_of(normal, travel, rule)
    sep = np.where(pr["dt"] <= rule.same_pass_s, 0, np.where(pr["dt"] >= rule.visit_gap_s, 1, 2))
    return sep, np.where(axis < 0, 3, axis)


SOURCES = ("pairs", "gyro", "accelerometer", "stations and ties", "other priors", "the start's prior")


def stay_along_sigma(knots, along, rule):
    """Per knot the start's sigma along the stations' direction (stay_from_stations): the largest stated sigma of the
    placement views within half a knot step (the nearest view where none lies within), at least stay_sigma_m; without
    the setting or without placement views stay_sigma_m everywhere. -> (K,)"""
    out = np.full(knots.K, rule.stay_sigma_m)
    if not rule.stay_from_stations or along is None or along.all_t is None or len(along.all_t) == 0:
        return out
    o = np.argsort(along.all_t)
    tt, sg = along.all_t[o], along.all_sigma[o]
    for qk in range(knots.K):
        m = np.abs(tt - knots.time[qk]) <= 0.5 * knots.ks
        s_ = float(sg[m].max()) if m.any() else float(sg[np.argmin(np.abs(tt - knots.time[qk]))])
        out[qk] = max(rule.stay_sigma_m, s_)
    return out


def stay_matrix(held, K, n_unknown, rule, along_sigma=None, direction=None):
    """The start's prior (sparse): per knot, in the motions the pairs do not hold there; with along_sigma (K,) and the
    stations' direction the translation's weight along that direction is 1 / along_sigma^2 instead of 1 / stay_sigma_m^2
    (the information (I - H) W (I - H), W = stay_sigma_m^-2 I + (along_sigma^-2 - stay_sigma_m^-2) d d^T). direction: one
    (3,) for every knot, or (K, 3), one per knot (design D2)."""
    import scipy.sparse as sp
    held_r, held_t = held
    eye = np.eye(3)
    blocks = []
    dirs = None if direction is None else np.broadcast_to(np.asarray(direction, float), (K, 3))
    for qk in range(K):
        Wt = eye / rule.stay_sigma_m ** 2
        if along_sigma is not None and dirs is not None:
            Wt = Wt + (1.0 / along_sigma[qk] ** 2 - 1.0 / rule.stay_sigma_m ** 2) * np.outer(dirs[qk], dirs[qk])
        free_t = eye - held_t[qk]
        blocks += [sp.csr_matrix((eye - held_r[qk]) / np.radians(rule.stay_sigma_deg) ** 2), sp.csr_matrix(free_t @ Wt @ free_t)]
    M = sp.block_diag(blocks, format="csr")
    return sp.block_diag([M, sp.csr_matrix((n_unknown - 6 * K, n_unknown - 6 * K))], format="csr")


def pair_keys(P, pr):
    """A pair by its two patches (each by its knot interval and voxel), as one number."""
    def key(i):
        k = P["block"][i].astype(np.int64)
        for c in range(3):
            k = k * 1000003 + P["iv"][i, c].astype(np.int64)
        return k
    return key(pr["a"]) * 7919 + key(pr["b"])


def counterpart_changes(first, last, knots):
    """Per knot: the pairs of a level's last iteration with a patch at the knot (either side), and those of them that
    the level's first iteration did not have (a counterpart that changed). -> (pairs (K,), changed (K,))"""
    keys, ta, tb = last
    new = ~np.isin(keys, first[0])
    total, changed = np.zeros(knots.K), np.zeros(knots.K)
    for tt in (ta, tb):
        q0, _, _ = knots.weights(tt)
        ok = q0 >= 0
        total += np.bincount(q0[ok], minlength=knots.K)
        changed += np.bincount(q0[ok], weights=new[ok].astype(float), minlength=knots.K)
    return total, changed


PAIR_CLASSES = ("pairs within a pass", "pairs of another visit, vertical", "pairs of another visit, along",
                "pairs of another visit, sideways", "pairs of another visit, no axis")


def pair_class(sep, axis):
    """The term table's class of each pair: 0 within a pass (or between: under visit_gap_s apart), else 1 + the axis its
    normal faces (vertical, along the travel, sideways, none), as class_counts gives them."""
    return np.where(sep != 1, 0, 1 + axis)


def pair_gradients(P, pr, knots, weight, normal, held, cls, n_unknown):
    """The pairs' gradient per class of pair (PAIR_CLASSES): the pair rows of each class built again, only -J^T w r
    summed. Their sum is the pairs' gradient. -> (len(PAIR_CLASSES), n_unknown)"""
    out = np.zeros((len(PAIR_CLASSES), n_unknown))
    for c in range(len(PAIR_CLASSES)):
        m = cls == c
        if not m.any():
            continue
        rows = Rows(n_unknown, gradient_only=True)
        pair_rows(rows, P, {k: pr[k][m] for k in ("a", "b", "d")}, knots, weight[m], normal[m], held)
        out[c] = rows.gradient()
    return out


def term_shares(N, gradients):
    """The solved update split by term: the update is N^-1 (the sum of the terms' gradients), so each term's share is
    N^-1 (its gradient) and the shares add up to the update (before the cap and the reversal factor).
    gradients {name: (n,)} -> {name: (n,)}"""
    names = list(gradients)
    B = np.column_stack([gradients[k] for k in names])
    D = N.solve(B) if isinstance(N, SparseNormal) else np.linalg.solve(N, B)
    return {k: D[:, i] for i, k in enumerate(names)}


def term_reading(knots, travel, shares, rule, take_k=None):
    """Per stretch of the walk (stretch_s, within a chain, as stretch_reading) and term: the mean over the stretch's knots
    of the term's share of the solved move, along the travel, sideways and up [m], and the length of its mean rotation
    [deg]. Only the knots' own directions: no axis of a passage. take_k (K,): what each knot's update was multiplied by
    when applied; per stretch its mean.
    -> (stretches [(t0, t1)], names, values (stretches, terms, 4), takes (stretches,) or None)"""
    K = knots.K
    up = np.array([0.0, 0.0, 1.0])
    side = np.cross(up, travel)
    key = np.floor(knots.time / rule.stretch_s + 1e-9).astype(np.int64)
    groups = [np.flatnonzero((knots.chain == ch) & (key == b)) for ch in np.unique(knots.chain) for b in np.unique(key[knots.chain == ch])]
    names = list(shares)
    values = np.zeros((len(groups), len(names), 4))
    for j, name in enumerate(names):
        x = shares[name][:6 * K].reshape(K, 6)
        dth, du = x[:, :3], x[:, 3:]
        comp = np.column_stack([np.sum(du * travel, axis=1), np.sum(du * side, axis=1), du[:, 2]])
        for i, m in enumerate(groups):
            values[i, j, :3] = comp[m].mean(axis=0)
            values[i, j, 3] = np.degrees(np.linalg.norm(dth[m].mean(axis=0)))
    takes = None if take_k is None else np.array([float(np.mean(take_k[m])) for m in groups])
    return [(float(knots.time[m[0]]), float(knots.time[m[-1]])) for m in groups], names, values, takes


def write_terms(path, terms):
    """revisit_terms.csv: one row per update, stretch and term; `take` is what the stretch's update was multiplied by
    when applied (the cap and the reversal factor; with local_cap_s the mean over its knots), so a share times take is
    what the term moved the stretch by in that update."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["level", "iteration", "take", "t0", "t1", "term", "along_cm", "side_cm", "up_cm", "turn_deg"])
        for tm in terms:
            for i, (t0, t1) in enumerate(tm["stretches"]):
                for j, name in enumerate(tm["names"]):
                    v = tm["values"][i, j]
                    take = tm["take"] if tm.get("takes") is None else tm["takes"][i]
                    w.writerow([tm["level"], tm["iteration"], f"{take:.5g}", f"{t0:.1f}", f"{t1:.1f}", name,
                                f"{v[0] * 100:.3f}", f"{v[1] * 100:.3f}", f"{v[2] * 100:.3f}", f"{v[3]:.4f}"])


def update_reading(knots, travel, du, dth, cap_m, scale, parts, grads, costs, step, top=5):
    """What one update wanted and what it did (task 2.34c): the solved step per knot (before the scaling) along the travel,
    sideways and up [m] and its largest turn [deg]; the knots whose wanted move exceeds the cap (cap_m, 3 deg); the scale
    the whole update was divided by; the top knots by how far beyond the cap; per source the cost before the update and
    the quadratic model's prediction after the step taken (`step`, scaled), c0 - 2 g.step + step.N.step.
    -> dict(scale, over, cap_m, wanted {along, side, up, turn: (largest abs, time)}, top [(t, ratio, what)], cost
    {source: (before, predicted)})"""
    up = np.array([0.0, 0.0, 1.0])
    side = np.cross(up, travel)
    comp = dict(along=np.sum(du * travel, axis=1), side=np.sum(du * side, axis=1), up=du[:, 2],
                turn=np.degrees(np.max(np.abs(dth), axis=1)))
    wanted = {k: (float(np.abs(v).max()), float(knots.time[int(np.argmax(np.abs(v)))])) for k, v in comp.items()}
    ratio_t = np.max(np.abs(du), axis=1) / cap_m
    ratio_r = comp["turn"] / 3.0
    ratio = np.maximum(ratio_t, ratio_r)
    over = int((ratio > 1.0).sum())
    order = np.argsort(-ratio)[:top]
    top_ = []
    for q in order:
        if ratio_r[q] >= ratio_t[q]:
            what = f"turn {comp['turn'][q]:.2f} deg"
        else:
            name = max(("along", "side", "up"), key=lambda k: abs(comp[k][q]))
            what = f"{name} {comp[name][q] * 100:+.1f} cm"
        top_.append((float(knots.time[q]), float(ratio[q]), what))
    cost = {}
    for name, Np in parts.items():
        gs = grads.get(name)
        if gs is None:
            continue
        c0 = costs[name]
        cost[name] = (c0, float(c0 - 2.0 * gs @ step + step @ (Np @ step)))
    return dict(scale=float(scale), over=over, cap_m=float(cap_m), wanted=wanted, top=top_, cost=cost)


def cap_scales(knots, du, dth, cap_m, rule):
    """The divisor of each knot's update so that no knot moves beyond the cap (cap_m, 3 deg): with local_cap_s = 0 one
    divisor for all, its worst knot's excess (at least 1); otherwise per knot the largest over the knots j of its chain of
    1 + (excess_j - 1) (1 - |t - t_j| / local_cap_s), so a knot over the cap is divided by its own excess and its
    neighbours by less the farther they lie (no kink where the division ends). -> (K,), every value >= 1"""
    excess = np.maximum(np.max(np.abs(du), axis=1) / cap_m, np.degrees(np.max(np.abs(dth), axis=1)) / 3.0)
    excess = np.maximum(excess, 1.0)
    if rule.local_cap_s <= 0.0:
        return np.full(knots.K, excess.max())
    out = excess.copy()
    n = int(np.ceil(rule.local_cap_s / knots.ks))
    for o in range(1, n + 1):
        fall = max(0.0, 1.0 - o * knots.ks / rule.local_cap_s)
        for a, b in ((slice(o, None), slice(None, -o)), (slice(None, -o), slice(o, None))):
            same = knots.chain[a] == knots.chain[b]
            out[a] = np.where(same, np.maximum(out[a], 1.0 + (excess[b] - 1.0) * fall), out[a])
    return out


def step_factor(factor, last, now):
    """Design D29, reversal damping: the factor of the next update. Against the last update applied at the level (cosine below 0) it
    halves; otherwise it doubles back to at most 1. The first update of a level keeps the factor it is given."""
    if last is None:
        return factor
    norm = np.linalg.norm(now) * np.linalg.norm(last)
    if norm > 0.0 and float(now @ last) < 0.0:
        return factor * 0.5
    return min(1.0, factor * 2.0)


def same_pair_cost(X, P, pr, normal, weight):
    """Design D30: the pairs' cost with the returns placed at X (all points, in the order P was formed from), on the
    same pairs: the same patches (their points' centroid), normals and weights; at the X P was formed from it is the
    cost before the update. The normal is held as it was (an update turns it by hundredths of a degree)."""
    cnt = P["cnt"].astype(float)
    c = np.zeros((len(cnt), 3))
    for i in range(3):
        c[:, i] = np.bincount(P["group"], weights=X[:, i], minlength=len(cnt)) / cnt
    d =np.sum(normal * (c[pr["b"]] - c[pr["a"]]), axis=1)
    return float(np.sum(weight * d ** 2))


def stretch_reading(knots, travel, applied, rule):
    """Design D30: the moves a level applied over its last updates, per stretch of the walk (stretch_s, within a chain).
    applied (n updates, K, 6): translation [m], rotation [rad] per knot; a rotation counts as the length that makes
    settle_deg equal settle_m (as D29). Per knot the distance moved (the sum of its update lengths) and the net move
    (the length of their sum); a stretch is read at its knot that moved farthest: at rest where every update moved every
    knot of the stretch less than the settling limits, back and forth where the net move is below cycle_ratio of the
    distance moved, still moving otherwise. Only lengths in three dimensions: no axis of a passage, no pace.
    -> [dict(t0, t1, t, verdict, path_m, net_m, ratio, along_m, side_m, up_m, turn_deg, updates)]"""
    applied = np.asarray(applied, float)
    if applied.ndim != 3 or len(applied) == 0:
        return []
    scale = rule.settle_m / np.radians(rule.settle_deg)
    v = applied.copy()
    v[..., 3:] *= scale
    path = np.linalg.norm(v, axis=2).sum(axis=0)
    total = applied.sum(axis=0)
    net = np.linalg.norm(v.sum(axis=0), axis=1)
    peak = np.abs(v).max(axis=(0, 2))
    up = np.array([0.0, 0.0, 1.0])
    out = []
    key = np.floor(knots.time / rule.stretch_s + 1e-9).astype(np.int64)
    for ch in np.unique(knots.chain):
        for b in np.unique(key[knots.chain == ch]):
            m = np.flatnonzero((knots.chain == ch) & (key == b))
            q = int(m[np.argmax(path[m])])
            ratio = float(net[q] / path[q]) if path[q] > 0 else 1.0
            if peak[m].max() < rule.settle_m:
                verdict = "at rest"
            elif ratio < rule.cycle_ratio:
                verdict = "back and forth"
            else:
                verdict = "still moving"
            side = np.cross(up, travel[q])
            out.append(dict(t0=float(knots.time[m[0]]), t1=float(knots.time[m[-1]]), t=float(knots.time[q]), verdict=verdict,
                            path_m=float(path[q]), net_m=float(net[q]), ratio=ratio, along_m=float(total[q, :3] @ travel[q]),
                            side_m=float(total[q, :3] @ side), up_m=float(total[q, 2]),
                            turn_deg=float(np.degrees(np.linalg.norm(total[q, 3:]))), updates=len(applied)))
    return out


VERDICTS = ("at rest", "back and forth", "still moving")


def stretch_text(level, stretches, rule, top=3):
    if not stretches:
        return f"  level {level}, moves by stretch: NOT MEASURED (no update)"
    n = stretches[0]["updates"]
    parts = []
    for v in VERDICTS:
        s_ = [x for x in stretches if x["verdict"] == v]
        txt = f"{v} {len(s_)}"
        if s_ and v != "at rest":
            worst = sorted(s_, key=lambda x: -x["path_m"])[:top]
            txt += " (" + ", ".join(f"{x['t0']:.1f}-{x['t1'] + rule.knot_s:.1f} s moved {x['path_m'] * 100:.1f} cm, net {x['net_m'] * 100:.1f} cm: "
                                   f"along {x['along_m'] * 100:+.1f}, side {x['side_m'] * 100:+.1f}, up {x['up_m'] * 100:+.1f} cm, "
                                   f"turn {x['turn_deg']:.3f} deg" for x in worst) + ")"
        parts.append(txt)
    return (f"  level {level}, moves over its last {n} update{'s' if n != 1 else ''} by stretch of {rule.stretch_s:g} s "
            f"(at its knot that moved farthest): " + "; ".join(parts))


def update_text(upd):
    w = upd["wanted"]
    before = sum(v[0] for v in upd["cost"].values())
    after = sum(v[1] for v in upd["cost"].values())
    return ("    update wanted: along " + f"{w['along'][0] * 100:.1f} cm at {w['along'][1]:.1f} s, sideways {w['side'][0] * 100:.1f} cm at "
            f"{w['side'][1]:.1f} s, up {w['up'][0] * 100:.1f} cm at {w['up'][1]:.1f} s, turn {w['turn'][0]:.2f} deg at {w['turn'][1]:.1f} s; "
            f"{upd['over']} knots beyond the cap of {upd['cap_m'] * 100:.0f} cm / 3 deg, the update divided by {upd['scale']:.2f}"
            + (f" and taken x{upd['factor']:.3g} (it reverses the last)" if upd.get("factor", 1.0) < 1.0 else "") + "; largest: "
            + ", ".join(f"{t_:.1f} s x{r:.1f} ({what})" for t_, r, what in upd["top"])
            + f"\n    cost before {before:.6g}, predicted after the step {after:.6g} (" + ", ".join(
                f"{name} {b:.4g} -> {a:.4g}" for name, (b, a) in upd["cost"].items()) + ")")


def write_updates(path, updates):
    names = list(SOURCES)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        # design D30: the actual cost after the update: for the pairs on the same pairs, for the sources that follow from
        # the state alone their cost at the state after it, the last update of each level included (empty for the start's prior)
        w.writerow(["level", "iteration", "scale", "factor", "knots_over_cap", "cap_m"]
                   + [f"wanted_{k}_{x}" for k in ("along", "side", "up", "turn") for x in ("max", "t")]
                   + [f"cost_{n.replace(' ', '_').replace(chr(39), '')}_{x}" for n in names for x in ("before", "predicted", "after")]
                   + ["top"])
        for u_ in updates:
            row = [u_["level"], u_["iteration"], f"{u_['scale']:.4f}", f"{u_.get('factor', 1.0):.5g}", u_["over"], f"{u_['cap_m']:.3f}"]
            for k in ("along", "side", "up", "turn"):
                row += [f"{u_['wanted'][k][0]:.5f}", f"{u_['wanted'][k][1]:.2f}"]
            after = dict(u_.get("after") or {})
            if "pairs_after" in u_:
                after["pairs"] = u_["pairs_after"]
            for n in names:
                b, a = u_["cost"].get(n, (np.nan, np.nan))
                row += [f"{b:.6g}", f"{a:.6g}", f"{after[n]:.6g}" if n in after else ""]
            row.append("; ".join(f"{t_:.1f} s x{r:.2f} {what}" for t_, r, what in u_["top"]))
            w.writerow(row)


def step_limits(knots, with_gyro, rule):
    """Three sigmas of the step prior between neighbouring knots: of the translation in the directions it holds, of the
    rotation (the gyro's sigma over a knot interval, or the rotation's step prior without a gyro)."""
    rot = np.sqrt(np.radians(rule.gyro_arw_deg_sqrt_s) ** 2 * knots.ks + np.radians(rule.gyro_floor_deg) ** 2) if with_gyro \
        else np.radians(rule.step_sigma_deg)
    return 3.0 * rule.step_sigma_m, 3.0 * rot


def step_sizes(knots, theta, u, dirs):
    """Per knot interval of a chain: the change of the translation correction in the directions the step prior holds
    (vertical and sideways along a passage with stations, all three otherwise) and of the rotation (largest axis).
    dirs: the direction along the passage per knot (knot_directions), None without stations; an interval takes its first
    knot's."""
    q = np.flatnonzero(knots.next)
    du, dth = u[q + 1] - u[q], theta[q + 1] - theta[q]
    up = np.array([0.0, 0.0, 1.0])
    if dirs is None:
        tr = np.max(np.abs(du @ np.array([np.eye(3)[i] for i in range(3)]).T), axis=1)
    else:
        tr = np.zeros(len(q))
        pos = np.full(knots.K, -1)
        pos[q] = np.arange(len(q))
        for d, qg in direction_groups(dirs, q):
            tr[pos[qg]] = np.max(np.abs(du[pos[qg]] @ np.array([up, np.cross(up, d)]).T), axis=1)
    return q, tr, np.max(np.abs(dth), axis=1)


def step_ratio(knots, theta, u, dirs, with_gyro, rule):
    q, tr, rot = step_sizes(knots, theta, u, dirs)
    lt, lr = step_limits(knots, with_gyro, rule)
    out = np.zeros(knots.K)
    out[q] = np.maximum(tr / lt, rot / lr)
    return out


def jump_list(knots, theta, u, dirs, with_gyro, by_level, rule):
    """The changes of the correction between neighbouring knots beyond three sigmas of the step prior (design D16), with
    the level where each grew most and the share of the pairs at its two knots whose counterpart changed in that level.
    -> [dict(t, move_m, turn_deg, level, share)]"""
    q, tr, rot = step_sizes(knots, theta, u, dirs)
    lt, lr = step_limits(knots, with_gyro, rule)
    out = []
    for k in np.flatnonzero((tr > lt) | (rot > lr)):
        qq = int(q[k])
        growth = np.diff(np.r_[0.0, [lv["ratio"][qq] for lv in by_level]])
        li = int(np.argmax(growth))
        total, changed = by_level[li]["pairs"]
        n = total[qq] + total[qq + 1]
        out.append(dict(t=float(0.5 * (knots.time[qq] + knots.time[qq + 1])), move_m=float(tr[k]), turn_deg=float(np.degrees(rot[k])),
                        level=by_level[li]["level"], share=float((changed[qq] + changed[qq + 1]) / n) if n else np.nan))
    return out


def places_of(knots, inertial, gauge, rule):
    """The places whose sigma is reported: the knot nearest the middle of every sigma_bin_s of each chain, and the
    middle of every stop (a standing moment of at least still_min_s); each against the gauge and against the stop
    before it. -> [(knot, kind, knot of the stop before or the gauge)]"""
    stops = []
    if inertial is not None:
        for a, b in inertial.still:
            if b - a >= rule.still_min_s and knots.time[0] <= 0.5 * (a + b) <= knots.time[-1]:
                stops.append(int(np.argmin(np.abs(knots.time - 0.5 * (a + b)))))
    walk = []
    for c in np.unique(knots.chain):
        tq = knots.time[knots.chain == c]
        for t0 in np.arange(tq[0], tq[-1], rule.sigma_bin_s):
            walk.append(int(np.argmin(np.abs(knots.time - min(t0 + 0.5 * rule.sigma_bin_s, tq[-1])))))
    out = []
    for q, kind in sorted([(q, "stop") for q in set(stops)] + [(q, "walk") for q in set(walk) - set(stops)]):
        before = [s_ for s_ in stops if s_ < q]
        out.append((q, kind, before[-1] if before else gauge))
    return out


def place_sigmas(N, parts, knots, travel, path, places, gauge):
    """From the final normal equations of all knots together (the biases and the offset free): the sigma of the height
    and of the tilt (about the axis across the travel: what lies ahead rises; about the travel) of each place against
    the gauge and against the stop before it, with all sources and with each removed in turn (design D16). N: dense, or
    a SparseNormal (design D8).
    -> [dict(t, kind, path, ref_t, sigma {source or 'all': {'gauge' | 'stop': (height [m], pitch [deg], roll [deg])}})]"""
    if not places:
        return []
    up = np.array([0.0, 0.0, 1.0])
    sparse = isinstance(N, SparseNormal)
    n, m = N.n if sparse else N.shape[0], len(places)
    E = np.zeros((n, 6 * m))
    for i, (q, _, r) in enumerate(places):
        across = np.cross(up, travel[q])
        for j, ref in enumerate((gauge, r)):   # against the gauge knot, and against the stop before
            col = 6 * i + 3 * j
            for qq, sign in ((q, 1.0), (ref, -1.0)):
                E[6 * qq + 5, col] += sign
                E[6 * qq:6 * qq + 3, col + 1] += sign * across
                E[6 * qq:6 * qq + 3, col + 2] += sign * travel[q]
    out = [dict(t=float(knots.time[q]), kind=kind, path=float(path[q]), ref_t=float(knots.time[r]), sigma={}) for q, kind, r in places]
    for name in ("all",) + SOURCES:
        if name != "all" and (name not in parts or parts[name].nnz == 0):
            continue
        Nv = N if name == "all" else (N.less(parts[name]) if sparse else N - parts[name].toarray())
        try:
            X = Nv.solve(E) if sparse else np.linalg.solve(Nv, E)
            sd = np.sqrt(np.maximum(np.sum(E * X, axis=0), 0.0)).reshape(m, 2, 3)
        except np.linalg.LinAlgError:   # nothing else holds some motion: free
            sd = np.full((m, 2, 3), np.inf)
        if sparse:
            Nv.release()   # one factor alive at a time (the matrix with all sources is not solved again here)
        for i in range(m):
            out[i]["sigma"][name] = {ref: (float(sd[i, j, 0]), float(np.degrees(sd[i, j, 1])), float(np.degrees(sd[i, j, 2])))
                                     for j, ref in enumerate(("gauge", "stop"))}
        del Nv, X
    return out


class MemoryRefused(FitStopped):
    """The fit's tables for the pairs found would not fit in the free memory (design D8); nothing is written."""


def free_memory_bytes():
    """The machine's free physical memory [bytes], None where it cannot be read."""
    try:
        import kit_lib
        return float(kit_lib.free_memory_bytes())
    except Exception:
        return None


def free_commit_bytes():
    """The memory the machine can still commit (RAM and page file not yet committed) [bytes], None where it cannot be
    read (outside Windows)."""
    try:
        import ctypes
        import ctypes.wintypes as wt

        class Status(ctypes.Structure):
            _fields_ = [("dwLength", wt.DWORD), ("dwMemoryLoad", wt.DWORD)] + [(n, ctypes.c_ulonglong) for n in (
                "ullTotalPhys", "ullAvailPhys", "ullTotalPageFile", "ullAvailPageFile", "ullTotalVirtual", "ullAvailVirtual",
                "ullAvailExtendedVirtual")]
        st = Status()
        st.dwLength = ctypes.sizeof(st)
        if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st)):
            return None
        return float(st.ullAvailPageFile)
    except Exception:
        return None


PAIR_ROW_BYTES = 24 * 72    # a pair row in a chunk of Rows: 24 entries, each as columns, values, the buffers' copies and the
#                             sparse products (int64 and float64), about 72 bytes
PAIR_BYTES = 200            # a pair kept for the whole update (its indices, distance, normals, variance, weight)
NORMAL_COPIES = 4           # dense n x n matrices alive at once: the normal matrix, a source's dense part or the solve's
#                             factor, and at the end its inverse with the pairs' and the rest's parts
SUPERLU_BYTES_PER_ENTRY = 750   # design D8, above dense_max_unknowns: SuperLU reserves (commits) about this much per entry
#                                 of the matrix it factors, far more than its factor fills; measured 2026-12-05: 723 and 718
#                                 on recording 9's coarse and fine updates (6.1 and 7.6 GB for 9.0 M and 11.4 M entries), 734 on
#                                 a made-up matrix (27.2 GB for 39.8 M entries, of which 0.8 GB touched)
SPARSE_ENTRIES_PER_UNKNOWN = 2000   # the matrix's entries before it exists: recording 9 had 1429 (coarse) and 1811 (fine)
#                                     per unknown; one factor is alive at a time


def fit_memory(n_pairs, n_unknown, chunk=Rows.CHUNK, dense=True, entries=None, extra_copies=0):
    """Design D8: the size of what one update allocates for its pairs and unknowns. -> dict(pair_rows, pairs, normal,
    total, entries) [bytes]. dense False (above rule.dense_max_unknowns): `normal` is the SuperLU factor's reservation,
    SUPERLU_BYTES_PER_ENTRY times the matrix's entries (`entries`, else SPARSE_ENTRIES_PER_UNKNOWN per unknown).
    extra_copies: further dense n x n matrices (the probes' snapshot, ProbePoint.extra_copies), counted in `normal`."""
    rows_b = float(min(n_pairs, chunk)) * PAIR_ROW_BYTES
    pairs_b = float(n_pairs) * PAIR_BYTES
    if dense:
        entries, normal_b = None, float(NORMAL_COPIES) * 8.0 * float(n_unknown) ** 2
    else:
        entries = float(SPARSE_ENTRIES_PER_UNKNOWN * n_unknown if entries is None else entries)
        normal_b = SUPERLU_BYTES_PER_ENTRY * entries
    if extra_copies:
        normal_b += float(extra_copies) * 8.0 * float(n_unknown) ** 2
    return dict(pair_rows=rows_b, pairs=pairs_b, normal=normal_b, total=rows_b + pairs_b + normal_b, entries=entries)


def memory_guard(n_pairs, n_unknown, free_memory, force, where, log=print, dense=True, free_commit=None, entries=None, extra_copies=0):
    """Before the pair rows and the normal matrix are allocated: their size against the free memory; a stop with the
    numbers (MemoryRefused) unless forced. free_memory, free_commit: callables giving bytes or None (not read: that
    comparison is not made). Dense: everything against the free physical memory. Sparse (dense False): everything, the
    factor's reservation included, against the free commit, and everything but the reservation (which SuperLU mostly
    does not touch) against the free physical memory. extra_copies: as fit_memory."""
    need = fit_memory(n_pairs, n_unknown, dense=dense, entries=entries, extra_copies=extra_copies)
    free = free_memory() if free_memory is not None else None
    commit = free_commit() if (free_commit is not None and not dense) else None
    touched = need["total"] if dense else need["total"] - need["normal"]
    if (free is None or touched <= free) and (commit is None or need["total"] <= commit):
        return need
    gb = lambda v: f"{v / 2 ** 30:.2f}"
    matrix = (f"normal matrix and its copies {gb(need['normal'])} GB" if dense else
              f"the sparse factor's reservation {gb(need['normal'])} GB ({SUPERLU_BYTES_PER_ENTRY} bytes per entry of "
              f"{need['entries']:.0f} matrix entries)")
    text = (f"{where}: {n_pairs} pairs and {n_unknown} unknowns need about {gb(need['total'])} GB (pair rows "
            f"{gb(need['pair_rows'])}, pairs {gb(need['pairs'])}, {matrix}), "
            + ("unknown" if free is None else gb(free)) + " GB free"
            + ("" if dense else ", " + ("unknown" if commit is None else gb(commit)) + " GB free commit"))
    if force:
        log(f"  memory: {text}; going on (--force-memory)")
        return need
    raise MemoryRefused(text + " (--force-memory to go on)")


def start_key(pose):
    """A key of a start (its poses at full precision), so that a saved state names the start it belongs to."""
    import hashlib
    return hashlib.sha256(np.ascontiguousarray(np.asarray(pose, np.float64)).tobytes()).hexdigest()[:16]


def resume_names(resume, key, ranges, stretches):
    """Design D3: a saved state is continued only from the start, the range and the stretches it names. A state that
    names none (written before change passage-fit-portions) is refused: there is nothing to check it against (the
    user's decision, 2026-12-05)."""
    if any(k not in resume for k in ("start_key", "ranges", "stretches")):
        raise SystemExit(f"{resume.get('state_file', 'the state to resume')}: it names no start, range or stretches (written "
                         "before change passage-fit-portions), so there is nothing to check it against: refused. Run the fit "
                         "without --resume")
    if str(resume["start_key"]) != key:
        raise SystemExit(f"the state to resume belongs to another start (its key {resume['start_key']}, this start's {key})")
    theirs = [tuple(float(v) for v in r) for r in np.asarray(resume["ranges"], float).reshape(-1, 2)]
    if theirs != [tuple(float(v) for v in r) for r in ranges]:
        raise SystemExit(f"the state to resume has another range ({theirs}, here {list(ranges)})")
    if sorted(int(v) for v in resume["stretches"]) != sorted(int(v) for v in stretches):
        raise SystemExit(f"the state to resume has other stretches ({[int(v) for v in resume['stretches']]}, here {list(stretches)})")


def refuse_fit_arguments(ranges, rule, first_level, last_level):
    """What a fit cannot do, refused before any work (SystemExit): levels outside 1..len(LEVELS) or the last before the
    first, and end_handle_s > 0 with other than one range (design D3)."""
    if not 1 <= first_level <= len(LEVELS) or not 1 <= last_level <= len(LEVELS):
        raise SystemExit(f"the levels run from 1 to {len(LEVELS)}, not first {first_level}, last {last_level}")
    if last_level < first_level:
        raise SystemExit(f"the last level ({last_level}) is before the first ({first_level})")
    if rule.end_handle_s > 0 and len(ranges) != 1:
        raise SystemExit(f"end_handle_s > 0 needs one range, not {len(ranges)}")


# ---- the probe point (OpenSpec change per-term-probes, group 2) ---------------------------------------------------------------
# Each update hands the probes of tools/probes/ a read-only snapshot of its linear problem, split by source (design D1, D2):
# the pair classes, the gyro, the accelerometer, the stations and ties, the other priors, the start's prior and the stay
# (1e-3 on every unknown's diagonal), each with its normal matrix and gradient; the solved and the applied step with the cap's
# and the reversal damping's factors apart; the pairs of the probe range as row identities. The probes' rows go to
# probe_rows.csv (probe_lib's row form); the fit's numbers and every other file are the same with any probe on or off.
# term_share is the fit's built-in probe: revisit_terms.csv, with the code of before (design D7).
PROBE_SETTINGS = ("probes", "probe_range", "probe_stretch_s")
TERM_SHARE = "term_share"
STAY_SOURCE = "the stay"
PROBE_DENSE_COPIES = 15   # dense n x n matrices alive while the probes run: one per source (at most 11), their sum and its
#                           running total, the solve's copy, and the pairs probe's columns of the inverse


@dataclass(frozen=True)
class ProbeSettings:
    """--set probes=NAME,NAME probe_range=T0,T1 probe_stretch_s=S (design D4, D5). Not part of the Rule: the saved state's
    rule, and so every file of a fit, stays as without probes."""
    names: tuple = ()
    t_range: tuple = None
    stretch_s: float = 2.0


def split_probe_settings(entries):
    """--set entries -> (ProbeSettings, the entries for the Rule). Refused (SystemExit): a malformed value, a range whose
    end is before its start, a stretch length not above 0."""
    names, t_range, stretch_s, rest = (), None, 2.0, []
    for x in entries:
        k, _, v = x.partition("=")
        if k == "probes":
            names = tuple(n.strip() for n in v.split(",") if n.strip())
        elif k == "probe_range":
            try:
                a, b = (float(p) for p in v.split(","))
            except ValueError:
                raise SystemExit(f"probe_range={v}: give T0,T1 in seconds") from None
            if b < a:
                raise SystemExit(f"probe_range={v}: the end is before the start")
            t_range = (a, b)
        elif k == "probe_stretch_s":
            stretch_s = float(v)
            if not stretch_s > 0.0:
                raise SystemExit(f"probe_stretch_s={v}: must be above 0")
        else:
            rest.append(x)
    return ProbeSettings(names=names, t_range=t_range, stretch_s=stretch_s), rest


def rule_hash(rule):
    """The settings hash of the probe rows: the first 16 hex digits of the sha256 of the rule's repr."""
    import hashlib
    rule = rule if isinstance(rule, dict) else vars(rule)
    return hashlib.sha256(repr(rule).encode()).hexdigest()[:16]


def tools_commit():
    """The commit of the code that wrote the rows (git, in the tools' folder); 'not recorded' without git."""
    import subprocess
    try:
        r = subprocess.run(["git", "-C", str(Path(__file__).resolve().parent), "rev-parse", "--short=12", "HEAD"],
                           capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return "not recorded"
    return r.stdout.strip() if r.returncode == 0 and r.stdout.strip() else "not recorded"


def run_and_stage(folder):
    """The run and stage names of a fit's output folder, as term_probes.py's converter names an old revisit_terms.csv:
    the folder's parent and the folder (without the chain's temporary '.partial')."""
    folder = Path(folder)
    stage = folder.name[:-len(".partial")] if folder.name.endswith(".partial") else folder.name
    return folder.parent.name, stage


class UpdateAssembled(Exception):
    """A rebuilt update's snapshot is assembled and probed: the fit stops there (rebuild_probe_rows)."""


class _KeptProbe:
    """A stateful probe (a class Probe) of term_probes' registry with one instance for the whole round, so that it sees
    every update (term_probes.run_probes makes a new instance per call)."""

    def __init__(self, module):
        for k, v in vars(module).items():
            if not k.startswith("__") and k != "Probe":
                setattr(self, k, v)
        self._instance = module.Probe()

    def Probe(self):
        return self._instance


class _RowCapture:
    """Takes the rows pair_rows hands over, unsummed (a pair's own gradient)."""
    chunk = Rows.CHUNK

    def __init__(self):
        self.cols, self.vals, self.r, self.w = [], [], [], []

    def add(self, cols, vals, r, w):
        self.cols.append(np.atleast_2d(cols))
        self.vals.append(np.atleast_2d(vals))
        self.r.append(np.asarray(r, float))
        self.w.append(np.asarray(w, float))


def pair_class_parts(P, pr, knots, weight, normal, held, cls, n_unknown):
    """Per class of pair with pairs (PAIR_CLASSES), its own normal matrix (sparse) and gradient, from the pair rows of its
    pairs. Their sums are the pairs' (up to the order of the additions). -> [(class, name, normal, gradient)]"""
    out = []
    for c, name in enumerate(PAIR_CLASSES):
        m = cls == c
        if not m.any():
            continue
        rows = Rows(n_unknown)
        pair_rows(rows, P, {k: pr[k][m] for k in ("a", "b", "d")}, knots, weight[m], normal[m], held)
        Nc, gc = rows.normal(sparse=True)
        out.append((c, name, Nc, gc))
    return out


def pair_items(P, pr, knots, weight, normal, held, cls, t_range):
    """The pairs as row identities (design D1), per class: one item per end of a pair whose knot (the nearer of the two
    around the patch's time) lies in t_range (None: every end). id 'block:ix:iy:iz>block_b@a|b' (the earlier patch by its
    knot interval and voxel, the later one's knot interval, the end), partner the later patch's voxel 'ix:iy:iz', visits
    the two patches' times, surfaces the pair's normal, weight, support True (every pair kept has its plane confirmed by
    other views), gradient the pair's own -J^T w r (columns, values; read-only). -> {class: [probe_lib.Item]}"""
    import probe_lib as pl
    ends = {}
    for end, side in (("a", pr["a"]), ("b", pr["b"])):
        q0, q1, f = knots.weights(P["tm"][side])
        node = np.where(f < 0.5, q0, q1)
        inside = (q0 >= 0) & (q1 >= 0)
        if t_range is not None:
            tn = knots.time[np.clip(node, 0, knots.K - 1)]
            inside &= (tn >= t_range[0]) & (tn <= t_range[1])
        ends[end] = (node, inside)
    sel = np.flatnonzero(ends["a"][1] | ends["b"][1])
    out = {}
    if len(sel) == 0:
        return out
    cap = _RowCapture()
    pair_rows(cap, P, {k: pr[k][sel] for k in ("a", "b", "d")}, knots, weight[sel], normal[sel], held)
    cols, vals = np.vstack(cap.cols), np.vstack(cap.vals)
    g = -vals * (np.concatenate(cap.w) * np.concatenate(cap.r))[:, None]
    for k, i in enumerate(sel):
        a, b = int(pr["a"][i]), int(pr["b"][i])
        ia, ib = P["iv"][a], P["iv"][b]
        base = f"{int(P['block'][a])}:{ia[0]}:{ia[1]}:{ia[2]}>{int(P['block'][b])}"
        c_, v_ = cols[k].copy(), g[k].copy()
        c_.setflags(write=False)
        v_.setflags(write=False)
        for end in ("a", "b"):
            node, inside = ends[end]
            if not inside[i]:
                continue
            out.setdefault(int(cls[i]), []).append(pl.Item(
                id=f"{base}@{end}", gradient=(c_, v_), node=int(node[i]), partner=f"{ib[0]}:{ib[1]}:{ib[2]}",
                weight=float(weight[i]), visits=f"{P['tm'][a]:.3f}>{P['tm'][b]:.3f}",
                surfaces=f"{normal[i, 0]:+.4f}:{normal[i, 1]:+.4f}:{normal[i, 2]:+.4f}", support=True))
    return out


def update_step(delta, div, factor, K):
    """The applied step of an update: the knots' unknowns times factor / div (their own cap's divisor), the others times
    factor / the largest divisor, as the fit applies it."""
    take = factor / float(div.max())
    step = delta * take
    step[:6 * K] = (delta[:6 * K].reshape(K, 6) * (factor / div)[:, None]).ravel()
    return step


class ProbePoint:
    """The fit's probe point (change per-term-probes, design D1, D2, D4): per update a read-only snapshot of its linear
    problem for the probes of tools/probes/ (term_probes' registry), their rows kept in probe_lib's row form for
    probe_rows.csv. The run and stage name the fit (run_and_stage of its output folder); the rows of a first round that
    the free-space round fits again are relabelled '<stage>, before the free-space round' (next_round). With stop True
    (rebuild_probe_rows) the fit stops after the first update probed (UpdateAssembled). Unknown probe names stop here,
    before any work (term_probes.UnknownName)."""

    def __init__(self, settings, run, stage, recording, settings_hash, commit=None, probes_dir=None, log=print, stop=False):
        import probe_lib as pl
        import term_probes as tp
        self.settings = settings
        self.names = [n for n in settings.names if n != TERM_SHARE]
        self.term_share = TERM_SHARE in settings.names
        found = tp.find_probes(probes_dir)
        self.order = tp.probe_order(self.names, found)
        self.items = any(getattr(found[n], "MANY_ROWS", False) for n in self.order)
        self.run, self.stage, self.recording = run, stage, recording
        self.settings_hash, self.commit = settings_hash, commit or tools_commit()
        self.log, self.stop = log, stop
        self.rows = [pl.run_info_row("revisit_fit", run, self.settings_hash, self.commit, recording)] if self.names else []
        self.seconds, self.last, self._warned = 0.0, None, set()
        self._modules = found
        self._fresh()

    def _fresh(self):
        """Stateful probes start afresh (a new round of levels)."""
        self.found = {n: (_KeptProbe(m) if hasattr(m, "Probe") else m) for n, m in self._modules.items()}

    @property
    def snapshots(self):
        return bool(self.names)

    def extra_copies(self):
        """What the probes add to the memory guard's dense n x n matrices."""
        return PROBE_DENSE_COPIES if self.snapshots else 0

    def check_size(self, n_unknown, rule):
        if self.snapshots and n_unknown > rule.dense_max_unknowns:
            raise SystemExit(f"probes {', '.join(self.names)}: the snapshot holds every source's normal matrix dense "
                             f"({n_unknown} unknowns, {8.0 * n_unknown ** 2 / 2 ** 30:.2f} GB each), above dense_max_unknowns "
                             f"({rule.dense_max_unknowns}): refused")

    def _warn(self, text):
        if text not in self._warned:
            self._warned.add(text)
            self.log(f"  probes: {text}")

    def next_round(self):
        """The free-space round fits the levels again: the rows so far belong to the first round."""
        for r in self.rows:
            if r["stage"] == self.stage:
                r["stage"] = f"{self.stage}, before the free-space round"
        self._fresh()

    def snapshot(self, level, iteration, knots, travel, P, pr, weight, normal, held, cls, parts, grads, N, g, delta, div,
                 factor, bk, n_unknown, col_b, col_o, with_force, rule):
        """The update's snapshot (design D1). The sources' normal matrices are dense copies of the fit's sparse parts; N, g
        and the steps are the fit's own arrays behind read-only views."""
        import probe_lib as pl
        K = knots.K
        sources = []
        items = pair_items(P, pr, knots, weight, normal, held, cls, self.settings.t_range) if self.items else {}
        for c, name, Nc, gc in pair_class_parts(P, pr, knots, weight, normal, held, cls, n_unknown):
            sources.append(pl.Source(name, normal=Nc.toarray(), gradient=gc, items=items.get(c, [])))
        for name in SOURCES[1:]:
            if parts[name].nnz == 0 and not np.any(grads[name]):
                continue
            sources.append(pl.Source(name, normal=parts[name].toarray(), gradient=grads[name]))
        sources.append(pl.Source(STAY_SOURCE, normal=1e-3 * np.eye(n_unknown), gradient=np.zeros(n_unknown)))
        columns = []
        for q in range(K):
            columns += [pl.Column(kind, q) for kind in ("rx", "ry", "rz", "x", "y", "z")]
        if bk is not None:
            for b in range(bk.B):
                t0, t1 = float(bk.time[max(b - 1, 0)]), float(bk.time[min(b + 1, bk.B - 1)])
                columns += [pl.Column(kind, None, t0, t1) for kind in pl.BIAS]
        if with_force:
            columns += [pl.Column(kind) for kind in pl.OFFSET]
        if len(columns) != n_unknown:
            raise RuntimeError(f"the snapshot's layout has {len(columns)} columns, the update {n_unknown} unknowns")
        cap = np.full(n_unknown, 1.0 / float(div.max()))
        cap[:6 * K] = np.repeat(1.0 / div, 6)
        limits = [("cap" if rule.local_cap_s <= 0.0 else "knot_cap", cap)]
        if rule.reversal_damping:
            limits.append(("reversal_damping", np.full(n_unknown, float(factor))))
        return pl.Snapshot(producer="revisit_fit", run=self.run, settings_hash=self.settings_hash, commit=self.commit,
                           stage=self.stage, times=knots.time, travel=travel, columns=columns, sources=sources,
                           solved=delta, applied=update_step(delta, div, factor, K), limits=limits,
                           solve=dict(level=level, update=iteration), recording=self.recording,
                           normal=N, gradient=g, units={"bias": "rad/s", "offset": "m/s2"})

    def update(self, **ctx):
        """One update: its snapshot, the probes on it, their rows kept. In a rebuild (stop) the fit stops here."""
        import time
        import term_probes as tp
        started = time.perf_counter()
        snap = self.snapshot(**ctx)
        rows = tp.run_probes([snap], self.names, t_range=self.settings.t_range, stretch_s=self.settings.stretch_s,
                             warn=self._warn, probes=self.found)
        self.rows += [r for r in rows if r["probe"] != "run_info"]
        K = ctx["knots"].K
        x = np.asarray(ctx["delta"])[:6 * K].reshape(K, 6)
        self.last = dict(snapshot=snap, wanted=np.hstack([x[:, 3:], x[:, :3]]), level=ctx["level"], iteration=ctx["iteration"])
        self.seconds += time.perf_counter() - started
        if self.stop:
            raise UpdateAssembled()

    def write(self, folder):
        """probe_rows.csv in the folder (with probes on)."""
        import probe_lib as pl
        if not self.snapshots:
            return
        pl.write_rows(Path(folder) / "probe_rows.csv", self.rows)


def term_share(N, P, pr, knots, weight, normal, held, cls, n_unknown, grads, travel, rule, per_knot, take, level, iteration):
    """The fit's built-in probe term_share (change per-term-probes, design D7): each term's share of the solved move per
    stretch of the walk, for revisit_terms.csv (write_terms), with the code and the order of before."""
    gr = dict(zip(PAIR_CLASSES, pair_gradients(P, pr, knots, weight, normal, held, cls, n_unknown)))
    gr.update({name: grads[name] for name in SOURCES[1:]})
    st_, names_, values_, takes_ = term_reading(knots, travel, term_shares(N, gr), rule, per_knot)
    return dict(level=level, iteration=iteration, take=float(take), takes=takes_, stretches=st_, names=names_, values=values_)


# ---- the state exchange with dMapper's passage stage (change passage-fit-stage, task 5.4, design D8) ------------------------
# A plain binary file of named arrays, little-endian: b"DMPSTATE", uint32 version (1), uint32 count; per array uint32 name
# length, the name (UTF-8), one byte type ('d' float64, 'q' int64, 'i' int32, 'B' uint8), one byte ndim, ndim uint64 sizes,
# the values in C order. dMapper reads and writes the same form (src/infrastructure/passage_state_file.{h,cpp}).
STATE_MAGIC = b"DMPSTATE"
STATE_VERSION = 1
STATE_TYPES = {"d": np.dtype("<f8"), "q": np.dtype("<i8"), "i": np.dtype("<i4"), "B": np.dtype("u1")}


def write_state_file(path, arrays):
    """arrays {name: array of float64, int64, int32 or uint8} -> the file, the values exactly as given."""
    import struct
    codes = {v: k for k, v in STATE_TYPES.items()}
    with open(path, "wb") as f:
        f.write(STATE_MAGIC + struct.pack("<II", STATE_VERSION, len(arrays)))
        for name, a in arrays.items():
            a = np.asarray(a)
            dt = a.dtype.newbyteorder("<") if a.dtype.byteorder not in ("|",) else a.dtype
            if dt not in codes:
                raise ValueError(f"write_state_file: {name}: no type for {a.dtype}")
            key = name.encode()
            f.write(struct.pack("<I", len(key)) + key + codes[dt].encode() + struct.pack("<B", a.ndim)
                    + struct.pack(f"<{a.ndim}Q", *a.shape))
            f.write(np.ascontiguousarray(a, dtype=dt).tobytes())


def read_state_file(path):
    """The file -> {name: array} (the values as written)."""
    import struct
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != STATE_MAGIC:
        raise SystemExit(f"{path}: not a state file (no {STATE_MAGIC!r})")
    version, count = struct.unpack_from("<II", data, 8)
    if version != STATE_VERSION:
        raise SystemExit(f"{path}: state file version {version}, this reader knows {STATE_VERSION}")
    at, out = 16, {}
    for _ in range(count):
        (n,) = struct.unpack_from("<I", data, at)
        name = data[at + 4:at + 4 + n].decode()
        at += 4 + n
        dt = STATE_TYPES[chr(data[at])]
        nd = data[at + 1]
        shape = struct.unpack_from(f"<{nd}Q", data, at + 2)
        at += 2 + 8 * nd
        size = int(np.prod(shape, dtype=np.int64)) * dt.itemsize
        out[name] = np.frombuffer(data, dt, int(np.prod(shape, dtype=np.int64)), at).reshape(shape).copy()
        at += size
    return out


def _csr_arrays(prefix, M, n):
    """A sparse source matrix as CSR arrays (indptr, indices, data) under prefix_*."""
    import scipy.sparse as sp
    C = sp.csr_matrix(M) if M is not None else sp.csr_matrix((n, n))
    C.sum_duplicates()
    return {f"{prefix}_indptr": C.indptr.astype(np.int64), f"{prefix}_indices": C.indices.astype(np.int64),
            f"{prefix}_data": C.data.astype(np.float64)}


class UpdateExport:
    """--export-update L.I (repeatable) --export-dir FOLDER: while the fit runs, each named update is written to
    state_<L>.<I>.bin in the folder: the state it starts from (the start, the knots' corrections, the gyro bias, the offset,
    the level's reversal factor and last direction, the gauge), the inputs it is assembled from (the IMU at the nodes with
    the gyro as --settings scales it and `gyro_scale` that scale, the rests, the stations), its pairs (both patches' knot interval and voxel, the distance, the weight) and what it gives
    (each source's normal matrix, gradient and cost, the solved step, the cap's divisors, the factor, the applied step).
    Read-only: the fit's numbers and its files are the same with it or without it."""

    def __init__(self, folder, updates, log=print):
        self.folder, self.updates, self.log = Path(folder), set(updates), log
        self.written = []
        self.folder.mkdir(parents=True, exist_ok=True)

    def wants(self, level, iteration):
        return (level, iteration) in self.updates

    def write(self, level, iteration, seconds, **a):
        P, pr = a["P"], a["pr"]
        K, n = a["knots"].K, a["n_unknown"]
        inertial, along = a["inertial"], a["along"]
        cells = lambda g: np.column_stack([P["block"][g], P["iv"][g]]).astype(np.int32)   # noqa: E731
        out = dict(level=np.array([level], np.int64), iteration=np.array([iteration], np.int64), seconds=np.array([seconds]),
                   t=a["track"].t, base_pose=a["track"].pose, knot_ids=a["knots"].ids, knot_s=np.array([a["knots"].ks]),
                   ranges=np.array(a["ranges"], float).reshape(-1, 2), theta=a["theta"], u=a["u"],
                   bias=a["bias"].reshape(-1, 3), bias_t=np.zeros(0) if a["bk"] is None else a["bk"].time,
                   offset=a["offset"] if a["with_force"] else np.full(3, np.nan), gauge=np.array([a["gauge"]], np.int64),
                   factor_before=np.array([a["factor_before"]]),
                   last_dir=np.zeros(0) if a["last_dir"] is None else np.asarray(a["last_dir"], float),
                   local_cap_s=np.array([a["rule"].local_cap_s]), reversal_damping=np.array([int(a["rule"].reversal_damping)], np.int64),
                   n_unknown=np.array([n], np.int64), with_force=np.array([int(a["with_force"])], np.int64))
        if inertial is not None:
            # gyro_scale: the scale the gyro samples (and the rests' means, the bias's start) carry, as dMapper's load
            # applies it (change passage-fit-three-flaws, design D3); a state without it holds unscaled samples
            out.update(gyro_scale=np.ones(3) if inertial.gyro_scale is None else np.asarray(inertial.gyro_scale, float))
            out.update(gyro=inertial.gyro, acc=inertial.acc, unit=np.array([np.nan if inertial.unit is None else inertial.unit]),
                       bias0=np.asarray(a["bias0"], float), force=np.array([int(inertial.force)], np.int64),
                       still=np.array(inertial.still, float).reshape(-1, 2),
                       rests=np.array([[r[0], *r[1], r[2]] for r in inertial.rests], float).reshape(-1, 5), rw=np.asarray(a["rw"], float))
        if along is not None:
            out.update(along_t=along.t, along_sigma=along.sigma, along_all_t=along.all_t, along_all_sigma=along.all_sigma,
                       along_view_direction=np.zeros((0, 3)) if along.view_direction is None else along.view_direction,
                       along_direction=along.direction, directions=a["dk"],
                       stretches=np.array([[s_["number"], s_["t0"], s_["t1"], *s_["direction"]] for s_ in along.stretches], float).reshape(-1, 6))
        out.update(pair_a=cells(pr["a"]), pair_b=cells(pr["b"]), pair_d=pr["d"], pair_weight=a["weight"],
                   outside=np.zeros((0, 2), np.int64) if a["outside"] is None else np.asarray(a["outside"], np.int64))
        for i, name in enumerate(SOURCES):
            key = f"source{i}"
            out.update(_csr_arrays(key, a["parts"][name], n))
            out[f"{key}_gradient"] = np.asarray(a["grads"][name], float)
            out[f"{key}_cost"] = np.array([a["costs"][name]])
        out.update(delta=a["delta"], div=a["div"], factor=np.array([a["factor"]]), step=a["step"])
        path = self.folder / f"state_{level}.{iteration}.bin"
        write_state_file(path, out)
        self.written.append(path)
        self.log(f"    exported update {level}.{iteration} to {path} ({len(pr['a'])} pairs, {seconds:.1f} s)")


def fit(track, node, xyz, t, ranges, rule=Rule(), inertial=None, along=None, holds=(), gauge_t=None, log=print, free_space=True,
        keep_matches=False, resume=None, first_level=1, last_level=len(LEVELS), free_memory=free_memory_bytes, force_memory=False,
        free_commit=free_commit_bytes, probes=None, from_update=None, export=None):
    """The joint fit (see the module's text). -> dict(pose (all nodes, corrected inside the ranges, carried rigidly
    outside), knots, theta, u, bias, sigma, weak, levels, gauge, still, ends, base_pose (the start the correction is
    applied to, after the coarse ties), updates (what each update wanted and did, task 2.34c), and with keep_matches the
    last update's matches). resume: a saved state (load_state) to continue from: its start (base_pose, no coarse tie)
    and its corrections, bias and offset; the levels from first_level to last_level (1-based). free_memory, force_memory:
    the guard before each update's pair rows and normal matrix (design D8); free_commit: the commit still free, read
    above dense_max_unknowns, where the guard also runs before the factor with the matrix's own entries. probes: a
    ProbePoint (change per-term-probes): each update hands it a snapshot; it changes no result. from_update (only for
    rebuild_probe_rows): first_level starts at its update dict(iteration (0-based), factor, last_dir) instead of its first.
    Raises FitStopped (MemoryRefused); SystemExit for what refuse_fit_arguments refuses."""
    refuse_fit_arguments(ranges, rule, first_level, last_level)
    ties = []
    key = start_key(track.pose)
    numbers = [s_["number"] for s_ in along.stretches] if along is not None else []
    if resume is not None:
        resume_names(resume, key, ranges, numbers)
        if not np.array_equal(resume["t"], track.t):
            raise SystemExit("the state to resume has other node times than the start")
        track = Track(t=track.t, pose=resume["base_pose"].copy(), unix=track.unix, first=track.first, cap=track.cap)
        log(f"resumed from a saved state at level {first_level}: its start and corrections; no coarse tie")
    elif rule.tie_reach_m > 0:
        X0, S0 = place(track.pose, node, xyz)
        P0 = form_patches(X0, S0, t, rule)
        if holds:
            P0["ok"] = P0["ok"] & ~held_mask(P0, holds, rule)
        log("the coarse tie along the travel:")
        # the shape of the ground only: free space compares the views in three dimensions and needs the heights
        # right, which the start does not have (the free-space round follows the first fit)
        ties = along_ties(P0, track, ranges, rule, log)
        if ties:
            anchors = [] if along is None else along.t
            pose0, _ = apply_ties(track, ties, anchors, ranges)
            track = Track(t=track.t, pose=pose0, unix=track.unix, first=track.first, cap=track.cap)
            if along is not None:
                along = along_with_views(along, np.array([tie["t"] for tie in ties], float), np.full(len(ties), rule.tie_sigma_m))
    knots = Knots(ranges, rule.knot_s)
    K = knots.K
    dk = knot_directions(knots.time, along)   # the direction along the passage per knot (design D2)
    if along is not None and along.stretches:
        log("the direction along per stretch (design D2): " + "; ".join(
            f"stretch {s_['number']} {s_['t0']:.1f}-{s_['t1']:.1f} s {s_['direction'][0]:+.6f} {s_['direction'][1]:+.6f} (turned "
            f"{s_['turn_deg']:+.3f} deg with the start), {int(np.sum(np.all(dk == np.asarray(s_['direction']), axis=1)))} knots"
            for s_ in along.stretches))
    # the unknowns: per knot rotation and translation; the gyro bias per bias knot; the accelerometer offset
    with_force = inertial is not None and inertial.force and rule.force_window_s > 0
    bk = None
    if inertial is not None:
        rest_t = [r[0] for r in inertial.rests]
        bk = BiasKnots(min([knots.time[0]] + rest_t), max([knots.time[-1]] + rest_t), rule.bias_knot_s)
    B = 0 if bk is None else bk.B
    col_b, col_o = 6 * K, 6 * K + 3 * B
    n_unknown = col_o + (3 if with_force else 0)
    if probes is not None:
        probes.check_size(n_unknown, rule)
    theta, u = np.zeros((K, 3)), np.zeros((K, 3))
    if resume is not None:
        if not np.array_equal(resume["knot_ids"], knots.ids):
            raise SystemExit("the state to resume has other knots than these ranges and knot_s")
        theta, u = resume["theta"].copy(), resume["u"].copy()
    bias0 = np.zeros(3) if inertial is None or inertial.bias is None else np.asarray(inertial.bias, float)
    bias = np.tile(bias0, (B, 1))
    rw = None
    if inertial is not None:
        if inertial.rests:  # start from the rests' readings, linear between
            tr, br = np.array([r[0] for r in inertial.rests]), np.array([r[1] for r in inertial.rests])
            bias = np.column_stack([np.interp(bk.time, tr, br[:, c]) for c in range(3)])
        if resume is not None and len(resume["bias"]) == B:
            bias = resume["bias"].copy()
        rw = bias_walk(inertial, rule)
        log(f"gyro bias: {B} knots every {bk.time[1] - bk.time[0]:.1f} s, random walk " + " ".join(f"{v:.4f}" for v in np.degrees(rw))
            + " deg/s/sqrt(s); rests: " + (", ".join(f"{r[0]:.1f} s ({r[2]:.0f} s) " + " ".join(f"{v:+.3f}" for v in np.degrees(r[1])) + " deg/s"
                                                     for r in inertial.rests) or "none (the start value within "
                                           f"{rule.bias_sigma_deg_s} deg/s)"))
        log("accelerometer term: " + (f"windows of +-{rule.force_window_s:g} s, sigma {rule.force_sigma_mps2} m/s2, offset within "
                                      f"{rule.force_offset_sigma_mps2} m/s2" if with_force else
                                      "OFF (" + ("the time stamps failed the guard" if not inertial.force else "force_window_s 0")
                                      + "): the tilt between rests is carried by the gyro alone; roll and pitch fixed at the gauge"))
    offset = np.zeros(3)
    if resume is not None and with_force and np.all(np.isfinite(resume["offset"])):
        offset = resume["offset"].copy()
    if gauge_t is None:
        cand = [0.5 * (a + b) for a, b in (inertial.still if inertial is not None else []) if b - a >= rule.still_min_s
                and any(x <= 0.5 * (a + b) < y for x, y in ranges)]
        gauge_t = cand[0] if cand else knots.time[0]
    gauge = int(np.argmin(np.abs(knots.time - gauge_t)))
    log(f"fit: {K} knots every {rule.knot_s} s in {int(knots.chain[-1]) + 1} chain(s); gauge at {knots.time[gauge]:.1f} s"
        + (" (a still moment)" if inertial is not None and any(a <= knots.time[gauge] <= b for a, b in inertial.still) else "")
        + f"; stations: {0 if along is None else len(along.t)} views; withheld: {', '.join(f'{a:g}-{b:g} s' for a, b in holds) or 'none'}")
    levels, settled = [], []
    N = None
    # returns followed through the updates (design D16: how far they still move over the last four)
    sample = np.random.default_rng(0).choice(len(node), size=min(rule.returns_sample, len(node)), replace=False)
    sample = np.sort(sample[np.any([(t[sample] >= a) & (t[sample] < b) for a, b in ranges], axis=0)])
    placed = []
    by_level = []   # per level: the steps of the correction between neighbouring knots against their limit, and per knot
    #                 the pairs and the pairs whose counterpart changed during the level
    updates = []    # per update: what it wanted, how far it was scaled, the cost per source before and predicted after
    # design D30: per update every knot's wanted move (as solved) and applied move, (K, 6) each: translation, rotation;
    # the gyro bias (B, 3) and the accelerometer offset (3,) the update started from, float64 (nan offset without the term)
    moves = dict(level=[], iteration=[], wanted=[], applied=[], bias_before=[], offset_before=[])
    terms = []      # per update: each term's share of the solved move, per stretch of the walk (the term table)
    travel_k, _ = travel_of(track, knots.time)
    stay_sigma_k = stay_along_sigma(knots, along, rule) if rule.stay_from_stations else None
    if stay_sigma_k is not None:
        log(f"the start's prior along the stations: sigma {np.median(stay_sigma_k):.2f} m median, {stay_sigma_k.max():.2f} m largest "
            f"({int((stay_sigma_k > rule.stay_sigma_m).sum())} of {knots.K} knots above {rule.stay_sigma_m:g} m)")
    # design D6 (change passage-bridge-placed-first): the motion's plausibility on the start, then after each level
    start_reading = motion_reading(track, corrected(track, knots, theta, u, ranges), knots, ranges,
                                   offset if with_force else None, inertial, rule)
    log(reading_text("the start", start_reading))
    here = None     # the placement at the current corrections, made after an update (for its cost on the same pairs)

    def source_rows(pose):
        """The sources other than the pairs and the start's prior, each on its own rows (design D16 reports what each
        holds), at the current state and the placement pose. -> (rows per source, gyro residual max deg, accelerometer
        mismatch rms deg)"""
        src = {name: Rows(n_unknown) for name in SOURCES[1:-1]}
        gyro_max, force_deg = 0.0, np.nan
        if inertial is not None:
            gyro_max = gyro_rows(src["gyro"], track, knots, theta, bk, bias, inertial, rule, col_b)
            bias_rows(src["gyro"], bk, bias, bias0, inertial, rw, rule, col_b)
            if with_force:
                _, fr = force_rows(src["accelerometer"], track, pose, knots, ranges, offset, inertial, rule, col_o, theta)
                if len(fr):  # the horizontal mismatch as tilt, rms
                    force_deg = float(np.degrees(np.sqrt(np.mean(np.sum(fr[:, :2] ** 2, axis=1))) / GRAVITY))
        prior_rows(src["other priors"], knots, theta, u, along, gauge, inertial is not None, with_force, offset, rule, col_o,
                   stations=src["stations and ties"], accel=src["accelerometer"])
        return src, gyro_max, force_deg

    for li, (mult, gate) in enumerate(LEVELS):
        if li + 1 < first_level or li + 1 > last_level:
            continue
        voxel = mult * rule.voxel_m
        first = last = None
        done = False
        factor, last_dir = 1.0, None   # design D29: a reversing update is shortened; both start afresh on each level
        it_from = 0
        if from_update is not None and li + 1 == first_level:   # a rebuilt update: its level's factor and direction before it
            it_from, factor, last_dir = from_update["iteration"], from_update["factor"], from_update["last_dir"]
        level_from = len(moves["applied"])
        extra = 0 if probes is None else probes.extra_copies()
        for it in range(it_from, rule.max_iterations):
            exporting = export is not None and export.wants(li + 1, it + 1)
            if exporting:
                started, factor_before, last_dir_before = time.perf_counter(), factor, last_dir
            if here is None:
                pose = corrected(track, knots, theta, u, ranges)
                X, S = place(pose, node, xyz)
            else:
                pose, X, S = here
            P = form_patches(X, S, t, rule, voxel)
            use = np.ones(len(P["cnt"]), bool)
            if holds:
                use = ~held_mask(P, holds, rule)
                P["ok"] = P["ok"] & use
            outside = None
            if it == 0:
                # counterparts of another visit that lie outside the gate: at a coarse level the start is too far off
                # (stop); at a fine level they are what the fit could not bring together (reported)
                probe = find_pairs(P, rule, reach=rule.beyond_factor * gate, raw=True)
                if "b" in probe and len(probe["a"]):
                    sep, axis = class_counts(P, probe, probe["n"], track, rule)   # not confirmed yet: their own normal
                    outside = np.zeros((3, 2), int)
                    for ax in range(3):
                        m = (sep == 1) & (axis == ax)
                        if not m.any():
                            continue
                        nearest = np.full(len(P["cnt"]), np.inf)
                        np.minimum.at(nearest, probe["a"][m], np.abs(probe["d"][m]))
                        seen = np.isfinite(nearest)
                        outside[ax] = int((nearest[seen] <= gate).sum()), int((nearest[seen] > gate).sum())
                        if gate >= 1.0 and outside[ax, 1] >= max(rule.min_pairs, outside[ax, 0]):
                            raise FitStopped(f"level {li + 1} (voxel {voxel:g} m): {outside[ax, 1]} {AXES[ax]}-facing patches have their counterpart of "
                                             f"another visit only between {gate:g} and {rule.beyond_factor * gate:g} m away ({outside[ax, 0]} within): "
                                             f"the start is too far off")
                    log(f"  level {li + 1}: patches whose counterpart of another visit lies within / outside the gate of {gate:g} m: "
                        + ", ".join(f"{AXES[ax]} {outside[ax, 0]} / {outside[ax, 1]}" for ax in range(3)))
            pr = find_pairs(P, rule, reach=gate, raw=True)
            if "b" not in pr or len(pr["a"]) == 0:
                raise FitStopped(f"level {li + 1} (voxel {voxel:g} m, gate {gate:g} m): no pairs")
            # a pair counts only if other views of the earlier patch's visit confirm its plane (a sliver at the moving
            # edge of the view, or a surface glimpsed once, does not); its direction is then that plane's normal
            normal, nvar, confirmed = jacobian_normals(P, pr, use, rule)
            pr = {k: v[confirmed] for k, v in pr.items()}
            normal, nvar = normal[confirmed], nvar[confirmed]
            # one residual for choosing and fitting (design D16): the residual along the same normal as its derivative
            # (the pair's own and the confirmed one differ by up to 23 mm on single pairs), and the pair
            # passes the level's gates again with it
            gap = P["c"][pr["b"]] - P["c"][pr["a"]]
            pr["d"] = np.sum(normal * gap, axis=1)
            again = (np.abs(pr["d"]) <= gate) & (np.linalg.norm(gap - pr["d"][:, None] * normal, axis=1) <= rule.tangent_share * voxel)
            regated = int((~again).sum())
            pr = {k: v[again] for k, v in pr.items()}
            normal, nvar = normal[again], nvar[again]
            if len(pr["a"]) == 0:
                raise FitStopped(f"level {li + 1} (voxel {voxel:g} m, gate {gate:g} m): no pair whose plane other views confirm")
            # design D8: the pair rows and the normal matrix against the free memory, before they are allocated
            memory_guard(len(pr["a"]), n_unknown, free_memory, force_memory, f"level {li + 1} iteration {it + 1}", log,
                         dense=n_unknown <= rule.dense_max_unknowns, free_commit=free_commit, extra_copies=extra)
            last = (pair_keys(P, pr), P["tm"][pr["a"]], P["tm"][pr["b"]])
            if first is None:
                first = last
            sep, axis = class_counts(P, pr, normal, track, rule)
            counts = np.array([[int(((sep == s_) & (axis == ax)).sum()) for ax in range(3)] for s_ in range(2)])
            legs = leg_counts(P, pr, track, sep, rule)
            # weights: the patches' scatter with a floor, a cap of one per patch over its pairs, a robust kernel
            var = P["sn"][pr["a"]] ** 2 / P["cnt"][pr["a"]] + P["sn"][pr["b"]] ** 2 / P["cnt"][pr["b"]] + rule.pair_sigma_m ** 2
            uses = np.bincount(np.r_[pr["a"], pr["b"]], minlength=len(P["cnt"]))
            cap = 1.0 / np.maximum(uses[pr["a"]], uses[pr["b"]])
            # the kernel's width follows the level's gate (a distance up to the gate is what the level is for), and it
            # redescends: a far counterpart (another face one spacing on) loses its pull
            width = max(gate / 3.0, 3.0 * rule.pair_sigma_m)
            robust = 1.0 / (1.0 + (pr["d"] / width) ** 2) ** 2
            weight = cap * robust / var
            held = held_directions(P, pr, knots, weight, normal, nvar, rule)
            lidar = Rows(n_unknown)
            pair_rows(lidar, P, pr, knots, weight, normal, held)
            if keep_matches:   # design D25: the last update's matches, so its pair rows can be built again
                g_ = np.unique(np.r_[pr["a"], pr["b"]])
                re = np.full(len(P["cnt"]), -1, np.int64)
                re[g_] = np.arange(len(g_))
                matches = dict(c=P["c"][g_], sensor=P["sensor"][g_], tm=P["tm"][g_], a=re[pr["a"]], b=re[pr["b"]], d=pr["d"].copy(),
                               weight=weight.copy(), normal=normal.copy(), held_r=held[0], held_t=held[1])
            src, gyro_max, force_deg = source_rows(pose)
            parts, grads = {}, {}
            parts["pairs"], g = lidar.normal(sparse=True)
            grads["pairs"] = g
            costs = {"pairs": lidar.cost()}
            for name, rows_ in src.items():
                parts[name], gn = rows_.normal(sparse=True)
                grads[name], costs[name] = gn, rows_.cost()
                g = g + gn
            if updates and updates[-1].get("after") == {}:
                # design D30: these rows follow from the state alone, so their cost now is the last update's actual after
                updates[-1]["after"] = {name: costs[name] for name in src}
            # a small absolute "stay" on every step: a direction nothing holds has no gradient and must not move by
            # rounding; a damping relative to each unknown's own stiffness would make such a direction the cheap one
            # the start is believed within stay_sigma where nothing else holds a motion: a walk without a gauge (its own
            # chain) otherwise slid along a featureless passage on the pairs' noise
            # only in the motions the pairs do not hold at the knot (in the others it would pull a held correction back)
            parts["the start's prior"] = stay_matrix(held, K, n_unknown, rule, stay_sigma_k, dk)
            x_now = np.r_[np.hstack([theta, u]).ravel(), np.zeros(n_unknown - 6 * K)]
            grads["the start's prior"] = -(parts["the start's prior"] @ x_now)
            costs["the start's prior"] = float(x_now @ (parts["the start's prior"] @ x_now))
            g = g + grads["the start's prior"]
            if n_unknown <= rule.dense_max_unknowns:
                N = 1e-3 * np.eye(n_unknown)
                for part in parts.values():
                    N += part.toarray()
                delta = np.linalg.solve(N, g)
            else:   # design D8: sparse above the size
                N = SparseNormal.of_parts(parts, n_unknown)
                memory_guard(len(pr["a"]), n_unknown, free_memory, force_memory, f"level {li + 1} iteration {it + 1}, before "
                             "the sparse factor", log, dense=False, free_commit=free_commit, entries=N.N.nnz, extra_copies=extra)
                delta = N.solve(g)
                fill, nnz = N.fill()
                log(f"    sparse solve: {n_unknown} unknowns, the matrix {nnz} entries, its factor {fill} ({fill / nnz:.1f} times)")
            dth, du = delta[:6 * K].reshape(K, 6)[:, :3], delta[:6 * K].reshape(K, 6)[:, 3:]
            cap_m = max(gate / 3.0, 0.05)
            # no step beyond a third of the gate: one divisor for the whole update, or per knot (local_cap_s); the
            # unknowns that are not knots (gyro bias, offset) take the largest divisor, as before
            div = cap_scales(knots, du, dth, cap_m, rule)
            big = float(div.max())
            # design D29: the update after the cap, as one direction (rotations as the lengths that make settle_deg equal
            # settle_m), against the last one applied at this level
            direction = np.r_[(du / div[:, None]).ravel(), (dth / div[:, None]).ravel() * (rule.settle_m / np.radians(rule.settle_deg))]
            factor = step_factor(factor, last_dir, direction) if rule.reversal_damping else 1.0
            last_dir = direction
            take = factor / big
            per_knot = factor / div
            step = delta * take
            step[:6 * K] = (delta[:6 * K].reshape(K, 6) * per_knot[:, None]).ravel()
            if exporting:
                export.write(li + 1, it + 1, time.perf_counter() - started, track=track, knots=knots, ranges=ranges, theta=theta, u=u,
                             bias=bias, bk=bk, offset=offset, with_force=with_force, gauge=gauge, factor_before=factor_before,
                             last_dir=last_dir_before, rule=rule, n_unknown=n_unknown, inertial=inertial, bias0=bias0, rw=rw,
                             along=along, dk=dk, P=P, pr=pr, weight=weight, outside=outside, parts=parts, grads=grads, costs=costs,
                             delta=delta, div=div, factor=factor, step=step)
            wanted_m, wanted_deg = float(np.abs(du / div[:, None]).max()), float(np.degrees(np.abs(dth / div[:, None]).max()))
            upd = update_reading(knots, travel_k, du, dth, cap_m, big, parts, grads, costs, step)
            upd.update(level=li + 1, iteration=it + 1, factor=factor, after={})
            updates.append(upd)
            if rule.term_table or (probes is not None and probes.term_share):
                terms.append(term_share(N, P, pr, knots, weight, normal, held, pair_class(sep, axis), n_unknown, grads, travel_k, rule,
                                        per_knot, take, li + 1, it + 1))
            if probes is not None and probes.snapshots:
                probes.update(level=li + 1, iteration=it + 1, knots=knots, travel=travel_k, P=P, pr=pr, weight=weight, normal=normal,
                              held=held, cls=pair_class(sep, axis), parts=parts, grads=grads, N=N, g=g, delta=delta, div=div,
                              factor=factor, bk=bk, n_unknown=n_unknown, col_b=col_b, col_o=col_o, with_force=with_force, rule=rule)
            log(update_text(upd))
            moves["level"].append(li + 1)
            moves["iteration"].append(it + 1)
            moves["wanted"].append(np.hstack([du, dth]).astype(np.float32))
            dth, du = dth * per_knot[:, None], du * per_knot[:, None]
            moves["applied"].append(np.hstack([du, dth]).astype(np.float32))
            moves["bias_before"].append(bias.copy())
            moves["offset_before"].append(offset.copy() if with_force else np.full(3, np.nan))
            theta = rot_log(rot_exp(dth) @ rot_exp(theta))
            u = u + du
            if B:
                bias = bias + delta[col_b:col_o].reshape(B, 3) * take
            if with_force:
                offset = offset + delta[col_o:col_o + 3] * take
            pose_now = corrected(track, knots, theta, u, ranges)
            here = (pose_now, *place(pose_now, node, xyz))
            # design D30: the update's actual effect on its own pairs (the same patches, normals and weights)
            upd["pairs_after"] = same_pair_cost(here[1], P, pr, normal, weight)
            b_, p_ = upd["cost"]["pairs"]
            log(f"    pairs on the same matches: before {b_:.6g}, predicted {p_:.6g}, after {upd['pairs_after']:.6g}"
                + (f" ({(b_ - upd['pairs_after']) / (b_ - p_) * 100:.0f} % of the predicted drop)" if b_ - p_ > 0 else ""))
            placed.append(place(pose_now, node[sample], xyz[sample])[0])
            placed = placed[-5:]
            stat = dict(level=li + 1, voxel=voxel, gate=gate, iteration=it + 1, pairs=len(pr["d"]), counts=counts, outside=outside,
                        median=float(np.median(np.abs(pr["d"]))), p90=float(np.percentile(np.abs(pr["d"]), 90)),
                        step_m=float(np.abs(du).max()), step_deg=float(np.degrees(np.abs(dth).max())), wanted_m=wanted_m,
                        wanted_deg=wanted_deg, factor=factor, gyro_deg=gyro_max,
                        force_deg=force_deg, regated=regated, legs=legs)
            levels.append(stat)
            log(f"  level {li + 1} (voxel {voxel:g} m, gate {gate:g} m) iteration {it + 1}: {len(pr['d'])} pairs (between visits: vertical {counts[1, 0]}, "
                f"along {counts[1, 1]}, sideways {counts[1, 2]}; {regated} fail the gates along the confirmed normal), distance median "
                f"{stat['median'] * 100:.1f} cm p90 {stat['p90'] * 100:.1f} cm; "
                f"step {stat['step_m'] * 100:.1f} cm {stat['step_deg']:.2f} deg" + (f"; gyro residual max {gyro_max:.2f} deg" if inertial is not None else "")
                + (f"; accelerometer mismatch rms {force_deg:.2f} deg, offset {offset[0]:+.3f} {offset[1]:+.3f} {offset[2]:+.3f} m/s2"
                   if np.isfinite(force_deg) else ""))
            if stat["step_m"] < rule.settle_m and stat["step_deg"] < rule.settle_deg:
                done = True
                break
        if updates and updates[-1].get("after") == {}:
            # design D30, master review R4: the level's last update has no next iteration to read its actual after from
            updates[-1]["after"] = {name: rows_.cost() for name, rows_ in source_rows(here[0])[0].items()}
        # design D29: a level the factor brought under the limits while its update still wanted more is settled by damping
        damped = done and (stat["wanted_m"] >= rule.settle_m or stat["wanted_deg"] >= rule.settle_deg)
        stretches = stretch_reading(knots, travel_k, np.array(moves["applied"][level_from:][-rule.stretch_updates:]), rule)
        settled.append(dict(level=li + 1, iterations=it + 1, settled=done, damped=damped, step_m=stat["step_m"], step_deg=stat["step_deg"],
                            wanted_m=stat["wanted_m"], wanted_deg=stat["wanted_deg"], factor=stat["factor"], stretches=stretches,
                            reading=motion_reading(track, corrected(track, knots, theta, u, ranges), knots, ranges,
                                                   offset if with_force else None, inertial, rule)))
        log(stretch_text(li + 1, stretches, rule))
        log(reading_text(f"level {li + 1}", settled[-1]["reading"]))
        log(f"  level {li + 1}, pairs of another visit at its last update: "
            + "; ".join(f"{name} leg{'s' if name == 'opposite' else ''} {v[0]} on {v[1]} patches, {v[2]} voxels, {v[3]} views of {rule.region_s:g} s"
                        for name, v in stat["legs"].items()))
        if not done:
            log(f"  level {li + 1} NOT SETTLED after {it + 1} iterations: the last update {stat['step_m'] * 100:.2f} cm {stat['step_deg']:.3f} deg "
                f"(wanted {stat['wanted_m'] * 100:.2f} cm {stat['wanted_deg']:.3f} deg, factor {stat['factor']:.3g}; "
                f"settled: under {rule.settle_m * 100:g} cm and {rule.settle_deg:g} deg)")
        elif damped:
            log(f"  level {li + 1} settled BY DAMPING after {it + 1} iterations: the last update {stat['step_m'] * 100:.2f} cm "
                f"{stat['step_deg']:.3f} deg, wanted {stat['wanted_m'] * 100:.2f} cm {stat['wanted_deg']:.3f} deg (factor {stat['factor']:.3g})")
        by_level.append(dict(level=li + 1, ratio=step_ratio(knots, theta, u, dk, inertial is not None, rule), pairs=counterpart_changes(first, last, knots)))
    # what the fit knows: sigmas from the inverse of the normal matrix, and where the pairs hold less than the rest
    dense = not isinstance(N, SparseNormal)
    if dense:
        cov = np.linalg.inv(N)
        NL = parts["pairs"].toarray()
        NR = N - NL
    else:   # design D8: only the knots' diagonal blocks, of the inverse by solves
        cov = N.inverse_blocks(K)
        NL = diagonal_blocks(parts["pairs"], K)
        NR = diagonal_blocks(N.N, K) - NL
    travel, path = travel_of(track, knots.time)
    up = np.array([0.0, 0.0, 1.0])
    sigma, weak = np.zeros((K, 6)), np.zeros((K, 6), bool)
    for qk in range(K):
        axes = np.array([up, travel[qk], np.cross(up, travel[qk])])
        C, L, R, at = (cov, NL, NR, 6 * qk) if dense else (cov[qk], NL[qk], NR[qk], 0)
        for block, off in ((0, 3), (3, 0)):  # translation along the axes, rotation about them
            sl = slice(at + off, at + off + 3)
            for c in range(3):
                e = axes[c]
                sigma[qk, block + c] = np.sqrt(max(e @ C[sl, sl] @ e, 0.0))
                weak[qk, block + c] = (e @ L[sl, sl] @ e) < rule.weak_ratio * (e @ R[sl, sl] @ e)
    del cov, NL, NR, C, L, R
    pose, pieces = written_pose(track, corrected(track, knots, theta, u, ranges), knots, ranges, rule, log)
    ends = end_steps(track, pose, knots, ranges)
    still = np.array([any(a <= x <= b for a, b in inertial.still) for x in knots.time]) if inertial is not None else np.zeros(K, bool)
    moved = np.linalg.norm(placed[-1] - placed[0], axis=1) if len(placed) >= 5 and len(sample) else None
    places = places_of(knots, inertial, gauge, rule)
    res = dict(pose=pose, knots=knots, theta=theta, u=u, bias=bias, bias_t=None if bk is None else bk.time, rw=rw,
               offset=offset if with_force else None, rests=[] if inertial is None else inertial.rests, sigma=sigma, weak=weak,
               levels=levels, gauge=gauge, still=still, travel=travel, path=path, ties=ties, settled=settled, start_reading=start_reading,
               returns_moved=None if moved is None else (float(moved.max()), float(np.percentile(moved, 90)), len(moved)),
               jumps=jump_list(knots, theta, u, dk, inertial is not None, by_level, rule),
               places=place_sigmas(N, parts, knots, travel, path, places, gauge),
               ends=ends, base_pose=track.pose.copy(), ranges=[tuple(r) for r in ranges], rule=vars(rule).copy(), updates=updates,
               moves=moves, terms=terms, matches=matches if keep_matches else None, pairs_normal=parts["pairs"] if keep_matches else None,
               pieces=pieces, start_key=key, stretches=numbers, directions=dk,
               stretch_list=[] if along is None else list(along.stretches))
    if not (free_space and rule.free_space_round and rule.tie_reach_m > 0):
        return res
    # the free-space round (design D11): on the fitted trajectory, ties from what one view saw through and another
    # filled; if any moves a view by more than a slide step, the levels run again from the fitted trajectory
    fitted = Track(t=track.t, pose=pose, unix=track.unix, first=track.first, cap=track.cap)
    X1, S1 = place(pose, node, xyz)
    P1 = form_patches(X1, S1, t, rule)
    if holds:
        P1["ok"] = P1["ok"] & ~held_mask(P1, holds, rule)
    log("the free-space round, on the fitted trajectory:")
    more = [tie for tie in along_ties(P1, fitted, ranges, rule, log, pts=(X1, S1, t)) if abs(tie["slide"]) > rule.tie_slide_m]
    if not more:
        log("  nothing to move: the first fit stands")
        return res
    anchors = list([] if along is None else along.t) + [tie["t"] for tie in ties]
    pose1, _ = apply_ties(fitted, more, anchors, ranges)
    start1 = Track(t=track.t, pose=pose1, unix=track.unix, first=track.first, cap=track.cap)
    along1 = along
    if along is not None:
        along1 = along_with_views(along, np.array([tie["t"] for tie in more], float), np.full(len(more), rule.tie_sigma_m))
    log("the levels again, from the fitted trajectory with the free-space ties:")
    if probes is not None:
        probes.next_round()
    res2 = fit(start1, node, xyz, t, ranges, replace(rule, tie_reach_m=0.0), inertial, along1, holds, gauge_t, log, free_space=False,
               keep_matches=keep_matches, last_level=last_level, free_memory=free_memory, force_memory=force_memory,
               free_commit=free_commit, probes=probes)
    res2["ties"] = ties + more
    res2["start_key"] = key   # the state names the start this fit was given
    # the correction against the original start, for the knot table
    return res2


def write_fit(folder, track, res, probes=None):
    """The trajectory folder, revisit_fit.csv (knots), revisit_pairs.csv (levels), revisit_updates.csv (task 2.34c), and
    revisit_stretches.csv and revisit_moves.npz (design D30); with probes (a ProbePoint with probes on) probe_rows.csv."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    if probes is not None:
        probes.write(folder)

    class _D:
        cap = track.cap
    if track.cap is not None:
        ft.write_trajectory(_D, res["pose"], folder / "trajectory")
    kn, up = res["knots"], np.array([0.0, 0.0, 1.0])
    with open(folder / "revisit_fit.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "chain", "gauge", "still", "path_m"] + [f"move_{a}_m" for a in AXES] + [f"turn_about_{a}_deg" for a in AXES]
                   + [f"sigma_{a}_m" for a in AXES] + [f"sigma_about_{a}_deg" for a in AXES] + [f"prior_holds_{a}" for a in AXES]
                   + [f"prior_holds_about_{a}" for a in AXES])
        node = np.clip(np.searchsorted(track.t, kn.time), 0, len(track.t) - 1)
        moved = res["pose"][node, :3, 3] - track.pose[node, :3, 3]   # the total against this start, through every round
        turned = rot_log(res["pose"][node, :3, :3] @ np.transpose(track.pose[node, :3, :3], (0, 2, 1)))
        for q in range(kn.K):
            axes = np.array([up, res["travel"][q], np.cross(up, res["travel"][q])])
            w.writerow([f"{kn.time[q]:.2f}", int(kn.chain[q]), int(q == res["gauge"]), int(res["still"][q]), f"{res['path'][q]:.2f}"]
                       + [f"{v:.4f}" for v in axes @ moved[q]] + [f"{v:.4f}" for v in np.degrees(axes @ turned[q])]
                       + [f"{v:.4f}" for v in res["sigma"][q, :3]] + [f"{v:.4f}" for v in np.degrees(res["sigma"][q, 3:])]
                       + [int(v) for v in res["weak"][q]])
    with open(folder / "revisit_pairs.csv", "w", newline="") as f:
        w = csv.writer(f)
        legs = [f"{leg}_leg_{what}" for leg in ("same", "opposite") for what in ("pairs", "patches", "voxels", "views")]
        w.writerow(["level", "voxel_m", "gate_m", "iteration", "pairs"] + [f"{s_.replace(' ', '_')}_{a}" for s_ in SEPARATIONS for a in AXES]
                   + ["median_m", "p90_m", "step_m", "step_deg", "gyro_residual_max_deg", "accelerometer_mismatch_rms_deg"] + legs)
        for s_ in res["levels"]:
            w.writerow([s_["level"], s_["voxel"], s_["gate"], s_["iteration"], s_["pairs"]] + s_["counts"].ravel().tolist()
                       + [f"{s_[k]:.4f}" for k in ("median", "p90", "step_m", "step_deg", "gyro_deg", "force_deg")]
                       + [v for leg in ("same", "opposite") for v in s_["legs"][leg]])
    with open(folder / "revisit_levels.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["level", "iterations", "settled", "by_damping", "last_step_m", "last_step_deg", "last_wanted_m", "last_wanted_deg",
                    "last_factor", "stretch_updates"] + [f"stretches_{v.replace(' ', '_')}" for v in VERDICTS]
                   + [f"reading_{k}" for k in READING])
        for s_ in res["settled"]:
            st = s_.get("stretches", [])
            w.writerow([s_["level"], s_["iterations"], int(s_["settled"]), int(s_["damped"]), f"{s_['step_m']:.5f}", f"{s_['step_deg']:.5f}",
                        f"{s_['wanted_m']:.5f}", f"{s_['wanted_deg']:.5f}", f"{s_['factor']:.5g}", st[0]["updates"] if st else 0]
                       + [sum(x["verdict"] == v for x in st) for v in VERDICTS]
                       + [f"{s_['reading'][k]:.4f}" if "reading" in s_ else "" for k in READING])
    with open(folder / "revisit_stretches.csv", "w", newline="") as f:   # design D30
        w = csv.writer(f)
        w.writerow(["level", "t0", "t1", "t_farthest", "verdict", "moved_m", "net_m", "net_share", "net_along_m", "net_side_m", "net_up_m",
                    "net_turn_deg", "updates"])
        for s_ in res["settled"]:
            for x in s_.get("stretches", []):
                w.writerow([s_["level"], f"{x['t0']:.2f}", f"{x['t1'] + kn.ks:.2f}", f"{x['t']:.2f}", x["verdict"], f"{x['path_m']:.5f}",
                            f"{x['net_m']:.5f}", f"{x['ratio']:.3f}", f"{x['along_m']:.5f}", f"{x['side_m']:.5f}", f"{x['up_m']:.5f}",
                            f"{x['turn_deg']:.5f}", x["updates"]])
    mv = res.get("moves")
    if mv and mv["applied"]:   # design D30: every knot's wanted and applied move per update, (updates, K, 6): m and rad
        # per update the gyro bias on its knots (updates, B, 3) [rad/s] and the offset (updates, 3) [m/s2] it started
        # from, float64: a past update is assembled again from them exactly (B = 0 without the gyro, nan without the
        # accelerometer term)
        np.savez_compressed(folder / "revisit_moves.npz", t=kn.time, chain=kn.chain, travel=res["travel"],
                            level=np.array(mv["level"]), iteration=np.array(mv["iteration"]), wanted=np.array(mv["wanted"]),
                            applied=np.array(mv["applied"]), bias_before=np.array(mv["bias_before"], dtype=np.float64),
                            offset_before=np.array(mv["offset_before"], dtype=np.float64))
    with open(folder / "revisit_jumps.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "move_m", "turn_deg", "level", "share_changed"])
        for j in res["jumps"]:
            w.writerow([f"{j['t']:.2f}", f"{j['move_m']:.4f}", f"{j['turn_deg']:.4f}", j["level"], f"{j['share']:.3f}"])
    with open(folder / "revisit_sigma.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "kind", "path_m", "ref_t", "source_removed", "against", "sigma_height_m", "sigma_tilt_deg", "sigma_roll_deg"])
        for pl in res["places"]:
            for name, by in pl["sigma"].items():
                for ref, (h, pt, rl) in by.items():
                    w.writerow([f"{pl['t']:.2f}", pl["kind"], f"{pl['path']:.2f}", f"{pl['ref_t']:.2f}" if ref == "stop" else f"{kn.time[res['gauge']]:.2f}",
                                "none" if name == "all" else name, ref, f"{h:.5f}", f"{pt:.5f}", f"{rl:.5f}"])
    if res["rule"].get("end_handle_s", 0.0) > 0:   # design D3 (header only where no node lies beyond the range)
        write_pieces(folder / "revisit_pieces.csv", res["pieces"])
    write_updates(folder / "revisit_updates.csv", res.get("updates", []))
    if res.get("terms"):
        write_terms(folder / "revisit_terms.csv", res["terms"])
    save_state(folder / "revisit_state.npz", track, res)
    if res["bias_t"] is not None:
        with open(folder / "revisit_bias.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "bias_x_deg_s", "bias_y_deg_s", "bias_z_deg_s"])
            for tb, b in zip(res["bias_t"], np.degrees(res["bias"])):
                w.writerow([f"{tb:.2f}"] + [f"{v:.5f}" for v in b])


def save_state(path, track, res):
    """Design D25: the state of a fit in full, at full precision: the start the correction applies to, the knots, the
    correction, the gyro bias on its knots, the accelerometer offset, the gauge, the ranges, the rule, and the last
    update's matches when they were kept (m_*). load_state and state_pose build the trajectory again from it."""
    kn = res["knots"]
    out = dict(t=track.t, base_pose=res["base_pose"], pose=res["pose"], knot_ids=kn.ids, knot_s=kn.ks, theta=res["theta"], u=res["u"],
               bias=res["bias"] if res["bias"] is not None else np.zeros((0, 3)),
               bias_t=res["bias_t"] if res["bias_t"] is not None else np.zeros(0),
               offset=res["offset"] if res["offset"] is not None else np.full(3, np.nan), gauge=res["gauge"],
               ranges=np.array(res["ranges"], float), rule=np.array(repr(res["rule"])),
               # change passage-fit-portions, design D3: the start, range and stretches the state belongs to, and the carry
               start_key=np.array(res["start_key"]), stretches=np.array(res["stretches"], np.int64),
               end_handle_s=float(res["rule"]["end_handle_s"]))
    if res.get("matches") is not None:
        out.update({f"m_{k}": v for k, v in res["matches"].items()})
    np.savez_compressed(path, **out)


def load_state(path):
    """A saved state: revisit_state.npz, or a state file (write_state_file's form) dMapper's passage stage wrote in
    save_state's names (its start's key is computed from its base_pose, as save_state's from the start)."""
    if Path(path).suffix == ".bin":
        z = read_state_file(path)
        missing = [k for k in ("t", "base_pose", "knot_ids", "knot_s", "theta", "u", "bias", "offset", "ranges", "stretches") if k not in z]
        if missing:
            raise SystemExit(f"{path}: not a fit's state (no {', '.join(missing)})")
        z["knot_s"] = np.float64(z["knot_s"][0])
        z["start_key"] = np.array(start_key(z["base_pose"]))
        return dict(z, state_file=str(path))
    with np.load(path, allow_pickle=False) as z:
        return dict({k: z[k] for k in z.files}, state_file=str(path))


def state_pose(state):
    """The written trajectory built again from a saved state."""
    ranges = [tuple(r) for r in state["ranges"]]
    knots = Knots(ranges, float(state["knot_s"]))
    assert np.array_equal(knots.ids, state["knot_ids"]), "the knots of the state differ from those of its ranges"
    track = Track(t=state["t"], pose=state["base_pose"], unix=state["t"] * 1e9, first=np.array([0, len(state["t"])]))
    rule = replace(Rule(), end_handle_s=float(state["end_handle_s"]) if "end_handle_s" in state else 0.0)
    return written_pose(track, corrected(track, knots, state["theta"], state["u"], ranges), knots, ranges, rule, log=lambda *a: None)[0]


def rule_of_state(state):
    """The Rule a saved state was fitted with (its repr, read back)."""
    import ast
    return Rule(**ast.literal_eval(str(state["rule"])))


def saved_update_index(moves, level, iteration):
    """The position of update `level`.`iteration` in a stage's revisit_moves.npz; SystemExit naming the updates it has."""
    hit = np.flatnonzero((moves["level"] == level) & (moves["iteration"] == iteration))
    if len(hit) != 1:
        have = ", ".join(f"{int(a)}.{int(b)}" for a, b in zip(moves["level"], moves["iteration"]))
        raise SystemExit(f"no update {level}.{iteration} in the saved moves (they hold {have})")
    return int(hit[0])


def state_before_update(state, moves, j):
    """The corrections before the update at position j: the stage's final ones with the applied moves of update j and
    of every later one taken back, latest first (R_before = Exp(-dtheta) R_after, u_before = u_after - du). The moves are
    saved as float32: the corrections are rebuilt to that precision. -> (theta (K, 3), u (K, 3))"""
    theta, u = np.asarray(state["theta"], float).copy(), np.asarray(state["u"], float).copy()
    for k in range(len(moves["applied"]) - 1, j - 1, -1):
        A = np.asarray(moves["applied"][k], float)
        u = u - A[:, :3]
        theta = rot_log(rot_exp(-A[:, 3:]) @ rot_exp(theta))
    return theta, u


def level_before_update(knots, moves, j, rule):
    """What update j's level carried into it (design D29): the reversal damping's factor and the last update's direction,
    rebuilt from the level's earlier wanted moves in this stage (each one's cap divisor by cap_scales, the factor by
    step_factor from 1 at the level's first update). None for a level's first update. Each earlier update's saved applied
    move must be its wanted one times factor / divisor (float32 precision), else SystemExit."""
    L, I = int(moves["level"][j]), int(moves["iteration"][j])
    if I == 1:
        return None
    earlier = [k for k in range(len(moves["level"])) if int(moves["level"][k]) == L and int(moves["iteration"][k]) < I]
    if [int(moves["iteration"][k]) for k in earlier] != list(range(1, I)):
        raise SystemExit(f"the saved moves of level {L} do not hold its updates 1 to {I - 1} in order")
    cap_m = max(LEVELS[L - 1][1] / 3.0, 0.05)
    scale = rule.settle_m / np.radians(rule.settle_deg)
    factor, last = 1.0, None
    for k in earlier:
        W = np.asarray(moves["wanted"][k], float)
        du, dth = W[:, :3], W[:, 3:]
        div = cap_scales(knots, du, dth, cap_m, rule)
        direction = np.r_[(du / div[:, None]).ravel(), (dth / div[:, None]).ravel() * scale]
        factor = step_factor(factor, last, direction) if rule.reversal_damping else 1.0
        last = direction
        A = np.asarray(moves["applied"][k], float)
        if not np.allclose(A, W * (factor / div)[:, None], rtol=1e-5, atol=1e-12):
            raise SystemExit(f"update {L}.{int(moves['iteration'][k])}: its saved applied move is not its wanted move times the "
                             f"factor {factor:g} over its cap's divisor as rebuilt: the reversal rule cannot be followed")
    return dict(iteration=I - 1, factor=factor, last_dir=last)


def rebuild_probe_rows(folder, track, node, xyz, t, inertial, along, holds, updates, point, log=print, force_memory=False):
    """Probes from a saved run (change per-term-probes, design D4): each update `level`.`iteration` of `updates` is
    assembled again from the stage's revisit_state.npz and revisit_moves.npz, and its snapshot probed; nothing is fitted.
    The fit itself assembles it: it starts at that update's level, from the corrections before it (state_before_update),
    with the level's reversal factor and last direction (level_before_update), and stops once the probes ran
    (point.stop). track, node, xyz, t, inertial, along, holds: the fit's own inputs (its start, points, IMU, stations,
    withheld times). The gyro bias and the accelerometer offset before the update are the saved moves' (bias_before,
    offset_before); moves saved without them (before 2026-12-06) give the stage's final ones (the run_info row and the
    log say which). Refused (SystemExit): a start other than the state's, a start the fit tied (coarse or
    free-space ties: their views are not saved), an update not in the moves. -> the rows (point.rows) with the rebuild
    rows: per update the largest difference between the rebuilt wanted move and the saved one (probe 'rebuild')."""
    import probe_lib as pl
    folder = Path(folder)
    state = load_state(folder / "revisit_state.npz")
    with np.load(folder / "revisit_moves.npz", allow_pickle=False) as z:
        moves = {k: z[k] for k in z.files}
    rule = rule_of_state(state)
    ranges = [tuple(float(v) for v in r) for r in np.asarray(state["ranges"], float).reshape(-1, 2)]
    if str(state["start_key"]) != start_key(track.pose):
        raise SystemExit(f"{folder}: the saved state belongs to another start (its key {state['start_key']}, this start's "
                         f"{start_key(track.pose)})")
    if not np.array_equal(state["base_pose"], track.pose):
        raise SystemExit(f"{folder}: the fit tied its start (coarse or free-space ties); the ties' station views are not saved, "
                         "so its updates cannot be assembled again")
    knots = Knots(ranges, float(state["knot_s"]))
    if not np.array_equal(knots.ids, state["knot_ids"]):
        raise SystemExit(f"{folder}: the knots of the state differ from those of its ranges")
    gauge_t = float(knots.time[int(state["gauge"])])
    per_update = "bias_before" in moves and "offset_before" in moves
    log("the gyro bias and the accelerometer offset before each update: " + ("saved per update (revisit_moves.npz)" if per_update
        else "the stage's final ones (revisit_moves.npz holds none per update: saved before 2026-12-06)"))
    point.stop = True
    point.rows.append(pl.make_row(producer="revisit_fit", run=point.run, settings_hash=point.settings_hash, commit=point.commit,
                                  probe="run_info", item=pl.item_text(source="revisit_state.npz and revisit_moves.npz",
                                                                       bias_and_offset="saved per update" if per_update
                                                                       else "the stage's final"),
                                  quantity="rebuilt", value=1.0, unit=""))
    for level, iteration in updates:
        j = saved_update_index(moves, level, iteration)
        theta, u = state_before_update(state, moves, j)
        resume = dict(state, theta=theta, u=u)
        if per_update:
            resume.update(bias=moves["bias_before"][j].copy(), offset=moves["offset_before"][j].copy())
        try:
            fit(track, node, xyz, t, ranges, replace(rule, term_table=False), inertial, along, holds, gauge_t, log=log,
                free_space=False, resume=resume, first_level=level, last_level=level, force_memory=force_memory, probes=point,
                from_update=level_before_update(knots, moves, j, rule))
        except UpdateAssembled:
            pass
        else:
            raise SystemExit(f"update {level}.{iteration} was not reached")
        last = point.last
        gap = np.abs(last["wanted"] - np.asarray(moves["wanted"][j], float))
        t0, t1 = last["snapshot"].span
        meta = last["snapshot"].meta()
        for q, v, unit in (("wanted_gap", float(gap[:, :3].max()), "m"), ("wanted_gap", float(np.degrees(gap[:, 3:].max())), "deg")):
            point.rows.append(pl.make_row(**meta, t0=t0, t1=t1, probe="rebuild", quantity=q, value=v, unit=unit))
        log(f"rebuilt update {level}.{iteration}: its wanted move within {gap[:, :3].max() * 100:.2g} cm and "
            f"{np.degrees(gap[:, 3:].max()):.2g} deg of the saved one")
    return point.rows


def state_pair_normal(state):
    """The normal matrix of the last update's pair rows, built again from the saved matches (6 unknowns per knot)."""
    knots = Knots([tuple(r) for r in state["ranges"]], float(state["knot_s"]))
    P = dict(c=state["m_c"], sensor=state["m_sensor"], tm=state["m_tm"])
    pr = dict(a=state["m_a"], b=state["m_b"], d=state["m_d"])
    rows = Rows(6 * knots.K)
    pair_rows(rows, P, pr, knots, state["m_weight"], state["m_normal"], (state["m_held_r"], state["m_held_t"]))
    return rows.normal(sparse=False)


def _big(v):
    return f"{v:6.1f}" if np.isfinite(v) and v < 1e4 else "  free"


def report_fit(res, rule, log=print):
    kn = res["knots"]
    moved = np.linalg.norm(res["u"], axis=1)
    log(f"correction: translation up to {moved.max():.2f} m, rotation up to {np.degrees(np.linalg.norm(res['theta'], axis=1)).max():.2f} deg")
    if res["bias_t"] is not None:
        b, bt = np.degrees(res["bias"]), res["bias_t"]
        log(f"  gyro bias [deg/s]: at {bt[0]:.1f} s " + " ".join(f"{v:+.3f}" for v in b[0]) + f", at {bt[-1]:.1f} s "
            + " ".join(f"{v:+.3f}" for v in b[-1]) + "; largest change between knots " + " ".join(f"{v:.3f}" for v in np.abs(np.diff(b, axis=0)).max(axis=0, initial=0.0)))
        for tr, br, ln in res["rests"]:
            fitted = np.degrees(_Bk(bt).at(res["bias"], [tr])[0])
            log(f"  at the rest {tr:.1f} s ({ln:.0f} s): read " + " ".join(f"{v:+.3f}" for v in np.degrees(br)) + ", fitted "
                + " ".join(f"{v:+.3f}" for v in fitted) + " deg/s")
    if res["offset"] is not None:
        log("  accelerometer offset " + " ".join(f"{v:+.3f}" for v in res["offset"]) + " m/s2")
    handle = res["rule"].get("end_handle_s", 0.0)
    for e in res.get("ends", []):
        log(f"  at the end of the fitted nodes at {e['t']:.2f} s: the written trajectory steps {e['turn']:.3f} deg, {e['move'] * 100:.2f} cm "
            f"(the start: {e['turn_start']:.3f} deg, {e['move_start'] * 100:.2f} cm); the nodes beyond are carried "
            + (f"with the handle of {handle:g} s" if handle > 0 else "with the last fitted one"))
    for p in res.get("pieces", []):
        log(f"  the walk {p['side']} the range: shift {np.linalg.norm(p['shift']) * 100:.1f} cm, turn about the vertical "
            f"{p['turn_deg'][2]:+.3f} deg, lever {p['lever_m'] * 100:.1f} cm"
            + ("; WARNING: shift beyond piece_move_warn_m" if p["warn_move"] else "")
            + ("; WARNING: lever beyond piece_turn_warn_m" if p["warn_turn"] else ""))
    stl = res.get("stretch_list", [])
    if stl:   # design D2: the direction per stretch, and the knots that took it
        dk = res["directions"]
        for s_ in stl:
            log(f"  stretch {s_['number']} ({s_['t0']:.1f}-{s_['t1']:.1f} s): direction {s_['direction'][0]:+.6f} {s_['direction'][1]:+.6f}, "
                f"turned {s_['turn_deg']:+.3f} deg with the start, {int(np.sum(np.all(dk == np.asarray(s_['direction']), axis=1)))} knots")
    # design D16: settled or not, how far returns still move, jumps, the sigma of far places
    log("levels: " + "; ".join(f"{s_['level']} {('settled by damping' if s_['damped'] else 'settled') if s_['settled'] else 'NOT SETTLED'} after {s_['iterations']} "
                               f"(last {s_['step_m'] * 100:.2f} cm {s_['step_deg']:.3f} deg)" for s_ in res["settled"]))
    rm = res["returns_moved"]
    log("returns followed through the updates: " + ("NOT MEASURED (fewer than four updates)" if rm is None else
                                                     f"over the last four, largest move {rm[0] * 100:.2f} cm, p90 {rm[1] * 100:.2f} cm ({rm[2]} returns)"))
    g = res["gauge"]
    log(f"the tilt of the gauge knot ({kn.time[g]:.1f} s) against gravity: sigma toward the travel {np.degrees(res['sigma'][g, 5]):.2f} deg, "
        f"about it {np.degrees(res['sigma'][g, 4]):.2f} deg (a walk whose heading hardly changes cannot tell a constant tilt from the "
        "accelerometer's offset: then it is large)")
    log(f"jumps of the correction between neighbouring knots beyond three sigmas of the step prior: {len(res['jumps'])}"
        + "".join(f"\n  {j['t']:7.2f} s: {j['move_m'] * 100:.1f} cm, {j['turn_deg']:.2f} deg; grew most at level {j['level']}, "
                  f"pairs whose counterpart changed there {j['share'] * 100:.0f} %" for j in res["jumps"]))
    if res["places"]:
        names = [n for n in SOURCES if n in res["places"][0]["sigma"]]
        log("sigma of the height [cm] and of the tilt toward the travel [deg] against the stop before (ref), from all sources and "
            "with each removed:\n      t   kind   path   ref    all h / tilt / roll   " + "   ".join(f"no {n}" for n in names))
        for pl in res["places"]:
            sg = pl["sigma"]
            log(f"  {pl['t']:6.1f}  {pl['kind']:4s} {pl['path']:6.1f} {pl['ref_t']:6.1f}   {sg['all']['stop'][0] * 100:6.1f} / {sg['all']['stop'][1]:5.2f} / "
                f"{sg['all']['stop'][2]:5.2f}   " + "   ".join(f"{_big(sg[n]['stop'][0] * 100)} / {_big(sg[n]['stop'][1])}" for n in names))
    for c, name in enumerate(AXES):
        w = res["weak"][:, c]
        log(f"  {name:9s}: sigma median {np.median(res['sigma'][:, c]) * 100:.1f} cm, largest {res['sigma'][:, c].max() * 100:.1f} cm; held by the prior at "
            f"{int(w.sum())} of {kn.K} knots" + (f" (sigma there: median {np.median(res['sigma'][w, c]) * 100:.1f} cm)" if w.any() else ""))


def nodes_inertial(track, imu, rule=Rule()):
    """The recording's IMU at the nodes, the still moments from the gait reading, the gyro bias the start implies."""
    k = imu_index(track, imu)
    rows = gait.detect(imu, 0.1)
    tt = np.array([r["t"] for r in rows])
    st = np.array([r["state"] == "standing" for r in rows])
    still, a = [], None
    for i in range(len(tt)):
        if st[i] and a is None:
            a = tt[i]
        if a is not None and (not st[i] or i == len(tt) - 1):
            still.append((float(a), float(tt[i])))
            a = None
    return Inertial(gyro=imu["gyro"][k], acc=imu["acc"][k], still=still, gyro_scale=imu.get("gyro_scale"))


def gyro_scale_of(settings):
    """The gyro scale of a dMapper settings file ([sensor_calibration] gyro_scale_x/y/z, 1 where absent), as dMapper's
    load applies it; 1 on every axis without a file. -> (3,)"""
    if not settings:
        return np.ones(3)
    import tomllib
    section = tomllib.loads(Path(settings).read_text(encoding="utf-8")).get("sensor_calibration", {})
    return np.array([float(section.get(f"gyro_scale_{axis}", 1.0)) for axis in "xyz"])


def load_imu(recording, settings=None, log=print):
    """The recording's IMU (gait.load_imu) with the gyro multiplied by the settings' gyro scale once, as it is read (change
    passage-fit-three-flaws, design D3: dMapper's load does the same, so the fit's gyro terms, rests and bias start read the
    gyro the odometry read; dMapper narrows the product to float, this keeps it in double). One log line names the scale."""
    scale = gyro_scale_of(settings)
    imu = gait.load_imu(recording)
    imu["gyro"] = imu["gyro"] * scale
    imu["gyro_scale"] = scale
    log(f"gyro scale x/y/z {scale[0]:.9g} {scale[1]:.9g} {scale[2]:.9g} applied to the gyro as read ("
        + (f"from {settings}" if settings else "no --settings: none") + ")")
    return imu


def stations_of(folder, track_run, track_start, rule=Rule()):
    """From the --out folder of passage_stations.py: the direction (that of its moves) and the station views (placement
    rows with a sigma up to station_sigma_max_m)."""
    move = track_start.pose[:, :3, 3] - track_run.pose[:, :3, 3]
    big = np.linalg.norm(move, axis=1) > 0.05
    if big.sum() < 10:
        raise SystemExit(f"{folder}: its trajectory does not differ from the run's: no direction")
    _, _, vt = np.linalg.svd(move[big], full_matrices=False)
    d = np.array([vt[0, 0], vt[0, 1], 0.0])
    d = d / np.linalg.norm(d)
    tt, sg, at, asg = [], [], [], []
    for f in sorted(Path(folder).glob("placement_*.csv")):
        for r in csv.DictReader(open(f)):
            if r["sigma"] not in ("nan", ""):
                at.append(float(r["t"]))
                asg.append(float(r["sigma"]))
                if float(r["sigma"]) <= rule.station_sigma_max_m:
                    tt.append(float(r["t"]))
                    sg.append(max(float(r["sigma"]), 0.01))
    return Along(direction=d, t=np.array(tt), sigma=np.array(sg), all_t=np.array(at), all_sigma=np.array(asg))


STRETCH_COLUMNS = ("stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file")


def read_stretches(folder):
    """stretches.csv of the --out folder of passage_stations.py (change passage-fit-portions, design D1): one row per blind
    stretch. -> {number: dict(t0, t1, direction (3,), weak, placement (path))}"""
    path = Path(folder) / "stretches.csv"
    if not path.exists():
        raise SystemExit(f"{path}: missing (the stations write it; --stretch needs it)")
    with open(path, newline="") as f:
        rd = csv.DictReader(f)
        missing = [c for c in STRETCH_COLUMNS if c not in (rd.fieldnames or [])]
        if missing:
            raise SystemExit(f"{path}: no column {', '.join(missing)} (expected {', '.join(STRETCH_COLUMNS)})")
        out = {}
        for r in rd:
            d = np.array([float(r["direction_x"]), float(r["direction_y"]), 0.0])
            if abs(np.linalg.norm(d) - 1.0) > 1e-6:
                raise SystemExit(f"{path}: stretch {r['stretch']}: its direction is not a unit vector ({d[0]} {d[1]})")
            out[int(r["stretch"])] = dict(t0=float(r["t_first"]), t1=float(r["t_last"]), direction=d, weak=int(r["weak_windows"]),
                                          placement=Path(folder) / r["placement_file"])
    return out


def yaw_between(R_from, R_to):
    """The turn about the vertical [rad] that takes the attitude R_from to R_to (in the world frame)."""
    M = R_to @ R_from.T
    return float(np.arctan2(M[1, 0] - M[0, 1], M[0, 0] + M[1, 1]))


def stretch_along(folder, numbers, track_stations, track_start, rule=Rule(), log=print):
    """Design D2: the stations of the named stretches, each along its own direction from stretches.csv, turned with the
    start where the start is turned against the stations' trajectory (about the vertical, at the stretch's first node);
    the station views and the placement views (the start's prior along) of those stretches only."""
    table = read_stretches(folder)
    unknown = [n for n in numbers if n not in table]
    if unknown:
        raise SystemExit(f"{folder}: no stretch {', '.join(map(str, unknown))} in stretches.csv (it has {sorted(table)})")
    stretches, tt, sg, vd, at, asg = [], [], [], [], [], []
    for n in numbers:
        s_ = table[n]
        i = int(np.clip(np.searchsorted(track_start.t, s_["t0"]), 0, len(track_start.t) - 1))
        Ra, Rb = track_stations.pose[i, :3, :3], track_start.pose[i, :3, :3]
        turn = 0.0 if np.array_equal(Ra, Rb) else yaw_between(Ra, Rb)
        d = s_["direction"] if turn == 0.0 else np.array([np.cos(turn) * s_["direction"][0] - np.sin(turn) * s_["direction"][1],
                                                          np.sin(turn) * s_["direction"][0] + np.cos(turn) * s_["direction"][1], 0.0])
        stretches.append(dict(number=n, t0=s_["t0"], t1=s_["t1"], direction=d, turn_deg=float(np.degrees(turn))))
        if not s_["placement"].exists():
            raise SystemExit(f"{s_['placement']}: missing (stretch {n}'s placement)")
        for r in csv.DictReader(open(s_["placement"])):
            if r["sigma"] not in ("nan", ""):
                at.append(float(r["t"]))
                asg.append(float(r["sigma"]))
                if float(r["sigma"]) <= rule.station_sigma_max_m:
                    tt.append(float(r["t"]))
                    sg.append(max(float(r["sigma"]), 0.01))
                    vd.append(d)
        log(f"stretch {n}: {s_['t0']:.2f}-{s_['t1']:.2f} s, direction {d[0]:+.6f} {d[1]:+.6f} (the stations' {s_['direction'][0]:+.6f} "
            f"{s_['direction'][1]:+.6f}, turned {np.degrees(turn):+.3f} deg with the start), {s_['weak']} weak windows")
    return Along(direction=stretches[0]["direction"], t=np.array(tt), sigma=np.array(sg), all_t=np.array(at), all_sigma=np.array(asg),
                 view_direction=np.array(vd, float).reshape(-1, 3), stretches=tuple(stretches))


def set_fit_inertial(inertial, g, track, imu, ranges, rule, log=print):
    """The fit's gyro bias start (the start's constant rate against the gyro, g = rotation_against_gyro), its rests, and
    the accelerometer term on or off by the time-shift guard (logged)."""
    inertial.bias = -np.radians(g["rate"]) if g["n"] else np.zeros(3)
    inertial.rests = gyro_rests(imu, track, rule)
    if rule.force_window_s > 0:
        shifts, rms, best = time_shift_guard(track, imu, ranges, rule)
        inertial.force = best is None or abs(best) <= rule.force_guard_ms
        log("time-shift guard on the start: " + ("NOT MEASURED (the mismatch does not turn inside the shifts)" if best is None
                                                 else f"least at {best:+.1f} ms") + ("" if inertial.force else
                                                                                    f": beyond {rule.force_guard_ms:g} ms, the accelerometer term is OFF"))


def probes_main(a):
    """revisit_fit.py probes: the probes on updates of a saved fit (rebuild_probe_rows), from the fit's own inputs; the
    rule, the ranges, the stretches and the gauge are the saved state's."""
    import term_probes as tp
    if not (a.saved and a.update and a.out):
        raise SystemExit("probes needs --saved FOLDER, --update L.I (one or more) and --out FOLDER")
    if a.range or a.resume or a.stretch or a.first_level or a.between or a.save_matches:
        raise SystemExit("probes takes the ranges, stretches and levels from the saved state: no --range, --resume, --stretch, "
                         "--first-level, --between or --save-matches")
    probe_set, rule_set = split_probe_settings(a.set)
    if rule_set:
        raise SystemExit(f"probes: the rule is the saved fit's; only {', '.join(PROBE_SETTINGS)} can be set (not {', '.join(rule_set)})")
    if not probe_set.names:
        raise SystemExit("probes: name the probes with --set probes=NAME,NAME")
    if TERM_SHARE in probe_set.names:
        raise SystemExit(f"probes: {TERM_SHARE} writes revisit_terms.csv during a fit; the saved fit holds its own")
    updates = []
    for text in a.update:
        try:
            lv, it = (int(v) for v in text.split("."))
        except ValueError:
            raise SystemExit(f"--update {text}: give level.iteration, e.g. 5.3") from None
        updates.append((lv, it))
    state = load_state(Path(a.saved) / "revisit_state.npz")
    rule = rule_of_state(state)
    try:
        point = ProbePoint(probe_set, *run_and_stage(a.saved), Path(a.recording).name, rule_hash(rule))
    except tp.UnknownName as e:
        raise SystemExit(str(e)) from None
    ranges = [tuple(float(v) for v in r) for r in np.asarray(state["ranges"], float).reshape(-1, 2)]
    numbers = [int(v) for v in state["stretches"]]
    if numbers and not a.stations:
        raise SystemExit(f"the saved fit has stretches {numbers}: give its --stations")
    start_folder = a.trajectory or (str(Path(a.stations) / "trajectory") if a.stations else None)
    track = load_track(a.capture, start_folder)
    if numbers:
        along = stretch_along(a.stations, numbers, load_track(a.capture, str(Path(a.stations) / "trajectory")), track, rule)
    else:
        along = stations_of(a.stations, load_track(a.capture), track, rule) if a.stations else None
    node, xyz, t = load_points(track, a.recording, ranges)
    inertial = None
    if len(state["bias_t"]):   # the fit had the gyro (its bias knots are saved)
        imu = load_imu(a.recording, a.settings)
        inertial = nodes_inertial(track, imu, rule)
        set_fit_inertial(inertial, rotation_against_gyro(track, imu, ranges, rule), track, imu, ranges, rule)
    with_force = inertial is not None and inertial.force and rule.force_window_s > 0
    if with_force != bool(np.all(np.isfinite(state["offset"]))):
        raise SystemExit("the accelerometer term is " + ("on" if with_force else "off") + " here but was " + ("off" if with_force else "on")
                         + " in the saved fit")
    print(f"{a.capture}; saved fit {a.saved}; start: {start_folder or 'the capture (the run)'}; ranges "
          + ", ".join(f"{x:g}-{y:g} s" for x, y in ranges) + f"; updates {', '.join(a.update)}; probes {', '.join(point.names)}")
    print("withheld (--hold, as the fit had them; not saved, not checked): " + (", ".join(f"{x:g}-{y:g} s" for x, y in a.hold) or "none"))
    try:
        rows = rebuild_probe_rows(a.saved, track, node, xyz, t, inertial, along, [tuple(h) for h in a.hold], updates, point,
                                  force_memory=a.force_memory)
    except FitStopped as e:
        print(f"STOPPED, nothing written: {e}")
        raise SystemExit(1)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    point.write(a.out)
    print(f"probes {', '.join(point.names)}: {len(rows)} rows in {Path(a.out) / 'probe_rows.csv'}, {point.seconds:.1f} s")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["check", "fit", "motion", "probes"])
    ap.add_argument("capture")
    ap.add_argument("recording")
    ap.add_argument("--range", type=float, nargs=2, action="append", metavar=("T0", "T1"))
    ap.add_argument("--saved", help="probes: the output folder of a fit (its revisit_state.npz and revisit_moves.npz)")
    ap.add_argument("--update", action="append", default=[], metavar="L.I", help="probes: the update to assemble again, level.iteration")
    ap.add_argument("--trajectory", help="the trajectory to check, or the fit's start (default: the capture's)")
    ap.add_argument("--stations", help="fit: the --out folder of passage_stations.py (its trajectory is the start, its stations measure along)")
    ap.add_argument("--hold", type=float, nargs=2, action="append", default=[], metavar=("T0", "T1"))
    ap.add_argument("--gauge", type=float, help="fit: the time of the knot that carries the gauge")
    ap.add_argument("--out")
    ap.add_argument("--no-gyro", action="store_true")
    ap.add_argument("--save-matches", action="store_true", help="fit: keep the last update's matches in revisit_state.npz")
    ap.add_argument("--resume", help="fit: continue from this revisit_state.npz (its start and corrections; the same capture, "
                                     "recording, ranges and stations)")
    ap.add_argument("--first-level", type=int, help="fit: start at this level (1-5; with --resume default 5)")
    ap.add_argument("--last-level", type=int, default=len(LEVELS), help="fit: end after this level (1-5; default 5)")
    ap.add_argument("--stretch", type=int, nargs="+", help="fit: the stations' stretches of this range (stretches.csv): each its own "
                                                         "direction along, turned with the start; only their placements (needs --stations)")
    ap.add_argument("--force-memory", action="store_true", help="fit: go on when the pair rows and the normal matrix exceed the free memory")
    ap.add_argument("--between", action="store_true", help="check: two ranges; only pairs with one view in each, and the displacement "
                                                         "of the later range against the earlier per direction")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another value for a constant of the rule")
    ap.add_argument("--export-update", action="append", default=[], metavar="L.I", help="fit: write the state before update "
                    "level.iteration and what the update gives to --export-dir (dMapper's passage replay starts from it)")
    ap.add_argument("--export-dir", help="fit: the folder of --export-update's files (state_<L>.<I>.bin)")
    ap.add_argument("--settings", help="the dMapper settings file of the run: its gyro scale (gyro_scale_x/y/z) is applied to the gyro "
                                       "as read, as dMapper's load applies it (without it: 1)")
    a = ap.parse_args(argv)
    if a.command == "probes":
        return probes_main(a)
    if a.range is None:
        ap.error("the following arguments are required: --range")
    if a.saved or a.update:
        ap.error("--saved and --update are options of probes")
    probe_set, rule_set = split_probe_settings(a.set)
    if probe_set.names and a.command != "fit":
        raise SystemExit("the probe settings are settings of fit and probes")
    rule = replace(Rule(), **{k: type(getattr(Rule(), k))(float(v)) for k, v in (x.split("=") for x in rule_set)})
    ranges = [tuple(r) for r in a.range]
    holds = [tuple(h) for h in a.hold]
    if a.between and (a.command != "check" or len(ranges) != 2):
        raise SystemExit("--between is an option of check with two ranges")
    if a.stretch and not a.stations:
        raise SystemExit("--stretch needs --stations (its stretches.csv and placements)")
    if a.command == "motion":
        track = load_track(a.capture, a.trajectory)
        print(f"{a.capture}; trajectory: {a.trajectory or 'the capture (the run)'}; ranges " + ", ".join(f"{x:g}-{y:g} s" for x, y in ranges))
        out = print_motion(track, load_imu(a.recording, a.settings), ranges, rule)
        if a.out:
            Path(a.out).mkdir(parents=True, exist_ok=True)
            write_motion(Path(a.out) / "revisit_motion.csv", out)
        return
    if a.command == "check":
        track = load_track(a.capture, a.trajectory)
        node, xyz, t = load_points(track, a.recording, ranges)
        print(f"{a.capture}; trajectory: {a.trajectory or 'the capture (the run)'}; ranges " + ", ".join(f"{x:g}-{y:g} s" for x, y in ranges))
        out = check(track, node, xyz, t, rule, holds, None if a.no_gyro else load_imu(a.recording, a.settings), ranges, between=a.between)
        if a.out:
            Path(a.out).mkdir(parents=True, exist_ok=True)
            write_rows(Path(a.out) / "revisit_check.csv", out)
            if "motion" in out:
                write_motion(Path(a.out) / "revisit_motion.csv", out["motion"])
        return
    if not a.out:
        raise SystemExit("fit needs --out")
    if bool(a.export_update) != bool(a.export_dir):
        raise SystemExit("--export-update and --export-dir go together")
    export_updates = []
    for text in a.export_update:
        try:
            export_updates.append(tuple(int(v) for v in text.split(".")))
        except ValueError:
            raise SystemExit(f"--export-update {text}: give level.iteration, e.g. 5.3") from None
        if len(export_updates[-1]) != 2:
            raise SystemExit(f"--export-update {text}: give level.iteration, e.g. 5.3")
    first_level = a.first_level or (len(LEVELS) if a.resume else 1)
    refuse_fit_arguments(ranges, rule, first_level, a.last_level)
    point = None
    if probe_set.names:   # unknown probe names stop here, before the data are read
        import term_probes as tp
        try:
            point = ProbePoint(probe_set, *run_and_stage(a.out), Path(a.recording).name, rule_hash(rule))
        except tp.UnknownName as e:
            raise SystemExit(str(e)) from None
    start_folder = a.trajectory or (str(Path(a.stations) / "trajectory") if a.stations else None)
    track = load_track(a.capture, start_folder)
    if a.stretch:   # design D2: per stretch its direction, turned where the start is turned against the stations' trajectory
        along = stretch_along(a.stations, a.stretch, load_track(a.capture, str(Path(a.stations) / "trajectory")), track, rule)
    else:
        along = stations_of(a.stations, load_track(a.capture), track, rule) if a.stations else None
    node, xyz, t = load_points(track, a.recording, ranges)
    imu = load_imu(a.recording, a.settings)
    inertial = None if a.no_gyro else nodes_inertial(track, imu, rule)
    g = rotation_against_gyro(track, imu, ranges, rule)
    if inertial is not None:
        set_fit_inertial(inertial, g, track, imu, ranges, rule)
    print(f"{a.capture}; start: {start_folder or 'the capture (the run)'}; ranges " + ", ".join(f"{x:g}-{y:g} s" for x, y in ranges))
    print("rule: " + ", ".join(f"{k}={v}" for k, v in vars(rule).items()))
    if g["n"]:
        print(f"the start's rotations against the integrated gyro over {rule.gyro_span_s} s spans: median {g['raw'][0]:.2f}, p90 {g['raw'][1]:.2f} deg; "
              f"with the constant rate removed: median {g['left'][0]:.2f}, p90 {g['left'][1]:.2f}, max {g['left'][2]:.2f} deg")
    if along is not None:
        print(f"stations: " + (f"{len(along.stretches)} stretch(es)" if along.stretches else
                               f"direction {along.direction[0]:+.4f} {along.direction[1]:+.4f}")
              + f", {len(along.t)} placement rows with a sigma up to {rule.station_sigma_max_m} m")
    try:
        resume = load_state(a.resume) if a.resume else None
        export = UpdateExport(a.export_dir, export_updates) if export_updates else None
        res = fit(track, node, xyz, t, ranges, rule, inertial, along, holds, a.gauge, keep_matches=a.save_matches,
                  resume=resume, first_level=first_level, last_level=a.last_level, force_memory=a.force_memory, probes=point,
                  export=export)
    except FitStopped as e:
        print(f"STOPPED, nothing written: {e}")
        raise SystemExit(1)
    report_fit(res, rule)
    write_fit(a.out, track, res, probes=point)
    if point is not None and point.snapshots:
        print(f"probes {', '.join(point.names)}: {len(point.rows)} rows in probe_rows.csv, {point.seconds:.1f} s")
    fitted = Track(t=track.t, pose=res["pose"], unix=track.unix, first=track.first, cap=track.cap)
    print("the fitted trajectory, measured:")
    out = check(fitted, node, xyz, t, rule, holds, imu, ranges)
    write_rows(Path(a.out) / "revisit_check.csv", out)
    print(f"written: {a.out}")


if __name__ == "__main__":
    main()
