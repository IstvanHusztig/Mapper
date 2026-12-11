"""window_pull: the odometry's per-term window table from a solve snapshot (per-term-probes task 4.3).

For each source and each of the table's twelve motions m (Snapshot.motions; shift, stretch, curve, turn along travel,
sideways and vertical, src/domain/window_term_table.h): weight w = m^T N_s m and pull p = m^T g_s / w, where the source
alone would move the window along m with everything else held. As the C++ table, a weight below 1e-9 of the source's
largest gives no pull. The rows have the form of an old window_terms.csv converted (term_probes.convert_window_terms):
quantity weight_<motion> / pull_<motion>, unknown along / side / up (the turn: roll / pitch / yaw), t0 = t1 = the
window's start. So the probe reproduces the C++ table from the snapshot: the check that the snapshot holds what the
window's solve used. Snapshots without motions (the other stages) give no rows.
"""
import numpy as np

import probe_lib as pl

NAME = "window_pull"
READS = ["snapshot"]
MOTIONS = ("shift", "stretch", "curve", "turn")
DIRECTIONS = ("along", "sideways", "vertical")
SMALLEST = 1e-9  # as the C++ table: a weight below this share of the source's largest is rounding


def probe(snapshot, wanted):
    if not snapshot.motions:
        return []
    t = float(snapshot.times[0])
    if not pl.span_overlaps(t, t, wanted.t_range):
        return []
    rows = []
    for src in snapshot.sources:
        N = src.normal_matrix()
        g = src.gradient_vector()
        values = {}
        for motion in MOTIONS:
            for d in DIRECTIONS:
                m = snapshot.motions[f"{motion}_{d}"]
                values[(motion, d)] = (float(m @ (N @ m)), float(m @ g))
        largest = max(w for w, _ in values.values())
        for (motion, d), (w, c) in values.items():
            if motion == "turn" and not np.any(snapshot.motions[f"turn_{d}"]):
                continue  # the turn is not defined (a node near fi = +-90 deg): the C++ table leaves it empty
            names = pl.ROTATION if motion == "turn" else pl.TRANSLATION
            unknown = names[DIRECTIONS.index(d)]
            weight_unit, pull_unit = ("1/deg2", "deg") if motion == "turn" else ("1/m2", "m")
            rows.append(dict(t0=t, t1=t, source=src.name, item="", unknown=unknown, quantity=f"weight_{motion}", value=w,
                             unit=weight_unit))
            if w > SMALLEST * largest:
                rows.append(dict(t0=t, t1=t, source=src.name, item="", unknown=unknown, quantity=f"pull_{motion}",
                                 value=c / w, unit=pull_unit))
    return rows
