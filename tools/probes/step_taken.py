"""step_taken: what the step limits took (design D8).

Per stretch and unknown: 'wanted' (the solved step), 'applied', 'taken' = wanted - applied, and per limit, by name, in
the order the solve applied them (the cap, the per-knot cap, the reversal damping, the LM damping): its 'factor' and
what it 'taken' (the move left by the limits before it, times 1 - its factor). Each limit is a row of its own, so the
reversal damping is never mixed with the cap. A difference between the applied move and what the limits explain is
the source 'unexplained'. Moves are sums over the stretch's nodes (mean = sum / nodes); factors are sums over the nodes that have the
unknown's columns, counted in a factor_nodes row per limit and unknown (mean = factor / factor_nodes).
"""
import numpy as np

import probe_lib as pl

NAME = "step_taken"
READS = ["snapshot"]
UNEXPLAINED_RTOL = 1e-9


def probe(snapshot, wanted):
    solved = np.asarray(snapshot.solved)
    applied = np.asarray(snapshot.applied)
    series = [("", "wanted", solved, None), ("", "applied", applied, None), ("", "taken", solved - applied, None)]
    left = solved.copy()
    for name, f in snapshot.limits:
        after = left * f
        series.append((name, "taken", left - after, None))
        left = after
    rest = left - applied
    if np.max(np.abs(rest), initial=0.0) > UNEXPLAINED_RTOL * max(1.0, float(np.max(np.abs(solved), initial=0.0))):
        series.append(("unexplained", "taken", rest, None))
    rows = pl.stretch_rows(snapshot, wanted, series)
    rows += pl.factor_rows(snapshot, wanted, snapshot.limits)
    return rows
