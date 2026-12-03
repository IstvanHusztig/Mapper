"""share: each source's share of the move, per stretch and unknown, signed (design D8).

The solved step is N^-1 g with N and g the sums over the sources, so a source's share of it is N^-1 g_s and the shares
add up to the step. Rows: 'share_wanted' (of the solved step, before the limits) and 'share' (of the applied move: times
the product of the limits' factors per column), summed over the stretch's nodes, with a nodes row per stretch.
"""
import numpy as np

import probe_lib as pl

NAME = "share"
READS = ["snapshot"]


def probe(snapshot, wanted):
    names = [s.name for s in snapshot.sources]
    shares = pl.solve_shares(snapshot, np.column_stack([s.gradient_vector() for s in snapshot.sources]))
    take = snapshot.take()
    series = []
    for i, name in enumerate(names):
        series.append((name, "share_wanted", shares[:, i], None))
        series.append((name, "share", shares[:, i] * take, None))
    return pl.stretch_rows(snapshot, wanted, series)
