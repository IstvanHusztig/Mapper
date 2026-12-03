"""pairs: the single pairs (row identities) of a range, each with its pull (design D8).

A pair's pull is its own part of the step at its node: N^-1 g_i read along / side / up at the pair's node, as
'pull_wanted' (of the solved step) and 'pull' (times the limits' factors there) [m]. Also its 'weight' and its
'support' check (1 held, 0 failed; no row when not checked). The item names it: 'id=..|partner=..|visits=..|
surfaces=..'; the source is its class. Many rows: give a range.
"""
import math

import numpy as np

import probe_lib as pl

NAME = "pairs"
READS = ["snapshot"]
MANY_ROWS = True
CHUNK = 512


def probe(snapshot, wanted):
    chosen = []
    for s in snapshot.sources:
        for it in s.items:
            t = float(snapshot.times[it.node])
            if wanted.t_range is None or wanted.t_range[0] <= t <= wanted.t_range[1]:
                chosen.append((s.name, it, t))
    if not chosen:
        return []
    nodes = sorted({it.node for _, it, _ in chosen})
    kinds = ("x", "y", "z")
    cols = [int(snapshot.index[k][i]) for i in nodes for k in kinds]
    if min(cols) < 0:
        raise ValueError("pairs: an item sits at a node without its x, y, z columns")
    E = np.zeros((snapshot.n, len(cols)))
    E[cols, range(len(cols))] = 1.0
    rows_of_inverse = pl.solve_shares(snapshot, E).T          # (3 per node, n): the rows of N^-1 at those columns
    where = {i: 3 * k for k, i in enumerate(nodes)}
    take = snapshot.take()
    along, side, up = pl.directions(snapshot)
    out = []
    for start in range(0, len(chosen), CHUNK):
        part = chosen[start:start + CHUNK]
        G = np.column_stack([it.dense(snapshot.n) for _, it, _ in part])
        for k, (source, it, t) in enumerate(part):
            r = where[it.node]
            wanted_xyz = rows_of_inverse[r:r + 3] @ G[:, k]
            applied_xyz = wanted_xyz * take[cols[r:r + 3]]
            item = pl.item_text(id=it.id, partner=it.partner, visits=it.visits, surfaces=it.surfaces)
            base = dict(t0=t, t1=t, source=source, item=item)
            for q, v in (("pull_wanted", wanted_xyz), ("pull", applied_xyz)):
                for unknown, axis in zip(pl.TRANSLATION, (along[it.node], side[it.node], up[it.node])):
                    if np.all(np.isfinite(axis)):           # no along / side without a horizontal travel: no row
                        out.append(dict(base, unknown=unknown, quantity=q, value=float(v @ axis), unit="m"))
            if math.isfinite(it.weight):
                out.append(dict(base, unknown="", quantity="weight", value=float(it.weight), unit="1"))
            if it.support is not None:
                out.append(dict(base, unknown="", quantity="support", value=1.0 if it.support else 0.0, unit="1"))
    out.sort(key=lambda r: (r["t0"], r["item"]))
    return out
