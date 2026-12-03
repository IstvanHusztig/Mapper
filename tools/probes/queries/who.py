"""who: which sources move a range and which hold it, per unknown (design D9).

From the share probe's rows (the shares of the applied move): per stage and unknown, each source's move of the range
summed over the stage's solves, each solve's move being the mean per node over the range's stretches. A source 'moves'
when its sign is the net's, 'holds' when it is opposite. Unknowns without rows are NOT MEASURED.
"""
import math

import probe_lib as pl

NAME = "who"


def range_moves(rows, t_range, unknown=None):
    """{(producer, run, stage): {unknown: {source: move}}} and the units, from share rows: per solve the sum of the
    range's stretch sums over the sum of their nodes, then summed over the solves."""
    share = pl.select(rows, probe="share", quantity="share", t_range=t_range, unknown=unknown)
    nodes = pl.select(rows, probe="share", quantity="nodes", t_range=t_range)
    count = {}
    for r in nodes:
        count[pl.solve_key(r)] = count.get(pl.solve_key(r), 0.0) + r["value"]
    acc, units = {}, {}
    for r in share:
        if r["item"]:
            continue
        per = 1.0 if r["unknown"] in pl.SOLVE_UNKNOWNS else count.get(pl.solve_key(r), 1.0)
        d = acc.setdefault(pl.stage_key(r), {}).setdefault(r["unknown"], {})
        d.setdefault(r["source"], []).append(r["value"] / per)
        units[r["unknown"]] = r["unit"]
    out = {s: {u: {src: math.fsum(v) for src, v in d.items()} for u, d in by_u.items()} for s, by_u in acc.items()}
    return out, units


def query(inputs, options):
    rows = pl.flatten(inputs)
    moves, units = range_moves(rows, options.range, options.unknown)
    title = "who moves and who holds" + (f" {options.range[0]:g}-{options.range[1]:g} s" if options.range else "")
    sections = []
    for stage, by_u in moves.items():
        out = []
        for u in pl.UNKNOWNS:
            if u not in by_u:
                continue
            d = by_u[u]
            net = math.fsum(d.values())
            for src, v in sorted(d.items(), key=lambda kv: -abs(kv[1])):
                role = "" if v == 0 or net == 0 else ("moves" if (v > 0) == (net > 0) else "holds")
                out.append(dict(unknown=u, source=src, move=v, unit=units[u], role=role,
                                of_net=(v / net if net else float("nan"))))
            out.append(dict(unknown=u, source="(net)", move=net, unit=units[u], role="", of_net=1.0 if net else None))
        missing = [u for u in (options.unknown and [options.unknown] or pl.UNKNOWNS) if u not in by_u]
        notes = [f"{' / '.join(stage)}: per unknown, each source's move summed over the solves (mean per node)"]
        if missing:
            notes.append(f"NOT MEASURED (no rows): {', '.join(missing)}")
        sections.append(pl.Table(title=f"{title}: {' / '.join(stage)}", columns=["unknown", "source", "move", "unit",
                              "role", "of_net"], rows=out, notes=notes))
    if not sections:
        return pl.Table(title=title, columns=[], notes=["no share rows in the range: NOT MEASURED"])
    table = sections[0]
    table.sections = sections[1:]
    return table
