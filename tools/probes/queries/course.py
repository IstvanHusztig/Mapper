"""course: one moment through the updates and levels (design D9, P7).

Per solve in processing order, at the stretch that holds the moment: each source's share of the applied move, the
wanted and the applied move, and each limit's factor by name (the cap's and the reversal damping's apart), means per
node. The updates where the applied move turns against the last one are marked 'turn'.
"""
import math

import probe_lib as pl

NAME = "course"


def add_arguments(parser):
    parser.add_argument("moment", type=float, help="the moment [s]")


def course(rows, moment, unknown="along"):
    """-> (list of dicts per solve in order, the sources, the limits)."""
    chosen = [r for r in rows if r["probe"] in ("share", "step_taken") and r["t0"] is not None and pl.contains(r, moment)
              and not r["item"] and r["unknown"] in (unknown, "")]
    means = pl.Means(chosen)
    sources, limits, out = [], [], {}
    for key, solve_rows in pl.by_solve(chosen).items():
        d = out.setdefault(key, dict(run=solve_rows[0]["run"], solve=pl.solve_label(solve_rows[0]),
                                     t0=solve_rows[0]["t0"], t1=solve_rows[0]["t1"]))
        for r in solve_rows:
            if r["unknown"] != unknown:
                continue
            if r["probe"] == "share" and r["quantity"] == "share":
                d[r["source"]] = means(r)
                if r["source"] not in sources:
                    sources.append(r["source"])
            elif r["probe"] == "step_taken" and not r["source"] and r["quantity"] in ("wanted", "applied"):
                d[r["quantity"]] = means(r)
            elif r["probe"] == "step_taken" and r["quantity"] == "factor":
                d[f"factor:{r['source']}"] = means(r)
                if r["source"] not in limits:
                    limits.append(r["source"])
    rows_out = list(out.values())
    last = 0.0
    for d in rows_out:
        if "applied" not in d:
            shares = [d[s] for s in sources if s in d]
            if shares:
                d["applied"] = math.fsum(shares)
        a = d.get("applied", 0.0)
        d["turn"] = "turn" if a and last and (a > 0) != (last > 0) else ""
        if a:
            last = a
    return rows_out, sources, limits


def query(inputs, options):
    unknown = options.unknown or "along"
    rows_out, sources, limits = course(pl.flatten(inputs), options.moment, unknown)
    notes = [f"{unknown}; means per node of the stretch holding {options.moment:g} s; 'turn': the applied move turns "
             f"against the last one"]
    if not rows_out:
        notes.append("no share or step_taken rows at that moment: NOT MEASURED")
    if not limits:
        notes.append("no limit factors (no step_taken rows): NOT MEASURED")
    cols = ["run", "solve", "t0", "t1"] + sources + ["wanted", "applied"] + [f"factor:{n}" for n in limits] + ["turn"]
    return pl.Table(title=f"course of {options.moment:g} s", notes=notes, rows=rows_out, columns=cols)
