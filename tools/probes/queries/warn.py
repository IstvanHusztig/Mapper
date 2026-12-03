"""warn: the whole walk ranked three ways (design D9, D10, P10). A ranking without limits: it states no verdict.

- fight: per moment (stretch) and unknown, the mean fight over the solves that cover that stretch among the last
  --last updates (default 3) of each stage's finest level (a covering solve without a fight there counts 0; a solve
  covers a stretch when it has a share, fight or step_taken row there); fight rows are computed from share rows where
  an input has none;
- taken: the sum of the sizes the limits took over the sum of the sizes wanted, over the same updates (from step_taken
  rows; NOT MEASURED without them);
- back-and-forth: the number of changes of direction of the applied move over all the stage's solves in order (from
  step_taken's applied, else the shares' sum); moves below the floor (1 mm, 0.01 deg per node) don't count.
Ranked largest first, ties by time. The limits are the user's decision on a reading (design D10); until then this is
descriptive.
"""
import math

import probe_lib as pl

NAME = "warn"


def add_arguments(parser):
    parser.add_argument("--last", type=int, default=3, help="updates of the finest level the fight and taken read")
    parser.add_argument("--top", type=int, default=20, help="how many to list per ranking (default 20)")


def last_solves(rows, last):
    """{stage key: set of solve keys}: per stage the last `last` updates of its finest level (all solves where the
    rows have no level or update)."""
    by_stage = {}
    for key, solve_rows in pl.by_solve(rows).items():
        by_stage.setdefault(pl.stage_key(solve_rows[0]), []).append((key, solve_rows[0]))
    out = {}
    for stage, solves in by_stage.items():
        levels = [r["level"] for _, r in solves if r["level"] is not None]
        if not levels:
            out[stage] = {k for k, _ in solves}
            continue
        finest = max(levels)
        at = [(r["update"] if r["update"] is not None else -1, k) for k, r in solves if r["level"] == finest]
        updates = sorted({u for u, _ in at})[-last:]
        out[stage] = {k for u, k in at if u in updates}
    return out


def ranked(scores, top):
    items = sorted(scores.items(), key=lambda kv: (-kv[1]["score"], kv[0]))
    return [dict(rank=i + 1, **v) for i, (_, v) in enumerate(items[:top])]


def warn(rows, last=3, top=20, unknown=None):
    chosen = last_solves([r for r in rows if r["probe"] in ("share", "fight", "step_taken")], last)
    picked = set().union(*chosen.values()) if chosen else set()
    notes = []

    # fight, per stretch over the solves that cover it (an odometry window covers a few stretches only)
    fights = {}
    covering = {}
    for r in rows:
        if r["probe"] in ("share", "fight", "step_taken") and r["t0"] is not None and pl.solve_key(r) in picked:
            covering.setdefault((pl.stage_key(r), r["t0"], r["t1"]), set()).add(pl.solve_key(r))
    for d in pl.fight_moments([r for r in rows if pl.solve_key(r) in picked or r["probe"] == "run_info"],
                           unknown=unknown):
        stage = tuple(d["key"][:2]) + (d["key"][2],)
        k = (stage, d["t0"], d["t1"], d["unknown"])
        e = fights.setdefault(k, dict(run=stage[1], stage=stage[2], t0=d["t0"], t1=d["t1"], unknown=d["unknown"],
                                      score=0.0, pushes=d.get("pushes"), holds=d.get("holds")))
        e["score"] += d.get("fight", 0.0) / len(covering[(stage, d["t0"], d["t1"])])

    # taken
    taken = {}
    means = pl.Means(rows)
    step = [r for r in rows if r["probe"] == "step_taken" and not r["source"] and r["unknown"] in pl.NODE_UNKNOWNS
            and (unknown is None or r["unknown"] == unknown)]
    for r in step:
        if pl.solve_key(r) not in picked or r["quantity"] not in ("wanted", "taken"):
            continue
        k = (pl.stage_key(r), r["t0"], r["t1"], r["unknown"])
        e = taken.setdefault(k, dict(run=r["run"], stage=r["stage"], t0=r["t0"], t1=r["t1"], unknown=r["unknown"],
                                     wanted=0.0, taken=0.0))
        e[r["quantity"]] += abs(means(r))
    for e in taken.values():
        e["score"] = e["taken"] / e["wanted"] if e["wanted"] > 0 else 0.0
    if not step:
        notes.append("taken: no step_taken rows: NOT MEASURED")

    # back-and-forth
    applied = {}
    have_step = {pl.solve_key(r) for r in step}
    for r in rows:
        if r["unknown"] not in pl.NODE_UNKNOWNS or (unknown is not None and r["unknown"] != unknown) or r["item"]:
            continue
        own = r["probe"] == "step_taken" and r["quantity"] == "applied" and not r["source"]
        summed = r["probe"] == "share" and r["quantity"] == "share" and pl.solve_key(r) not in have_step
        if not (own or summed):
            continue
        k = (pl.stage_key(r), r["t0"], r["t1"], r["unknown"])
        per = applied.setdefault(k, {})
        per[pl.solve_key(r)] = per.get(pl.solve_key(r), 0.0) + means(r)
        per.setdefault("_unit", r["unit"])
    order = {k: i for i, k in enumerate(pl.solve_order([r for r in rows if r["probe"] in ("share", "step_taken")]))}
    back = {}
    for k, per in applied.items():
        floor = pl.unit_floor(per.pop("_unit"))
        series = [v for _, v in sorted(per.items(), key=lambda kv: order[kv[0]]) if abs(v) > floor]
        changes = sum(1 for a, b in zip(series, series[1:]) if (a > 0) != (b > 0))
        back[k] = dict(run=k[0][1], stage=k[0][2], t0=k[1], t1=k[2], unknown=k[3], score=float(changes),
                       updates=len(per))

    cols = ["rank", "run", "stage", "t0", "t1", "unknown", "score"]
    head = pl.Table(
        title="warnings: the walk ranked by fight, by what the limits took and by back-and-forth",
        columns=[],
        notes=["a ranking only: no limits have been decided, so no moment is judged (design D10)",
               f"fight and taken over the last {last} updates of each stage's finest level (the fight per stretch over the "
               f"solves covering it); back-and-forth over all solves"] + notes)
    head.sections = [
        pl.Table(title="by fight (mean over the updates; 0 where no fight)", columns=cols + ["pushes", "holds"],
                 rows=ranked(fights, top)),
        pl.Table(title="by taken / wanted", columns=cols + ["wanted", "taken"], rows=ranked(taken, top)),
        pl.Table(title="by back-and-forth (changes of direction)", columns=cols + ["updates"], rows=ranked(back, top)),
    ]
    return head


def query(inputs, options):
    return warn(pl.flatten(inputs), options.last, options.top, options.unknown)
