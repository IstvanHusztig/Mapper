"""fights: where sources fight in a range (design D9), largest fight first.

Reads the fight probe's rows; for an input without them (an old table, or a run without the probe) they are computed
from its share rows, the same way. Shares are means per node.
"""
import probe_lib as pl

NAME = "fights"


def add_arguments(parser):
    parser.add_argument("--top", type=int, default=20, help="how many to list (default 20)")


def query(inputs, options):
    moments = pl.fight_moments(pl.flatten(inputs), options.range, options.unknown)
    moments.sort(key=lambda d: -d.get("fight", 0.0))
    title = "fights" + (f" {options.range[0]:g}-{options.range[1]:g} s" if options.range else "")
    notes = ["fight = min(|push|, |hold|) / max(|net|, floor); shares are means per node; largest first",
             f"{len(moments)} fighting moments"]
    return pl.Table(title=title, notes=notes, rows=moments[:options.top],
                    columns=["run", "solve", "t0", "t1", "unknown", "pushes", "push", "holds", "hold", "net", "unit",
                             "fight"])
