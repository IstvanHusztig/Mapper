"""The loop closure's own replay check: does this worktree's code still turn the kept registrations into the same result?

    python tools/loop_replay_check.py            # every capture against its reference; exit 0 only if all are identical
    python tools/loop_replay_check.py --record   # write the references (each capture replayed twice, both must agree)

Each `[[loop_capture]]` of tools/local_paths.toml is replayed with `dMapper-cmd --replay-loop-closure` and its own
settings file (what follows the registrations: the choice of edges, the pose graph, pruning, match check, time-support
limit, node correction, fine-time step). Everything the replay writes is compared with the reference in
<guards>/refs/loop_<folder>/: the trajectory and pose files and loop_fine_time.csv by their SHA-256, the edges'
JSON and the loop log as text, without the durations the log names. The registrations themselves are not made again (the
captures hold no points), so a change of the coarse search or of the fit is not seen here. step_checks.py runs it too."""
import argparse
import hashlib
import json
import re
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import kit_lib as kit

TEXTS = ("loop_closure_log.txt", "loop_closure_edges.json")  # kept whole in the reference, so that a difference can be named
DURATIONS = {"loop_closure_log.txt": re.compile(r"(loop\(s\) in |fine time: step )[\d.]+( s)"),
             "loop_closure_edges.json": re.compile(r'("seconds": )[\d.e+-]+()')}


def comparable(name, data):
    """A file's bytes without what differs between two runs of the same code (durations, line ends)."""
    if name not in DURATIONS:
        return data
    text = data.decode("utf-8", errors="replace").replace("\r\n", "\n")
    return DURATIONS[name].sub(r"\1-\2", text).encode("utf-8")


def result_files(folder):
    """{name: comparable bytes' SHA-256} of a replay's output folder; the parameters file has the date in its name."""
    return {f.name: hashlib.sha256(comparable(f.name, f.read_bytes())).hexdigest()
            for f in sorted(Path(folder).iterdir()) if f.is_file() and not f.name.startswith("dMapper_params_")}


def first_difference(name, made, reference):
    """The first line in which a text file differs from the reference's, for the check's message."""
    a = comparable(name, Path(made).read_bytes()).decode("utf-8", errors="replace").splitlines()
    b = comparable(name, Path(reference).read_bytes()).decode("utf-8", errors="replace").splitlines()
    for k in range(max(len(a), len(b))):
        x, y = a[k] if k < len(a) else "(no line)", b[k] if k < len(b) else "(no line)"
        if x != y:
            return f"{name} line {k + 1}: '{x.strip()[:140]}' instead of '{y.strip()[:140]}'"
    return ""


def compare(folder, ref):
    """(ok, text) of a replay's output folder against a reference folder."""
    listing = Path(ref) / "files.json"
    if not listing.is_file():
        return False, "NO REFERENCE (record it with --record from a known-good commit)"
    expected, made = json.loads(listing.read_text(encoding="utf-8")), result_files(folder)
    wrong = sorted(n for n in expected.keys() | made.keys() if expected.get(n) != made.get(n))
    if not wrong:
        return True, f"IDENTICAL: {len(made)} files"
    named = [first_difference(n, Path(folder) / n, Path(ref) / n) for n in TEXTS if n in wrong and n in made and n in expected]
    return False, f"DIFFERENT: {', '.join(wrong)}" + "".join(f" | {t}" for t in named if t)


def record(folder, ref):
    """Writes the reference folder from a replay's output folder."""
    ref = Path(ref)
    ref.mkdir(parents=True, exist_ok=True)
    for name in TEXTS:
        shutil.copyfile(Path(folder) / name, ref / name)
    (ref / "files.json").write_text(json.dumps(result_files(folder), indent=1), encoding="utf-8")


def replay(paths, capture, out, say):
    """One replay through the gate into an emptied folder; its cost."""
    shutil.rmtree(out, ignore_errors=True)
    return kit.gated_replay(paths, paths["guards"] / capture["file"], paths["guards"] / capture["settings"], Path(f"{out}.log"),
                            f"{kit.WORKTREE}:{capture['name']}", say, loop_out=out)


def check_capture(paths, capture, recording, say):
    """(name, ok, text) of one capture."""
    key = f"loop_{Path(capture['file']).parent.name}"
    out, ref = kit.run_folder(paths) / key, paths["guards"] / "refs" / key
    cost = replay(paths, capture, out, say)
    if cost["exit"] != 0:
        return capture["name"], False, f"exit {cost['exit']} | {' | '.join(cost['summary'][-1:])}"
    if recording:
        first = result_files(out)
        again = replay(paths, capture, out, say)
        if again["exit"] != 0 or result_files(out) != first:
            return capture["name"], False, "NOT RECORDED: two replays differ"
        record(out, ref)
        return capture["name"], True, f"recorded (two replays identical, {len(first)} files)"
    ok, text = compare(out, ref)
    return capture["name"], ok, f"{text} | {kit.cost_text(cost)}"


def run(paths, recording, say):
    """[(name, ok, text)] of every loop closure capture, in their order; as many at once as the gate lets through."""
    captures = paths.get("loop_capture", [])
    if not captures:
        return [("loop closure captures", False, "none listed in tools/local_paths.toml ([[loop_capture]])")]
    with ThreadPoolExecutor(max(1, int(paths["gate"]["replay_slots"]))) as pool:
        return list(pool.map(lambda c: check_capture(paths, c, recording, say), captures))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--record", action="store_true", help="write the references from this build instead of comparing")
    args = ap.parse_args()
    results = run(kit.load_paths(), args.record, lambda text: print(text, flush=True))
    for name, ok, text in results:
        print(f"{name}: {text}")
    sys.exit(0 if all(ok for _, ok, _ in results) else 1)


if __name__ == "__main__":
    main()
