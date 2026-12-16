"""Complexity ratchet for C++ changes: what a change adds or makes worse, measured with lizard.

Every function of the C++ files a change touches is measured before and after it (lizard: cyclomatic complexity CCN,
lines of code NLOC, parameters). A change FAILS when it
  - adds a function over a limit, or
  - makes a function that is already over a limit worse in that measure.
Functions over a limit that the change leaves as they were are listed, not failed: the code has 130 of them (2026-12-16)
and they are cleaned up as they are worked on. A function that comes under a limit is named as an improvement.

    python tools/complexity_check.py                 # the working tree (staged and not) against HEAD: before a commit
    python tools/complexity_check.py --range a..b    # the commits a..b (a branch before its merge)
    python tools/complexity_check.py --all           # every function over a limit in src/ (no comparison)

Limits: --ccn 15, --nloc 100, --params 8. Exit 0: nothing added or worse; 1: something is; 2: bad use.
Needs lizard (python -m pip install --user lizard; the user's decision, 2026-12-16).
"""
import argparse
import subprocess
import sys
from pathlib import Path

try:
    import lizard
except ImportError:  # named, not worked around (CLAUDE.md: missing tools)
    print("complexity_check: lizard is missing: python -m pip install --user lizard", file=sys.stderr)
    sys.exit(2)

ROOT = Path(__file__).resolve().parents[1]
SUFFIXES = (".cpp", ".h", ".hpp", ".cc")
MEASURES = (("ccn", "complexity"), ("nloc", "lines"), ("params", "parameters"))


def measure(name, code):
    """Every function of a source text: {long name: {ccn, nloc, params, line}}; one name twice keeps the larger."""
    out = {}
    for f in lizard.analyze_file.analyze_source_code(name, code).function_list:
        m = {"ccn": f.cyclomatic_complexity, "nloc": f.nloc, "params": f.parameter_count, "line": f.start_line}
        old = out.get(f.long_name)
        if old is None or (m["ccn"], m["nloc"]) > (old["ccn"], old["nloc"]):
            out[f.long_name] = m
    return out


def over(m, limits):
    return [key for key, _ in MEASURES if m[key] > limits[key]]


def compare(before, after, limits):
    """The functions of one file before and after: (failures, kept, improved), each a list of (name, text)."""
    failures, kept, improved = [], [], []
    for name, m in sorted(after.items(), key=lambda item: item[1]["line"]):
        above = over(m, limits)
        old = before.get(name)
        if old is None:
            if above:
                failures.append((name, m, "new, over " + ", ".join(f"{w} {m[k]} > {limits[k]}" for k, w in MEASURES if k in above)))
            continue
        worse = [k for k in above if m[k] > old[k]]
        if worse:
            failures.append((name, m, "worse: " + ", ".join(f"{w} {old[k]} -> {m[k]} (limit {limits[k]})" for k, w in MEASURES if k in worse)))
        elif above:
            kept.append((name, m, "over, not made worse: " + ", ".join(f"{w} {m[k]}" for k, w in MEASURES if k in above)))
        elif over(old, limits):
            improved.append((name, m, "now within the limits"))
    return failures, kept, improved


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace", check=True).stdout


def at(ref, path):
    """A file's text at a commit; empty when it did not exist there."""
    try:
        return git("show", f"{ref}:{path}")
    except subprocess.CalledProcessError:
        return ""


def changed_files(base, head):
    """The C++ files changed between base and head (head None: the working tree, staged and not, with new files)."""
    if head is None:
        names = git("diff", "--name-only", base).splitlines() + git("ls-files", "--others", "--exclude-standard").splitlines()
    else:
        names = git("diff", "--name-only", f"{base}..{head}").splitlines()
    return sorted({n for n in names if n.endswith(SUFFIXES)})


def check(base, head, limits):
    failures, kept, improved = [], [], []
    for path in changed_files(base, head):
        if head is None:
            file = ROOT / path
            after_text = file.read_text(encoding="utf-8", errors="replace") if file.exists() else ""
        else:
            after_text = at(head, path)
        f, k, i = compare(measure(path, at(base, path)), measure(path, after_text), limits)
        failures += [(path, *x) for x in f]
        kept += [(path, *x) for x in k]
        improved += [(path, *x) for x in i]
    return failures, kept, improved


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--range", help="a..b: the commits from a to b; default: the working tree against HEAD")
    p.add_argument("--all", action="store_true", help="every function over a limit under src/")
    p.add_argument("--ccn", type=int, default=15)
    p.add_argument("--nloc", type=int, default=100)
    p.add_argument("--params", type=int, default=8)
    a = p.parse_args(argv)
    limits = {"ccn": a.ccn, "nloc": a.nloc, "params": a.params}

    if a.all:
        rows = []
        for file in sorted((ROOT / "src").rglob("*")):
            if file.suffix in SUFFIXES:
                for name, m in measure(str(file), file.read_text(encoding="utf-8", errors="replace")).items():
                    if over(m, limits):
                        rows.append((m["ccn"], file.relative_to(ROOT).as_posix(), m["line"], name, m))
        for ccn, path, line, name, m in sorted(rows, reverse=True):
            print(f"{path}:{line}: {name}: complexity {m['ccn']}, lines {m['nloc']}, parameters {m['params']}")
        print(f"complexity check: {len(rows)} functions over the limits (complexity {a.ccn}, lines {a.nloc}, parameters {a.params})")
        return 0

    if a.range:
        if ".." not in a.range:
            print("complexity_check: --range takes a..b", file=sys.stderr)
            return 2
        base, head = a.range.split("..", 1)
    else:
        base, head = "HEAD", None
    failures, kept, improved = check(base, head, limits)
    for title, rows in (("FAIL", failures), ("kept", kept), ("better", improved)):
        for path, name, m, text in rows:
            print(f"{title}: {path}:{m['line']}: {name}: {text}")
    print(f"complexity check: {'FAILED' if failures else 'ok'}: {len(failures)} added or made worse, {len(kept)} over and kept as they were, "
          f"{len(improved)} brought within (complexity {a.ccn}, lines {a.nloc}, parameters {a.params})")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
