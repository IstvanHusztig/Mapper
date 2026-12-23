"""Checks the ownership list (docs/regions/owners.toml), and what a branch touches outside its region.

    python tools/region_owners.py                                   # is the list consistent?
    python tools/region_owners.py --owner src/domain/ndt_map.cpp    # who owns a file (and its functions)?
    python tools/region_owners.py --diff <base>..<branch> --region map
    python tools/region_owners.py --survey                          # what is new since the last check, how big is each region?

The list names files (or globs) and functions ("file::function", which override their file's owner) per region, and the
shared test files; whatever it does not name is the orchestrator's. A file named exactly by one region belongs to it even
where another region's glob covers it (tools/revisit_fit.py: the back-end's, inside the verification's tools/**). Without
arguments: every named file exists (a glob matches something), nothing is named twice (two exact names or two globs),
every named function is found in its file. Exit 0 only then.

`planned` entries of a region (files or globs, as `files`) name files that a change is about to create: they need not
exist, a new file that matches one is the region's in --diff, and a tracked file that matches one is the region's as if
named in `files`. The summary counts the planned entries without a file.

With --diff: the files the range changes, and in files that are not the region's own, the functions the changed lines lie
in (read from the range's right-hand side); everything outside the region's entries is listed with its owner. A shared
test file is listed for the orchestrator to read and does not fail the check. Exit 1 when the range leaves the region.
An agent's definition cannot fence it into paths: this check is the fence (docs/regions/README.md).

With --survey (read-only; the weekly region check, docs/regions/README.md): per region its source files and lines now and
at the commit `checked_to` of the list (the last check whose plan was carried out), the lines of its knowledge file, and
the files added, renamed or removed since that commit with their owners. It measures and decides nothing.

The function reader is tools/function_sizes.py's (rough: a lambda counts inside its function; lines outside any function
are "file scope" and belong to the file's owner)."""
import argparse
import fnmatch
import re
import subprocess
import sys
import tomllib
from pathlib import Path

from function_sizes import functions_in

ROOT = Path(__file__).resolve().parents[1]
ORCHESTRATOR = "orchestrator"


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace").stdout


class Owners:
    def __init__(self):
        with (ROOT / "docs/regions/owners.toml").open("rb") as f:
            data = tomllib.load(f)
        self.shared_tests = data.pop("shared_tests", [])
        self.checked_to = data.pop("checked_to", "")   # the commit the last region check went up to
        self.regions = data
        self.tracked = [l for l in git("ls-files").splitlines() if l]
        self.problems = []
        self.planned = []   # (pattern, region): entries that need not exist yet
        self.file_owner = {}
        self.function_owner = {}
        exact = {}   # file -> True when its owner names it exactly (an exact name wins over another region's glob)
        for region, entry in self.regions.items():
            planned = entry.get("planned", [])
            self.planned += [(pattern, region) for pattern in planned]
            for pattern in entry.get("files", []) + planned:
                is_glob = any(c in pattern for c in "*?[")
                matched = [f for f in self.tracked if fnmatch.fnmatchcase(f, pattern)] if is_glob else \
                          ([pattern] if pattern in self.tracked else [])
                if not matched and pattern not in planned:
                    self.problems.append(f"{region}: no tracked file matches {pattern}")
                for f in matched:
                    if f in self.file_owner and self.file_owner[f] != region:
                        if exact[f] and is_glob:
                            continue   # the earlier region names it exactly: it keeps it
                        if is_glob or exact[f]:   # two globs, or two exact names
                            self.problems.append(f"{f} is named by {self.file_owner[f]} and by {region}")
                        # otherwise this exact name takes the file from the earlier region's glob
                    self.file_owner[f] = region
                    exact[f] = not is_glob
            for item in entry.get("functions", []):
                file, _, name = item.partition("::")
                if (file, name) in self.function_owner:
                    self.problems.append(f"{item} is named by {self.function_owner[(file, name)]} and by {region}")
                self.function_owner[(file, name)] = region
        for f in self.shared_tests:
            if f not in self.tracked:
                self.problems.append(f"shared test file {f} does not exist")
            if f in self.file_owner:
                self.problems.append(f"shared test file {f} is also named by {self.file_owner[f]}")

    def owner_of_file(self, file):
        if file in self.file_owner:
            return self.file_owner[file]
        for pattern, region in self.planned:   # a file that is not tracked here yet (new on a branch)
            if fnmatch.fnmatchcase(file, pattern):
                return region
        return ORCHESTRATOR

    def owner_of_function(self, file, name):
        return self.function_owner.get((file, name), self.owner_of_file(file))

    def check_functions(self):
        for (file, name), region in self.function_owner.items():
            path = ROOT / file
            if not path.is_file():
                self.problems.append(f"{region}: {file}::{name}: the file does not exist")
                continue
            names = {n.split("::")[-1] for _, _, n in functions_in(path.read_text(encoding="utf-8-sig", errors="replace").splitlines())}
            if name not in names:
                self.problems.append(f"{region}: {file}::{name}: no such function in the file")


def touched_functions(range_spec, file):
    """The functions (or "file scope") the range's changed lines lie in, on its right-hand side."""
    right = range_spec.split("..")[-1] or "HEAD"
    text = git("show", f"{right}:{file}")
    spans = [(first, first + length - 1, name.split("::")[-1]) for length, first, name in functions_in(text.splitlines())]
    touched = set()
    for hunk in re.finditer(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@", git("diff", "-U0", range_spec, "--", file), re.M):
        start, count = int(hunk.group(1)), int(hunk.group(2) or 1)
        for line in range(start, start + max(count, 1)):
            inside = [name for first, last, name in spans if first <= line <= last]
            touched.add(inside[0] if inside else "file scope")
    return sorted(touched)


def check_diff(owners, range_spec, region):
    if region not in owners.regions and region != ORCHESTRATOR:
        sys.exit(f"unknown region {region}; the list has: {', '.join(owners.regions)}")
    outside, shared, own = [], [], 0
    for file in [l for l in git("diff", "--name-only", range_spec).splitlines() if l]:
        if file in owners.shared_tests:
            shared.append(file)
        elif owners.owner_of_file(file) == region and not any(f == file for f, _ in owners.function_owner):
            own += 1
        elif any(f == file for f, _ in owners.function_owner) or owners.owner_of_file(file) == region:
            # a file with function entries: owner by function
            for name in touched_functions(range_spec, file):
                owner = owners.owner_of_file(file) if name == "file scope" else owners.owner_of_function(file, name)
                if owner == region:
                    own += 1
                else:
                    outside.append(f"{file}::{name} ({owner})")
        else:
            outside.append(f"{file} ({owners.owner_of_file(file)})")
    print(f"{range_spec} for {region}: {own} own file(s) or function(s), {len(shared)} shared test file(s), {len(outside)} outside")
    for f in shared:
        print(f"  shared test file, for the orchestrator to read: {f}")
    for f in outside:
        print(f"  outside {region}: {f}")
    return 1 if outside else 0


def lines_at(commit, file):
    return git("show", f"{commit}:{file}").count("\n")


def region_sizes(owners):
    """Per owner: source files, lines now, lines at checked_to (by today's owners), lines of the knowledge file."""
    changed = set(git("diff", "--name-only", "--no-renames", f"{owners.checked_to}..HEAD", "--", "src/").splitlines())
    sizes = {region: [0, 0, 0] for region in [*owners.regions, ORCHESTRATOR]}
    for file in {f for f in owners.tracked if f.startswith("src/")} | changed:
        if file.endswith("toml.hpp"):   # third-party
            continue
        now = lines_at("HEAD", file)
        size = sizes[owners.owner_of_file(file)]
        size[0] += now > 0
        size[1] += now
        size[2] += lines_at(owners.checked_to, file) if file in changed else now
    for region, size in sizes.items():
        knowledge = ROOT / f"docs/regions/{region}.md"
        size.append(len(knowledge.read_text(encoding="utf-8").splitlines()) if knowledge.is_file() else 0)
    return sizes


def file_changes(owners):
    """The files added (A), renamed (R, with the old name) and removed (D) since checked_to: (kind, file, old name)."""
    changes = []
    for line in git("diff", "--name-status", "-M", "--diff-filter=ARD", f"{owners.checked_to}..HEAD", "--",
                    "src/", "tests/", "tools/", "checks/").splitlines():
        kind, *names = line.split("\t")
        changes.append((kind[0], names[-1], names[0] if len(names) > 1 else ""))
    return changes


def survey(owners):
    if not owners.checked_to or not git("rev-parse", "--verify", "-q", f"{owners.checked_to}^{{commit}}"):
        print(f"problem: checked_to '{owners.checked_to}' in docs/regions/owners.toml is no commit of this repository")
        return 1
    print(f"region check of {git('rev-parse', '--short', 'HEAD').strip()}, since {owners.checked_to}")
    print(f"{'region':16}{'src files':>10}{'lines':>8}{'before':>8}{'knowledge file':>16}")
    for region, (files, now, before, knowledge) in region_sizes(owners).items():
        print(f"{region:16}{files:>10}{now:>8}{before:>8}{knowledge or '-':>16}")
    changes = file_changes(owners)
    print(f"files added, renamed or removed since: {len(changes)}")
    for kind, file, old in changes:
        named = "named" if file in owners.file_owner or file in owners.shared_tests else "NOT NAMED"
        print(f"  {kind} {file}" + (f" (was {old})" if old else "") + ("" if kind == "D" else f": {owners.owner_of_file(file)}, {named}"))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--diff", metavar="RANGE", help="a git range, e.g. main..region/map/split")
    ap.add_argument("--region", help="the region the range belongs to (with --diff)")
    ap.add_argument("--owner", metavar="FILE", help="print who owns a file and the functions in it")
    ap.add_argument("--survey", action="store_true", help="region sizes and the files that came or went since the last check")
    args = ap.parse_args()
    owners = Owners()
    owners.check_functions()
    for p in owners.problems:
        print("problem:", p)
    if args.owner:
        file = Path(args.owner).as_posix()
        kind = "shared test file (any region may add or change the cases of its own code; the branch check lists it without failing); default owner " if file in owners.shared_tests else ""
        print(f"{file}: {kind}{owners.owner_of_file(file)}")
        for (f, name), region in sorted(owners.function_owner.items()):
            if f == file:
                print(f"  {name}: {region}")
    if args.diff:
        if not args.region:
            sys.exit("--diff needs --region")
        sys.exit(1 if owners.problems else check_diff(owners, args.diff, args.region))
    if args.survey and survey(owners):
        sys.exit(1)
    if not args.owner:
        named = len(owners.file_owner)
        code = [f for f in owners.tracked if f.startswith(("src/", "tests/"))]
        print(f"ownership list: {len(owners.regions)} owners, {named} files and {len(owners.function_owner)} functions named, "
              f"{len(owners.shared_tests)} shared test files; {sum(f not in owners.file_owner and f not in owners.shared_tests for f in code)} "
              f"of {len(code)} files under src/ and tests/ are the orchestrator's by default; "
              f"{sum(not any(fnmatch.fnmatchcase(f, p) for f in owners.tracked) for p, _ in owners.planned)} of {len(owners.planned)} "
              f"planned entries without a file yet; {len(owners.problems)} problem(s)")
    sys.exit(1 if owners.problems else 0)


if __name__ == "__main__":
    main()
