"""tools/region_owners.py --survey on a small repository of its own: what came, moved and went since the last check.

    python tests/test_region_owners.py"""
import contextlib
import io
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import region_owners

LIST = """checked_to = "{commit}"
[map]
files = ["src/map.cpp", "src/moved.cpp"]
"""


class Survey(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.root = Path(self.folder.name)
        self.addCleanup(setattr, region_owners, "ROOT", region_owners.ROOT)
        region_owners.ROOT = self.root
        self.git("init", "-q")
        self.write("src/map.cpp", "one\ntwo\n")
        self.write("src/old_name.cpp", "".join(f"line {i}\n" for i in range(20)))
        self.write("src/gone.cpp", "alone\nhere\n")
        self.write("docs/regions/map.md", "a\nb\nc\n")
        self.first = self.commit()

    def git(self, *args):
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "core.autocrlf=false", *args],
                              cwd=self.root, capture_output=True, text=True, check=True).stdout.strip()

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8", newline="\n")

    def commit(self):
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "x")
        return self.git("rev-parse", "HEAD")

    def after_changes(self):
        self.write("docs/regions/owners.toml", LIST.format(commit=self.first))
        self.write("src/map.cpp", "one\ntwo\nthree\n")
        self.write("src/new.cpp", "new\n")
        (self.root / "src/old_name.cpp").rename(self.root / "src/moved.cpp")
        (self.root / "src/gone.cpp").unlink()
        self.commit()
        return region_owners.Owners()

    def test_lists_what_came_moved_and_went(self):
        self.assertEqual(sorted(region_owners.file_changes(self.after_changes())),
                         [("A", "src/new.cpp", ""), ("D", "src/gone.cpp", ""), ("R", "src/moved.cpp", "src/old_name.cpp")])

    def test_sizes_now_and_at_the_last_check(self):
        sizes = region_owners.region_sizes(self.after_changes())
        self.assertEqual(sizes["map"], [2, 23, 2, 3])            # map.cpp and moved.cpp; before: map.cpp alone under this name
        self.assertEqual(sizes["orchestrator"], [1, 1, 22, 0])   # new.cpp; before: the old name and the removed file

    def test_an_unnamed_new_file_is_marked(self):
        owners, out = self.after_changes(), io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(region_owners.survey(owners), 0)
        self.assertIn("A src/new.cpp: orchestrator, NOT NAMED", out.getvalue())
        self.assertIn("R src/moved.cpp (was src/old_name.cpp): map, named", out.getvalue())

    def test_an_unknown_commit_is_refused(self):
        owners = self.after_changes()
        owners.checked_to = "0123456"
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(region_owners.survey(owners), 1)


if __name__ == "__main__":
    unittest.main()
