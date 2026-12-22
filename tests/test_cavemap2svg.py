"""Tests of tools/cavemap2svg.py on a drawn cave map whose walls are known; no scan needed."""
import contextlib
import io
import json
import re
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
try:
    import cavemap2svg
    from PIL import Image, ImageDraw
except ImportError as missing:
    raise unittest.SkipTest(f"{missing.name} is not installed") from None

SVG = "{http://www.w3.org/2000/svg}"
W, H, FINE = 900, 600, 4  # the drawing's size, and how much finer it is drawn before it is reduced


def upper(x):
    return 200 + 40 * np.sin(x / 60)


def lower(x):
    return 300 + 25 * np.sin(x / 45)


def draw_map(path):
    """A passage from x = 300 to 850 (the upper wall broken by a 4 px gap at 600), a scale bar, a word, a framed inset."""
    im = Image.new("L", (W * FINE, H * FINE), 255)
    d = ImageDraw.Draw(im)

    def line(points, width=3):
        d.line([(x * FINE, y * FINE) for x, y in points], fill=0, width=width * FINE, joint="curve")

    for wall, start, stop in ((upper, 300, 598), (upper, 602, 850), (lower, 300, 850)):
        x = np.linspace(start, stop, 300)
        line(np.stack([x, wall(x)], 1))
    line([(600, 500), (700, 500)])
    for k in range(5):  # a word: five letters
        line([(320 + 14 * k, 90), (320 + 14 * k, 104), (328 + 14 * k, 104)], 2)
    line([(40, 60), (240, 60), (240, 540), (40, 540), (40, 58)], 2)
    line([(90, 533), (190, 533)], 2)  # the inset's own scale bar, close to its frame
    for row in range(3):  # a block of small lettering, longer than the walls' limit
        for word in range(3):  # its letters touch, so a word is one mark
            line([(500 + 95 * word + 3 * k, 550 + 9 * row + 5 * (k % 2)) for k in range(30)], 1)
    x = np.linspace(70, 210, 100)
    line(np.stack([x, 300 + 60 * np.sin(x / 30)], 1))
    for k in range(20):  # a wall seen only as dashes, 3 px apart, still a wall
        line([(x, 420 + 25 * np.sin((x - 320) / 40)) for x in range(320 + 13 * k, 331 + 13 * k)], 2)
    im.resize((W, H), Image.Resampling.BOX).save(path)


def trace(*options):
    with tempfile.TemporaryDirectory() as folder:
        png, svg = Path(folder) / "map.png", Path(folder) / "map.svg"
        draw_map(png)
        with contextlib.redirect_stdout(io.StringIO()):
            cavemap2svg.main([str(png), "-o", str(svg), *options])
        return ET.parse(svg).getroot()


def group(root, name):
    return root.find(f".//{SVG}g[@id='{name}']")


def strokes(g):
    """Each stroke of a group as its points (the ends of its curve pieces)."""
    out = []
    for path in g.iter(f"{SVG}path"):
        if path.get("stroke-width"):
            pieces = re.findall(r"[MCL]([^MCLZ]*)", path.get("d"))
            out.append(np.array([[float(v) for v in piece.split()[-2:]] for piece in pieces]))
    return out


class CaveMapToSvg(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plain, cls.enlarged = trace(), trace("--upscale", "2")

    def test_walls_lie_on_the_drawn_walls_in_source_pixels(self):
        for name, root in (("as it is", self.plain), ("enlarged", self.enlarged)):
            with self.subTest(name):
                self.assertEqual(root.get("viewBox"), f"0 0 {W} {H}")
                p = np.concatenate(strokes(group(root, "walls-1")) + strokes(group(root, "walls-2")))
                off = np.minimum(abs(p[:, 1] - upper(p[:, 0])), abs(p[:, 1] - lower(p[:, 0])))
                self.assertLess(off.max(), 1.0)

    def test_a_broken_wall_is_one_stroke(self):
        for root in (self.plain, self.enlarged):
            lengths = sorted(np.ptp(wall[:, 0]) for wall in strokes(group(root, "walls-1")) + strokes(group(root, "walls-2")))
            self.assertEqual(len(lengths), 2)
            self.assertGreater(lengths[0], 540)

    def test_a_dashed_wall_is_a_wall(self):
        self.assertGreater(np.ptp(np.concatenate(strokes(group(self.plain, "walls-3")))[:, 0]), 245)

    def test_scale_bar_is_a_straight_line_of_its_length(self):
        bars = strokes(group(self.plain, "straight"))
        self.assertEqual([len(b) for b in bars], [2])
        self.assertAlmostEqual(np.hypot(*(bars[0][1] - bars[0][0])), 100, delta=2)

    def test_lettering_is_not_in_the_walls(self):
        self.assertIsNotNone(group(self.plain, "other"))
        y = np.concatenate(strokes(group(self.plain, "walls")))[:, 1]
        self.assertGreater(y.min(), 150)
        self.assertLess(y.max(), 500)

    def test_a_framed_inset_is_apart(self):
        inset = strokes(group(self.plain, "inset-1-walls"))
        self.assertEqual(len(inset), 1)
        self.assertLess(inset[0][:, 0].max(), 215)
        bar = strokes(group(self.plain, "inset-1-straight"))
        self.assertEqual(len(bar), 1)
        self.assertAlmostEqual(np.hypot(*(bar[0][1] - bar[0][0])), 100, delta=2)
        self.assertGreater(np.concatenate(strokes(group(self.plain, "walls")))[:, 0].min(), 295)

    def test_one_group_holds_everything_and_the_scale_is_not_claimed(self):
        drawn = [e.get("id") for e in self.plain if e.tag == f"{SVG}g"]
        self.assertEqual(drawn, ["map"])
        self.assertIsNone(json.loads(self.plain.find(f"{SVG}metadata").text)["metres_per_unit"])


if __name__ == "__main__":
    unittest.main()
