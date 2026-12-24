#!/usr/bin/env python3
"""Draw the guide's cave picture: a made-up cave seen from above, in points, with a survey drawn over it (needs numpy, Pillow).

    python tools/docs_cave_picture.py [folder]     writes cave-dark.webp and cave-light.webp (default docs/guide/pictures)

It is a drawing, not a recording. A picture of a real cave can take its place: the same two files, see-through where the
page shall show.
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 2400, 900
# passages: x, y, half width at each knot
PASSAGES = [
    [(-60, 560, 60), (180, 600, 52), (400, 520, 40), (600, 560, 66), (800, 470, 46), (1010, 430, 74), (1230, 470, 150),
     (1420, 430, 172), (1600, 500, 96), (1760, 600, 50), (1930, 560, 62), (2110, 440, 88), (2280, 380, 60), (2460, 400, 52)],
    [(1420, 430, 90), (1470, 250, 52), (1610, 160, 40), (1790, 140, 56), (1950, 190, 34), (2070, 320, 30), (2110, 440, 40)],
    [(1230, 470, 70), (1190, 660, 44), (1290, 770, 36), (1470, 790, 52), (1640, 740, 26), (1760, 600, 30)],
    [(600, 560, 40), (560, 390, 30), (640, 270, 36), (790, 230, 52), (900, 170, 22), (960, 90, 14)],
    [(1930, 560, 40), (2030, 700, 34), (2190, 760, 50), (2330, 730, 24), (2420, 760, 14)],
]
PILLARS = [(1330, 390, 26), (1440, 500, 34), (1210, 440, 17), (1510, 400, 14), (1385, 545, 12), (640, 585, 12), (1480, 785, 14)]
THEMES = {  # the colours from the high to the low places, the survey's line, how strong the points are
    "dark": ([(255, 206, 128), (226, 142, 78), (150, 112, 108), (98, 136, 160), (80, 158, 178)], (255, 233, 200), 0.85),
    "light": ([(168, 92, 22), (140, 74, 36), (112, 84, 74), (66, 92, 110), (40, 96, 112)], (58, 42, 28), 0.50),
}


def smooth_line(knots, step=7.0):
    """The knots joined by a Catmull-Rom curve, a point every `step` pixels: x, y, half width."""
    k = np.array(knots, float)
    k = np.vstack([2 * k[0] - k[1], k, 2 * k[-1] - k[-2]])
    out = []
    for a, b, c, d in zip(k, k[1:], k[2:], k[3:]):
        t = np.linspace(0, 1, max(2, int(np.hypot(*(c - b)[:2]) / step)), endpoint=False)[:, None]
        out.append(0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t**2 + (3 * b - a - 3 * c + d) * t**3))
    line = np.vstack(out)
    line[:, 2] = np.maximum(line[:, 2], 8)
    return line


def noise(rng, cell):
    """Smooth noise over the picture, about -1 to 1, its lumps `cell` pixels wide."""
    grid = rng.standard_normal((H // cell + 4, W // cell + 4)).astype(np.float32)
    image = Image.fromarray(grid).resize((grid.shape[1] * cell, grid.shape[0] * cell), Image.BICUBIC)
    return np.asarray(image)[cell:cell + H, cell:cell + W]


def rock_distance(rng):
    """For each pixel its distance to the wall: below 0 inside the cave."""
    small = 4
    y, x = np.mgrid[0:H:small, 0:W:small].astype(np.float32)
    distance = np.full(x.shape, 1e6, np.float32)
    for passage in PASSAGES:
        for px, py, half in smooth_line(passage):
            distance = np.minimum(distance, np.hypot(x - px, y - py) - half)
    distance = np.asarray(Image.fromarray(distance).resize((W, H), Image.BICUBIC)).copy()
    distance += 15 * noise(rng, 64) + 8 * noise(rng, 26) + 3.5 * noise(rng, 11)
    yy, xx = np.mgrid[0:H, 0:W]
    for px, py, half in PILLARS:
        distance = np.maximum(distance, half - np.hypot(xx - px, yy - py) + 3 * noise(rng, 17))
    return distance


def points(rng, distance, count=2_600_000):
    """Places of the points: many on the walls, fewer on the floor, more along its height lines."""
    floor = 30 * noise(rng, 90) + 12 * noise(rng, 34) - 0.35 * distance
    slope = 0.13 * noise(rng, 190)
    x, y = rng.uniform(0, W - 1, count), rng.uniform(0, H - 1, count)
    at = (y.astype(int), x.astype(int))
    d, h = distance[at], floor[at]
    chance = np.exp(-np.square((d + 2) / 3.4))
    chance += 0.20 * np.exp(-np.square(np.minimum(d + 9, 0) / 16)) * (d < -4)
    chance += 0.5 * (np.abs(h / 13 - np.round(h / 13)) < 0.06) * (d < -8)
    chance += 0.035 * (d < 0) + 0.10 * np.exp(-np.maximum(d, 0) / 7) * (d > 0)
    kept = rng.random(count) < chance
    height = np.clip(0.52 - 0.46 * (x / W * 2 - 1) + slope[at] + 0.05 * rng.standard_normal(count), 0, 1)
    return x[kept], y[kept], height[kept], np.exp(-np.square(np.minimum(d[kept] + 2, 0) / 9))


def cloud(rng, distance, colours, strength):
    """The points as a see-through picture."""
    x, y, height, wall = points(rng, distance)
    ramp, place = np.array(colours, float), (1 - height) * (len(colours) - 1)
    low = np.minimum(place.astype(int), len(colours) - 2)
    colour = ramp[low] + (ramp[low + 1] - ramp[low]) * (place - low)[:, None]
    weight = strength * (0.45 + 0.55 * wall)
    total, mixed = np.zeros((H, W)), np.zeros((H, W, 3))
    at = (np.round(y).astype(int), np.round(x).astype(int))
    np.add.at(total, at, weight)
    np.add.at(mixed, at, colour * weight[:, None])
    rgba = np.zeros((H, W, 4), np.uint8)
    rgba[..., :3] = np.divide(mixed, total[..., None], out=np.zeros_like(mixed), where=total[..., None] > 0)
    rgba[..., 3] = np.clip(1 - np.exp(-1.5 * total), 0, 1) * 255
    return Image.fromarray(rgba, "RGBA")


def survey(colour):
    """The survey drawn over the cave: lines from station to station, cross-sections, the scale and the north."""
    big = 2
    image = Image.new("RGBA", (W * big, H * big), (*colour, 0))
    draw = ImageDraw.Draw(image)
    font = ImageFont.truetype("segoeui.ttf", 21 * big)

    def line(at, alpha=150, width=1.6):
        draw.line([(px * big, py * big) for px, py in at], fill=(*colour, alpha), width=round(width * big), joint="curve")

    for number, passage in enumerate(PASSAGES):
        stations = [(k[0], k[1]) for k in passage]
        line(stations)
        joins = {(k[0], k[1]) for k in PASSAGES[0]}
        for px, py in [s for s in stations if number == 0 or s not in joins]:
            r = 8
            draw.polygon([(px * big, (py - r) * big), ((px + r) * big, (py + r * .75) * big), ((px - r) * big, (py + r * .75) * big)],
                         outline=(*colour, 235), fill=(*colour, 60), width=big * 2)
    rng = np.random.default_rng(5)
    for name, a, b, middle, size in [("A", (1010, 330), (1010, 540), (1110, 170), (62, 50)), ("B", (1420, 220), (1420, 650), (1750, 350), (96, 58)),
                                     ("C", (2280, 290), (2280, 480), (2265, 590), (60, 44))]:
        for k in range(0, 100, 8):   # where it is cut: a broken line
            line([(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) for t in (k / 100, (k + 4.5) / 100)], 190)
        turn = np.linspace(0, 2 * np.pi, 61)
        rough = 1 + sum(rng.normal(0, .055) * np.sin(n * turn + rng.uniform(0, 6)) for n in range(2, 9))
        ring = np.stack([middle[0] + size[0] * rough * np.cos(turn), middle[1] + size[1] * rough * np.minimum(np.sin(turn), .62)], 1)
        ring[-1] = ring[0]
        line(ring.tolist(), 220, 2)
        draw.text((a[0] * big, (a[1] - 16) * big), name, font=font, fill=(*colour, 230), anchor="mm")
        draw.text((middle[0] * big, (middle[1] - 2) * big), name, font=font, fill=(*colour, 230), anchor="mm")
    x, y = 2010, 85   # the scale
    for k in range(4):
        box = [(x + 60 * k) * big, y * big, (x + 60 * (k + 1)) * big, (y + 8) * big]
        draw.rectangle(box, outline=(*colour, 220), fill=(*colour, 200 if k % 2 == 0 else 0), width=big)
    for k, text in ((0, "0"), (2, "10"), (4, "20 m")):
        draw.text(((x + 60 * k) * big, (y - 15) * big), text, font=font, fill=(*colour, 220), anchor="mm")
    x, y = 2330, 130   # the north
    draw.polygon([(x * big, (y - 52) * big), ((x + 13) * big, (y + 22) * big), (x * big, (y + 8) * big)], fill=(*colour, 210))
    draw.polygon([(x * big, (y - 52) * big), ((x - 13) * big, (y + 22) * big), (x * big, (y + 8) * big)], outline=(*colour, 220), width=big)
    draw.text((x * big, (y - 70) * big), "N", font=font, fill=(*colour, 230), anchor="mm")
    return image.resize((W, H), Image.LANCZOS)


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "docs" / "guide" / "pictures"
    folder.mkdir(parents=True, exist_ok=True)
    distance = rock_distance(np.random.default_rng(3))
    for name, (colours, ink, strength) in THEMES.items():
        picture = Image.alpha_composite(cloud(np.random.default_rng(7), distance, colours, strength), survey(ink))
        picture.save(folder / f"cave-{name}.webp", quality=72, alpha_quality=70, method=6)
        print(folder / f"cave-{name}.webp", (folder / f"cave-{name}.webp").stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main()
