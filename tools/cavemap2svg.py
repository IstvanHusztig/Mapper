"""Turn a scan of an old cave map into a clean, scalable SVG whose walls a program can match with a measured map.

    python tools/cavemap2svg.py map.png [-o map.svg]
    python tools/cavemap2svg.py small_scan.png --upscale 4 --faint --trim-border [--rotate 90]
    python tools/cavemap2svg.py map.png --mode outline          every mark as a filled outline, closest to the original

The coordinates are pixels of the source image (after --rotate), whatever --upscale is. Everything drawn is inside
<g id="map">: put one transform on it to scale, turn and move the map. Inside it, one group per kind of mark:
    walls     walls-1, walls-2 ...: one group per connected drawing, the largest first; a line is one stroke
    straight  scale bars, level marks and other straight lines, each two points
    other     lettering, arrows and symbols, as filled outlines
    inset-N   what stands inside a drawn frame (it may have a scale of its own), with the same groups inside
Needs numpy, scipy, pillow, scikit-image and potracer (GPL; this tool only, never part of dMapper).
"""
import argparse
import json
import math
import sys
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np
import potrace
from PIL import Image, ImageOps
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
from skimage.filters import threshold_otsu
from skimage.morphology import skeletonize

EIGHT = np.ones((3, 3), bool)
SCALE = 1.0  # source pixels per traced pixel, set once in convert
NEIGHBOURS = [(-1, 0), (0, 1), (1, 0), (0, -1), (-1, -1), (-1, 1), (1, 1), (1, -1)]


# ---------- image -> masks ----------

def load_rgb(path, upscale, rotate=0):
    im = ImageOps.exif_transpose(Image.open(path)).convert("RGBA")
    if rotate:
        im = im.rotate(-rotate, expand=True)
    page = Image.new("RGBA", im.size, "white")
    page.alpha_composite(im)
    im = page.convert("RGB")
    if upscale != 1:
        im = im.resize((round(im.width * upscale), round(im.height * upscale)),
                       Image.Resampling.LANCZOS)
    return np.asarray(im, dtype=np.float32)


def flatten_background(rgb):
    """Divide out shadows and paper tone, using the locally brightest paper."""
    h, w = rgb.shape[:2]
    step = max(1, max(h, w) // 400)
    out = np.empty_like(rgb)
    for c in range(3):
        small = ndi.zoom(ndi.uniform_filter(rgb[..., c], step), 1 / step, order=1)
        paper = ndi.gaussian_filter(ndi.percentile_filter(small, 85, size=31), 8)
        paper = ndi.zoom(paper, (h / paper.shape[0], w / paper.shape[1]), order=1)
        out[..., c] = rgb[..., c] / np.maximum(paper[:h, :w], 1) * 255
    return np.clip(out, 0, 255)


def despeckle(mask, min_area):
    """Remove isolated specks, and fill pinholes, smaller than min_area pixels."""
    if min_area <= 1:
        return mask
    for invert in (False, True):
        m = ~mask if invert else mask
        labels, n = ndi.label(m, None if invert else EIGHT)
        if n:
            keep = np.bincount(labels.ravel()) >= min_area
            keep[0] = False
            m = keep[labels]
        mask = ~m if invert else m
    return mask


def faint_lines(grey, level, contrast, radius):
    """Threshold halfway between the darkest and lightest pixel nearby, so thin
    grey lines survive. Anything darker than the global level counts as well."""
    size = 2 * radius + 1
    dark = grey <= level
    grey = ndi.gaussian_filter(grey, radius / 8)
    low = ndi.uniform_filter(ndi.minimum_filter(grey, size), size)
    high = ndi.uniform_filter(ndi.maximum_filter(grey, size), size)
    local = (grey <= (low + high) / 2) & (high - low >= contrast)
    return local | dark


def trim_border(mask, margin=0.015):
    """Remove scanner edges: ink touching the image edge or lying right beside it."""
    labels, _ = ndi.label(mask, EIGHT)
    h, w = mask.shape
    m = margin * max(h, w)
    keep = [False]
    for y, x in ndi.find_objects(labels):
        touches = y.start <= 1 or x.start <= 1 or y.stop >= h - 1 or x.stop >= w - 1
        beside = y.stop < m or x.stop < m or y.start > h - m or x.start > w - m
        keep.append(not (touches or beside))
    return np.array(keep)[labels]


def cluster_colours(pixels, k, rounds=25):
    """Small k-means with farthest-point seeding. Returns the centres."""
    rng = np.random.default_rng(0)
    sample = pixels[rng.choice(len(pixels), min(len(pixels), 20000), replace=False)]
    centres = [np.median(sample, axis=0)]
    while len(centres) < k:
        d = np.min([((sample - c) ** 2).sum(1) for c in centres], axis=0)
        centres.append(sample[d.argmax()])
    centres = np.array(centres)
    for _ in range(rounds):
        nearest = ((sample[:, None] - centres) ** 2).sum(2).argmin(1)
        for i in range(k):
            if (nearest == i).any():
                centres[i] = sample[nearest == i].mean(0)
    return centres


def build_masks(rgb, args):
    """Return (ink mask, [(hex colour, mask), ...])."""
    grey = rgb @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
    coloured = np.zeros(grey.shape, bool)
    layers = []
    if args.colors:
        chroma = rgb.max(2) - rgb.min(2)
        coloured = ndi.binary_opening(chroma > args.chroma, EIGHT)
        if coloured.any():
            pixels = rgb[coloured]
            centres = cluster_colours(pixels, args.colors)
            which = np.full(grey.shape, -1)
            which[coloured] = np.concatenate([
                ((p[:, None] - centres) ** 2).sum(2).argmin(1)
                for p in np.array_split(pixels, len(pixels) // 200000 + 1)])
            for i in range(args.colors):
                mask = despeckle(which == i, args.despeckle)
                if mask.any():
                    r, g, b = np.median(rgb[which == i], axis=0).astype(int)
                    layers.append((f"#{r:02x}{g:02x}{b:02x}", mask))
    rest = grey[~coloured]
    if args.threshold is not None:
        level = args.threshold
    elif rest.size and rest.max() > rest.min():
        level = float(threshold_otsu(rest))
    else:
        level = 128
    print(f"  ink threshold: {level:.0f} (change with --threshold)")
    if args.invert:
        grey, level = 255 - grey, 255 - level
    if args.faint:
        radius = max(2, round(3 * args.upscale))
        ink = faint_lines(grey, level, args.faint, radius) & ~coloured
    else:
        ink = (grey <= level) & ~coloured
    if args.trim_border:
        ink = trim_border(ink)
    return despeckle(ink, args.despeckle), layers


def touching_groups(mask, gap):
    """Label the ink so that marks less than gap pixels apart share a label."""
    near = ndi.distance_transform_edt(~mask) <= gap / 2
    labels, n = ndi.label(near, EIGHT)
    return np.where(mask, labels, 0), n


def is_frame(piece, size):
    """A drawn rectangle: all ink close to the box's edges, and all four sides there."""
    h, w = piece.shape
    m = max(2, round(0.012 * size))
    if min(h, w) < 0.1 * size:
        return False
    inner = piece[m:-m, m:-m]
    sides = [piece[:m].any(0), piece[-m:].any(0), piece[:, :m].any(1), piece[:, -m:].any(1)]
    return inner.sum() < 0.02 * piece.sum() and all(s.mean() > 0.8 for s in sides)


def straight_line(piece, y0, x0, size):
    """(start, end, width) when the ink is one straight line of some length, else None."""
    yx = np.argwhere(piece) + 0.5
    if len(yx) < 2:
        return None
    p = yx[:, ::-1] + [x0, y0]
    centre = p.mean(0)
    axis = np.linalg.eigh(np.cov((p - centre).T))[1][:, 1]
    along, across = (p - centre) @ axis, (p - centre) @ [-axis[1], axis[0]]
    length = np.ptp(along)
    if length < 0.04 * size or np.ptp(across) > max(3, 0.008 * size) or np.ptp(across) > 0.12 * length:
        return None
    return centre + axis * along.min(), centre + axis * along.max(), max(1.0, len(p) / length)


def is_lettering(piece):
    """A block of words: no mark runs through much of it, and yet the ink fills its box (a broken wall's does not)."""
    longest = max(max(s.stop - s.start for s in b) for b in ndi.find_objects(ndi.label(piece, EIGHT)[0]))
    return longest < 0.4 * max(piece.shape) and piece.mean() > 0.12


def sort_marks(ink, args, size):
    """Split ink into walls (masks, largest first), straight lines, the rest and framed insets."""
    labels, _ = touching_groups(ink, args.gap * size)
    boxes = ndi.find_objects(labels)
    insets = [(i, b) for i, b in enumerate(boxes, 1) if is_frame(labels[b] == i, size)]
    inside = np.zeros(ink.shape, bool)
    parts = []
    for i, b in sorted(insets, key=lambda f: f[1][1].start):
        area = np.zeros(ink.shape, bool)
        area[b] = True
        m = max(2, round(0.005 * size))
        marks, _ = ndi.label(labels[b] == i, EIGHT)
        edge = np.ones(marks.shape, bool)
        edge[m:-m, m:-m] = False
        frame = np.zeros(ink.shape, bool)
        frame[b] = np.isin(marks, np.setdiff1d(marks[edge], [0]))  # a mark clear of the edge only stands close to it
        parts.append(ink & area & ~frame & ~inside)
        inside |= area
    walls, straight, other = [], [], np.zeros(ink.shape, bool)
    for i, b in enumerate(boxes, 1):
        piece = (labels[b] == i) & ~inside[b]
        if not piece.any():
            continue
        line = straight_line(piece, b[0].start, b[1].start, size)
        extent = max(s.stop - s.start for s in b)
        if line:
            straight.append(line)
        elif extent >= args.wall_size * size and not is_lettering(piece):
            whole = np.zeros(ink.shape, bool)
            whole[b] = piece
            walls.append((extent, whole))
        else:
            other[b] |= piece
    walls.sort(key=lambda w: -w[0])
    return [w for _, w in walls], straight, other, parts


# ---------- masks -> paths ----------

def num(v):
    return f"{v:.2f}".rstrip("0").rstrip(".")


def pt(x, y):
    return f"{num(x * SCALE)} {num(y * SCALE)}"


def outline_path(mask, args):
    """Trace filled shapes with potrace. Returns SVG path data."""
    if not mask.any():
        return ""
    # potracer treats True as white paper, so hand it the inverse.
    curves = potrace.Bitmap(~mask).trace(
        turdsize=0, alphamax=args.smooth, opttolerance=args.tolerance)
    out = []
    for curve in curves:
        s = curve.start_point
        out.append(f"M{pt(s.x, s.y)}")
        for seg in curve.segments:
            e = seg.end_point
            if seg.is_corner:
                out.append(f"L{pt(seg.c.x, seg.c.y)}L{pt(e.x, e.y)}")
            else:
                out.append(f"C{pt(seg.c1.x, seg.c1.y)} {pt(seg.c2.x, seg.c2.y)} {pt(e.x, e.y)}")
        out.append("Z")
    return "".join(out)


def skeleton_lines(skel):
    """Break a skeleton into lines between ends and junctions.

    Yields (pixels, start_is_end, stop_is_end)."""
    pixels = set(zip(*(a.tolist() for a in np.nonzero(skel))))

    def around(p):
        found = []
        for dy, dx in NEIGHBOURS:
            q = (p[0] + dy, p[1] + dx)
            # A diagonal step is redundant if a straight step already connects it.
            if q in pixels and not (dy and dx and (
                    (p[0] + dy, p[1]) in pixels or (p[0], p[1] + dx) in pixels)):
                found.append(q)
        return found

    links = {p: around(p) for p in pixels}
    nodes = {p for p, near in links.items() if len(near) != 2}
    used = set()

    def walk(a, b):
        line = [a, b]
        used.add(frozenset((a, b)))
        while b not in nodes and b != line[0]:
            onward = [q for q in links[b] if q != line[-2]]
            if not onward:
                break
            a, b = b, onward[0]
            used.add(frozenset((a, b)))
            line.append(b)
        return line

    for start in sorted(nodes) + sorted(pixels - nodes):  # second part: closed loops
        if not links[start]:
            yield [start], True, True
        for nxt in links[start]:
            if frozenset((start, nxt)) not in used:
                line = walk(start, nxt)
                yield line, len(links[line[0]]) == 1, len(links[line[-1]]) == 1


def join_gaps(lines, gap):
    """Join free line ends that face each other across less than gap pixels, nearest first.

    lines: [(points, start_is_free, stop_is_free)]. A broken or dashed wall becomes one line."""
    lines = [(np.asarray(p, float), a, b) for p, a, b in lines]
    ends = []  # (line, 0 start / 1 stop, position, direction out of the line or None for a dot)
    for i, (p, *free) in enumerate(lines):
        for side in (0, 1):
            if free[side]:
                q = p if side else p[::-1]
                back = q[-1] - q[max(0, len(q) - 1 - max(4, round(gap)))]
                n = math.hypot(*back)
                ends.append((i, side, q[-1], back / n if n > 2 else None))
    if len(ends) < 2:
        return [p for p, *_ in lines]
    xy = np.array([e[2] for e in ends])
    pairs = cKDTree(xy).query_pairs(gap, output_type="ndarray")
    order = np.argsort(np.hypot(*(xy[pairs[:, 0]] - xy[pairs[:, 1]]).T)) if len(pairs) else []
    partner = {}
    chain = list(range(len(lines)))  # which chain a line is in, so that no chain closes on itself by accident

    def root(i):
        while chain[i] != i:
            i = chain[i]
        return i

    for k in order:
        a, b = ends[pairs[k][0]], ends[pairs[k][1]]
        if a[:2] in partner or b[:2] in partner or root(a[0]) == root(b[0]):
            continue
        step = b[2] - a[2]
        d = math.hypot(*step)
        if d > 1.5 and ((a[3] is not None and a[3] @ step < 0.6 * d) or (b[3] is not None and -b[3] @ step < 0.6 * d)):
            continue
        partner[a[:2]], partner[b[:2]] = b[:2], a[:2]
        chain[root(a[0])] = root(b[0])
    joined, seen = [], set()
    for i in range(len(lines)):
        if i in seen or ((i, 0) in partner and (i, 1) in partner):
            continue  # inside a chain; reached from its end
        at, out = (i, 1 if (i, 0) in partner else 0), []
        while True:  # at: the side by which the line is entered
            seen.add(at[0])
            p = lines[at[0]][0]
            out.append(p[::-1] if at[1] else p)
            leave = (at[0], 1 - at[1])
            if leave not in partner:
                break
            at = partner[leave]
        joined.append(np.concatenate(out))
    return joined


def simplify(points, tol):
    """Ramer-Douglas-Peucker."""
    keep = np.zeros(len(points), bool)
    keep[[0, -1]] = True
    stack = [(0, len(points) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        d = points[b] - points[a]
        rel = points[a + 1:b] - points[a]
        length = math.hypot(*d)
        dist = (np.abs(d[0] * rel[:, 1] - d[1] * rel[:, 0]) / length if length > 1e-9
                else np.hypot(rel[:, 0], rel[:, 1]))
        i = int(dist.argmax())
        if dist[i] > tol:
            keep[a + 1 + i] = True
            stack += [(a, a + 1 + i), (a + 1 + i, b)]
    return points[keep]


def curve_through(p, closed):
    """Smooth Bezier path through points, leaving sharp corners sharp."""
    n = len(p)
    tangent = np.zeros_like(p)
    for i in range(n):
        if not closed and i in (0, n - 1):
            continue
        before = p[i] - (p[i - 1] if i else p[-2])
        after = (p[i + 1] if i < n - 1 else p[1]) - p[i]
        la, lb = math.hypot(*before), math.hypot(*after)
        if la and lb and before @ after / (la * lb) > 0.3:
            t = before / la + after / lb
            tangent[i] = t / math.hypot(*t)
    out = [f"M{pt(*p[0])}"]
    for i in range(n - 1):
        reach = math.hypot(*(p[i + 1] - p[i])) / 3
        c1, c2 = p[i] + tangent[i] * reach, p[i + 1] - tangent[i + 1] * reach
        out.append(f"C{pt(*c1)} {pt(*c2)} {pt(*p[i + 1])}")
    return "".join(out) + ("Z" if closed else "")


def centerline_paths(mask, args, gap):
    """Return ([(path data, stroke width)], mask of parts too thick for a stroke)."""
    depth = ndi.distance_transform_edt(np.pad(mask, 1))[1:-1, 1:-1]
    if not mask.any():
        return [], mask
    typical = 2 * float(np.median(depth[skeletonize(mask)]))
    limit = args.max_stroke or max(3 * typical, 6)
    # Solid blobs (boulders, arrow heads, black fills) stay filled outlines.
    core = depth > limit / 2
    solid = mask & (ndi.distance_transform_edt(~core) <= limit / 2 + 1) if core.any() else core
    sigma = 1.2 * max(1, args.upscale)  # enlarging also enlarges the pixel steps
    lines = []
    for line, end_a, end_b in skeleton_lines(skeletonize(mask & ~solid)):
        width = 2 * float(np.median([depth[p] for p in line]))
        if len(line) >= args.spur * width or end_a == end_b:  # else a whisker sticking out of a longer line
            lines.append((line, end_a, end_b))
    strokes = []
    for p in join_gaps(lines, gap + typical):  # a centre line stops half a width before the ink does
        row, col = p.astype(int).T
        width = max(1.0, 2 * float(np.median(depth[row, col])) - 0.5)
        p = p[:, ::-1] + 0.5
        if len(p) == 1:
            strokes.append((f"M{pt(*p[0])}h0.01", width))
            continue
        closed = len(p) > 3 and (p[0] == p[-1]).all()
        if len(p) > 6:
            if closed:
                p[:-1] = ndi.gaussian_filter1d(p[:-1], sigma, axis=0, mode="wrap")
                p[-1] = p[0]
            else:
                ends = p[[0, -1]].copy()
                p = ndi.gaussian_filter1d(p, sigma, axis=0, mode="nearest")
                p[[0, -1]] = ends
        strokes.append((curve_through(simplify(p, args.tolerance * 2), closed), width))
    return strokes, solid


# ---------- SVG ----------

def stroke_group(strokes, colour):
    return [f'<g fill="none" stroke="{colour}" stroke-linecap="round" stroke-linejoin="round">',
            *(f'<path d="{d}" stroke-width="{num(w * SCALE)}"/>' for d, w in strokes), "</g>"] if strokes else []


def filled(mask, colour, args):
    data = outline_path(mask, args)
    return [f'<path fill="{colour}" fill-rule="evenodd" d="{data}"/>'] if data else []


def group(name, body):
    """An SVG group that Inkscape shows as a layer; nothing for an empty one."""
    return [f'<g id="{name}" inkscape:groupmode="layer" inkscape:label="{name}">', *body, "</g>"] if body else []


def drawing(ink, args, size, prefix=""):
    """The groups of one drawing (the sheet, or an inset of it)."""
    walls, straight, other, insets = sort_marks(ink, args, size)
    wall_groups = []
    for n, mask in enumerate(walls, 1):
        if args.mode == "outline":
            body = filled(mask, args.ink, args)
        else:
            labels, _ = ndi.label(mask, EIGHT)
            long = np.array([False] + [max(s.stop - s.start for s in b) >= args.dot_size * size
                                       for b in ndi.find_objects(labels)])[labels]
            strokes, solid = centerline_paths(long, args, args.gap * size)
            body = stroke_group(strokes, args.ink) + filled((mask & ~long) | solid, args.ink, args)
        wall_groups += group(f"{prefix}walls-{n}", body)
    bars = stroke_group([(f"M{pt(*a)}L{pt(*b)}", w) for a, b, w in straight], args.ink)
    print(f"  {prefix or 'sheet '}: {len(walls)} wall drawing(s), {len(straight)} straight line(s), {len(insets)} inset(s)")
    out = (group(f"{prefix}walls", wall_groups) + group(f"{prefix}straight", bars)
           + group(f"{prefix}other", filled(other, args.ink, args)))
    for n, part in enumerate(insets, 1):
        out += group(f"{prefix}inset-{n}", drawing(part, args, size, f"{prefix}inset-{n}-"))
    return out


def convert(args):
    global SCALE
    SCALE = 1 / args.upscale
    rgb = load_rgb(args.input, args.upscale, args.rotate)
    h, w = rgb.shape[:2]
    print(f"{args.input}: tracing at {w} x {h} px")
    if args.flatten:
        rgb = flatten_background(rgb)
    ink, colours = build_masks(rgb, args)
    if ink.mean() > 0.5:
        print("  warning: over half the image is ink; try --invert or another --threshold")
    parts = []
    for i, (colour, mask) in enumerate(colours, 1):
        parts += group(f"colour-{i}", filled(mask, colour, args))
    parts += drawing(ink, args, max(h, w))
    if not parts:
        sys.exit("Nothing was traced. Try another --threshold or a smaller --despeckle.")
    width, height = num(w * SCALE), num(h * SCALE)
    about = {"tool": "cavemap2svg", "source": args.input.name, "units": "source image pixels, y down",
             "rotated_clockwise_deg": args.rotate, "mode": args.mode, "metres_per_unit": None}
    svg = "\n".join([
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" '
        f'width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        f"<metadata>{escape(json.dumps(about, ensure_ascii=False))}</metadata>",
        *([] if args.transparent else ['<rect width="100%" height="100%" fill="white"/>']),
        '<g id="map">', *parts, "</g>", "</svg>", ""])
    out = args.output or args.input.with_suffix(".svg")
    out.write_text(svg, encoding="utf-8")
    print(f"  wrote {out} ({len(svg) / 1024:.0f} KB)")


def main(argv=None):
    p = argparse.ArgumentParser(description="Turn an image of a cave map into a layered SVG.")
    p.add_argument("input", type=Path)
    p.add_argument("-o", "--output", type=Path, help="default: same name with .svg")
    p.add_argument("--mode", choices=["outline", "centerline"], default="centerline",
                   help="centerline = a wall is one stroke; outline = filled shapes, closest to the original")
    p.add_argument("--threshold", type=float, help="0-255, darker than this is ink (default: automatic)")
    p.add_argument("--faint", type=float, nargs="?", const=20, default=0, metavar="CONTRAST",
                   help="keep thin grey lines; lower = more sensitive (20 if no number given)")
    p.add_argument("--trim-border", action="store_true", help="remove black scanner edges")
    p.add_argument("--rotate", type=int, choices=[0, 90, 180, 270], default=0, help="turn clockwise first")
    p.add_argument("--flatten", action="store_true", help="even out shadows and yellowed paper")
    p.add_argument("--invert", action="store_true", help="light lines on a dark background")
    p.add_argument("--colors", type=int, default=0, help="number of colours besides ink, e.g. 1 for blue water")
    p.add_argument("--chroma", type=float, default=40, help="how vivid a pixel must be to count as coloured")
    p.add_argument("--despeckle", type=int, default=8, help="drop specks below this many pixels")
    p.add_argument("--upscale", type=float, default=1, help="enlarge first; 2-3 helps small images")
    p.add_argument("--smooth", type=float, default=1.0, help="outline corners: 0 = angular, 1.33 = all round")
    p.add_argument("--tolerance", type=float, default=0.4, help="higher = fewer points, looser fit")
    p.add_argument("--wall-size", type=float, default=0.15,
                   help="a connected drawing at least this share of the sheet's longer side is walls")
    p.add_argument("--gap", type=float, default=0.006,
                   help="marks closer than this share of the longer side belong together; line ends are joined across it")
    p.add_argument("--max-stroke", type=float, help="centerline: thicker parts stay filled shapes")
    p.add_argument("--dot-size", type=float, default=0.008,
                   help="centerline: marks in a wall drawing smaller than this share stay filled shapes")
    p.add_argument("--spur", type=float, default=2, help="centerline: drop whiskers shorter than this x line width")
    p.add_argument("--ink", default="#000000", help="colour of the ink layers")
    p.add_argument("--transparent", action="store_true", help="no white background")
    args = p.parse_args(argv)
    if not args.input.is_file():
        p.error(f"no such file: {args.input}")
    if args.upscale <= 0 or args.colors < 0:
        p.error("--upscale must be above 0 and --colors cannot be negative")
    convert(args)


if __name__ == "__main__":
    main()
