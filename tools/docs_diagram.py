#!/usr/bin/env python3
"""Draw the guide's diagrams in one look (pure standard library).

A diagram is a text file docs/guide/diagrams/<name>.toml: boxes, arrows and, behind them, bands. It is drawn as an SVG
that the page holds itself, so that its colours follow the page's light or dark theme (docs/guide/guide.css) and a box
with a link can be clicked. The look (box colours by kind, the tag on a box, arrows with a label) is that of the
per-term tool's drawing.

    python tools/docs_diagram.py docs/guide/diagrams/pipeline.toml [out.svg]     draw one, for a look on its own

    title  = "what the drawing says, for its description"
    size   = [960, 330]
    [[band]]   at = [x, y, w, h], kind, title, sub
    [[box]]    id, at = [x, y, w, h], kind, title, text (lines), tag, link, tip
    [[arrow]]  from, to, kind, text, text_at = [x, y], via = [[x, y], ...], sides = ["right", "left"], both = true

Kinds of a box: run, probe, file, tool, check, plain, you, planned. Kinds of an arrow: flow, file, loop, check, planned.
A text that does not fit its box, a box over another and an unknown name are errors, not a bad drawing.
"""
import html
import sys
import tomllib
from pathlib import Path

BOX_KINDS = ("run", "probe", "file", "tool", "check", "plain", "you", "planned")
ARROW_KINDS = ("flow", "file", "loop", "check", "planned")
TITLE_PX, TEXT_PX, LABEL_PX, TAG_PX = 14, 12, 11.5, 10
OUT = {"left": (-1, 0), "right": (1, 0), "top": (0, -1), "bottom": (0, 1)}


class DiagramError(ValueError):
    pass


def text_width(text, px, bold=False):
    """An upper estimate of a line's width in a system sans font."""
    narrow = sum(c in "iljtf.,:;|!'()[] " for c in text)
    wide = sum(c in "mwMW@%→" for c in text)
    return px * ((len(text) - narrow - wide) * 0.58 + narrow * 0.32 + wide * 0.9) * (1.06 if bold else 1.0)


def lines_of(text):
    return [line for line in text.split("\n") if line.strip()] if text else []


def check(spec):
    boxes = {}
    for b in spec.get("box", []):
        if b["id"] in boxes:
            raise DiagramError(f"box {b['id']}: given twice")
        if b.get("kind", "plain") not in BOX_KINDS:
            raise DiagramError(f"box {b['id']}: unknown kind {b['kind']}")
        x, y, w, h = b["at"]
        if x < 0 or y < 0 or x + w > spec["size"][0] or y + h > spec["size"][1]:
            raise DiagramError(f"box {b['id']}: outside the drawing")
        lines = [(b["title"], TITLE_PX, True)] + [(t, TEXT_PX, False) for t in lines_of(b.get("text"))]
        for text, px, bold in lines:
            if text_width(text, px, bold) > w - 12:
                raise DiagramError(f"box {b['id']}: \"{text}\" is wider than the box")
        if 20 + (len(lines) - 1) * 16 > h - 8:
            raise DiagramError(f"box {b['id']}: too many lines for its height")
        for other in boxes.values():
            ox, oy, ow, oh = other["at"]
            if x < ox + ow and ox < x + w and y < oy + oh and oy < y + h:
                raise DiagramError(f"box {b['id']} lies over box {other['id']}")
        boxes[b["id"]] = b
    for a in spec.get("arrow", []):
        for end in (a["from"], a["to"]):
            if end not in boxes:
                raise DiagramError(f"an arrow names an unknown box: {end}")
        if a.get("kind", "flow") not in ARROW_KINDS:
            raise DiagramError(f"arrow {a['from']} -> {a['to']}: unknown kind {a['kind']}")
    return boxes


def side_point(at, side):
    x, y, w, h = at
    return {"left": (x, y + h / 2), "right": (x + w, y + h / 2), "top": (x + w / 2, y), "bottom": (x + w / 2, y + h)}[side]


def facing_sides(a, b):
    """The sides two boxes turn to each other: across the wider gap between them."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    gap_x, gap_y = max(bx - ax - aw, ax - bx - bw), max(by - ay - ah, ay - by - bh)
    if gap_x >= gap_y:
        return ("right", "left") if bx > ax else ("left", "right")
    return ("bottom", "top") if by > ay else ("top", "bottom")


def shared_middle(a, b, sides):
    """Boxes that lie partly beside each other are joined by a straight line at the middle of what they share."""
    axis = 1 if sides[0] in ("left", "right") else 0
    low, high = max(a[axis], b[axis]), min(a[axis] + a[axis + 2], b[axis] + b[axis + 2])
    if high - low < 16:
        return None
    ends = [list(side_point(a, sides[0])), list(side_point(b, sides[1]))]
    for p in ends:
        p[axis] = (low + high) / 2
    return [tuple(p) for p in ends]


def opposite(at, side, point):
    """The point of a box's side straight across from a point; the side's middle if the point is not beside it."""
    x, y = side_point(at, side)
    if side in ("left", "right"):
        return (x, point[1]) if at[1] < point[1] < at[1] + at[3] else (x, y)
    return (point[0], y) if at[0] < point[0] < at[0] + at[2] else (x, y)


def route(arrow, a, b):
    sides = arrow.get("sides") or facing_sides(a, b)
    if "via" in arrow:
        via = [tuple(p) for p in arrow["via"]]
        return [opposite(a, sides[0], via[0]), *via, opposite(b, sides[1], via[-1])]
    facing = OUT[sides[0]] == tuple(-v for v in OUT[sides[1]])
    straight = shared_middle(a, b, sides) if facing else None
    if straight:
        return straight
    p, q = side_point(a, sides[0]), side_point(b, sides[1])
    if not facing:
        corner = (q[0], p[1]) if sides[0] in ("left", "right") else (p[0], q[1])
        return [p, corner, q]
    if sides[0] in ("left", "right"):
        mid = (p[0] + q[0]) / 2
        return [p, (mid, p[1]), (mid, q[1]), q]
    mid = (p[1] + q[1]) / 2
    return [p, (p[0], mid), (q[0], mid), q]


def path_data(points, radius=9):
    """The line through the points, its corners rounded."""
    out = [f"M{points[0][0]:g},{points[0][1]:g}"]
    for before, at, after in zip(points, points[1:], points[2:]):
        ends = []
        for other in (before, after):
            dx, dy = other[0] - at[0], other[1] - at[1]
            length = max((dx * dx + dy * dy) ** 0.5, 1e-6)
            k = min(radius, length / 2) / length
            ends.append((at[0] + dx * k, at[1] + dy * k))
        out.append(f"L{ends[0][0]:g},{ends[0][1]:g} Q{at[0]:g},{at[1]:g} {ends[1][0]:g},{ends[1][1]:g}")
    out.append(f"L{points[-1][0]:g},{points[-1][1]:g}")
    return " ".join(out)


def longest_middle(points):
    a, b = max(zip(points, points[1:]), key=lambda s: abs(s[0][0] - s[1][0]) + abs(s[0][1] - s[1][1]))
    return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2


def draw_label(text, at):
    lines = lines_of(text)
    width = max(text_width(t, LABEL_PX) for t in lines) + 8
    height = 15 * len(lines) + 2
    x, y = at
    out = [f'<rect class="d-label-back" x="{x - width / 2:g}" y="{y - height / 2:g}" width="{width:g}" height="{height}" rx="4"/>']
    for k, t in enumerate(lines):
        out.append(f'<text class="d-label" x="{x:g}" y="{y - height / 2 + 13 + 15 * k:g}">{html.escape(t)}</text>')
    return out


def draw_box(b):
    x, y, w, h = b["at"]
    kind, lines = b.get("kind", "plain"), lines_of(b.get("text"))
    first = y + h / 2 + 5 - 8 * len(lines)
    out = [f'<rect class="d-box" x="{x}" y="{y}" width="{w}" height="{h}" rx="13"/>',
           f'<text class="d-title" x="{x + w / 2:g}" y="{first:g}">{html.escape(b["title"])}</text>']
    for k, t in enumerate(lines):
        out.append(f'<text class="d-text" x="{x + w / 2:g}" y="{first + 17 + 16 * k:g}">{html.escape(t)}</text>')
    if b.get("tag"):
        tw = text_width(b["tag"], TAG_PX, True) + 10
        out.append(f'<rect class="d-tag" x="{x + w - tw - 9:g}" y="{y - 8}" width="{tw:g}" height="16" rx="4"/>')
        out.append(f'<text class="d-tag-text" x="{x + w - 9 - tw / 2:g}" y="{y + 3.5:g}">{html.escape(b["tag"])}</text>')
    if b.get("tip"):
        out.insert(0, f'<title>{html.escape(b["tip"])}</title>')
    if b.get("link"):
        return [f'<a class="d-node d-{kind}" href="{html.escape(b["link"])}">', *out, "</a>"]
    return [f'<g class="d-{kind}">', *out, "</g>"]


def draw(spec, name):
    boxes = check(spec)
    w, h = spec["size"]
    out = [f'<svg class="d" viewBox="0 0 {w} {h}" role="group" aria-label="{html.escape(spec["title"])}" '
           f'style="min-width:{min(w, spec.get("min_width", 720))}px" xmlns="http://www.w3.org/2000/svg">', "<defs>"]
    for kind in ARROW_KINDS:
        out.append(f'<marker id="{name}-{kind}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7.5" markerHeight="7.5" '
                   f'orient="auto-start-reverse"><path class="d-head d-head-{kind}" d="M0,0 L10,5 L0,10 z"/></marker>')
    out.append("</defs>")
    for b in spec.get("band", []):
        x, y, bw, bh = b["at"]
        out.append(f'<g class="d-{b.get("kind", "plain")}"><rect class="d-band" x="{x}" y="{y}" width="{bw}" height="{bh}" rx="10"/>'
                   f'<text class="d-band-title" x="{x + bw / 2:g}" y="{y + 20}">{html.escape(b["title"])}</text>'
                   + (f'<text class="d-band-sub" x="{x + bw / 2:g}" y="{y + 37}">{html.escape(b["sub"])}</text>' if b.get("sub") else "")
                   + "</g>")
    labels = []
    for a in spec.get("arrow", []):
        points, kind = route(a, boxes[a["from"]]["at"], boxes[a["to"]]["at"]), a.get("kind", "flow")
        start = f' marker-start="url(#{name}-{kind})"' if a.get("both") else ""
        out.append(f'<path class="d-line d-line-{kind}" d="{path_data(points)}" marker-end="url(#{name}-{kind})"{start}/>')
        if a.get("text"):
            labels += draw_label(a["text"], a.get("text_at") or longest_middle(points))
    for b in boxes.values():
        out += draw_box(b)
    return "\n".join(out + labels + ["</svg>"])


def draw_file(path):
    path = Path(path)
    try:
        return draw(tomllib.loads(path.read_text(encoding="utf-8")), path.stem)
    except (DiagramError, tomllib.TOMLDecodeError, KeyError) as e:
        raise DiagramError(f"{path.name}: {e}") from e


def main():
    if len(sys.argv) not in (2, 3):
        raise SystemExit(__doc__)
    svg = draw_file(sys.argv[1])
    if len(sys.argv) == 2:
        print(svg)
        return
    css = (Path(__file__).resolve().parent.parent / "docs" / "guide" / "guide.css").read_text(encoding="utf-8")
    Path(sys.argv[2]).write_text(svg.replace("<defs>", f"<style>{html.escape(css, quote=False)}</style><defs>", 1), encoding="utf-8")


if __name__ == "__main__":
    main()
