#!/usr/bin/env python3
"""Build the guide's pages (pure standard library): static files, opened by a double click.

A chapter's text is docs/guide/body/<name>.html, only what stands inside <main>. This puts the frame round it (the bar,
the same menu on every page, one chapter back and one on), draws the diagrams it names (a line <!-- diagram: name -->,
docs/guide/diagrams/<name>.toml, tools/docs_diagram.py) and writes docs/guide/<name>.html. The Markdown pages listed in
MD_PAGES become docs/guide/pages/<name>.html in the same frame; the .md files stay the source.

    python tools/build_guide.py            write the pages
    python tools/build_guide.py --check    exit 1 if a page is stale or a link inside the guide leads nowhere
"""
import html
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import docs_diagram  # noqa: E402
import docs_markdown  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
GUIDE = DOCS / "guide"

# the parts of the guide, their chapters in reading order: (file, title)
PARTS = [
    ("Using dMapper", [("first-steps", "First steps"), ("window", "The window"), ("result", "Looking at a result"),
                       ("bad-place", "A bad place"), ("recording", "Recording well"), ("limits", "Known limits")]),
    ("Understanding dMapper", [("terms", "Basic terms"), ("how-it-works", "How it works"), ("settings", "All settings"),
                               ("tuning", "Tuning")]),
    ("For developers", [("tools", "Measuring tools"), ("code", "How the code is built"), ("documents", "All documents")]),
]
# where a link to a chapter that is not written yet leads in the meantime: the guide as it was
UNTIL_WRITTEN = {"first-steps": "practice", "window": "window", "recording": "recording", "limits": "limits",
                 "terms": "fundamentals", "settings": "params", "tuning": "tuning", "tools": "instruments", "code": "internals",
                 "documents": "documents"}
# a Markdown page and the chapter it belongs to
MD_PAGES = {"PIPELINE.md": "how-it-works"}

FRAME = """<!doctype html>
<html lang="en" data-up="{up}">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title} · dMapper guide</title>
<!-- made by tools/build_guide.py from {source}: edit that file, not this one -->
<script>
(function () {{
  var t = null;
  try {{ t = localStorage.getItem("mapper-docs-theme"); }} catch (e) {{}}
  document.documentElement.setAttribute("data-theme", t || (matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light"));
}})();
</script>
<link rel="stylesheet" href="{up}guide.css">
</head>
<body>
<header class="bar">
<button class="menu-btn" id="menu" type="button">Menu</button>
<a class="brand" href="{up}index.html">dMapper guide</a>
<div class="search"><input id="q" type="search" placeholder="Search the guide" aria-label="Search the guide" autocomplete="off"><div class="hits" id="hits" hidden></div></div>
<button id="theme" type="button">Light / dark</button>
</header>
<div class="layout">
<nav class="menu" aria-label="Chapters">
{menu}
</nav>
<main>
{crumbs}{body}
{pager}</main>
</div>
<script src="{up}guide.js"></script>
</body>
</html>
"""


def read(path):
    return path.read_text(encoding="utf-8")


def chapters():
    return [(part, name, title) for part, items in PARTS for name, title in items]


def written(name):
    return (GUIDE / "body" / f"{name}.html").exists()


def sections(body):
    """The h2 headings of a page with their anchors, for the menu."""
    out = []
    for ident, inner in re.findall(r'<h2\b[^>]*\bid="([^"]+)"[^>]*>(.*?)</h2>', body, flags=re.S):
        inner = re.sub(r"<a class=\"to-diagram\".*?</a>", "", inner, flags=re.S)
        out.append((ident, re.sub(r"<[^>]+>", "", inner).strip()))
    return out


def menu(here, up, body, own_page):
    """own_page: the page is the chapter itself, so its sections stand under it."""
    out = []
    number = 0
    for part, items in PARTS:
        out.append(f'<div class="part">{part}</div>')
        for name, title in items:
            number += 1
            label = f'<span class="nr">{number}</span><span>{html.escape(title)}</span>'
            if not written(name):
                out.append(f'<div class="later" title="Not in the sample yet">{label}</div>')
                continue
            mark = ' class="here"' if name == here else ""
            out.append(f'<a{mark} href="{up}{name}.html">{label}</a>')
            if name == here and own_page and sections(body):
                out.append('<div class="sections">' + "".join(
                    f'<a href="#{ident}">{text}</a>' for ident, text in sections(body)) + "</div>")
    return "\n".join(out)


def pager(here):
    names = [("index", "Start")] + [(n, t) for _p, n, t in chapters() if written(n)]
    at = [n for n, _t in names].index(here)
    out = ['<div class="pager">']
    if at > 0:
        out.append(f'<a href="{names[at - 1][0]}.html"><small>Back</small>{html.escape(names[at - 1][1])}</a>')
    if at + 1 < len(names):
        out.append(f'<a class="next" href="{names[at + 1][0]}.html"><small>Next</small>{html.escape(names[at + 1][1])}</a>')
    return "\n".join(out + ["</div>", ""])


def with_diagrams(body):
    def one(m):
        name = m.group(1)
        return f'<div class="diagram" id="diagram-{name}">\n{docs_diagram.draw_file(GUIDE / "diagrams" / f"{name}.toml")}\n</div>'
    return re.sub(r"<!-- diagram: ([\w-]+) -->", one, body)


def with_old_places(page, up):
    """Links to chapters still to be written, led to the old guide; one it has nothing for is left as plain words."""
    def one(m):
        name, anchor = m.group(2), m.group(3)
        if written(name) or name not in {n for _p, n, _t in chapters()}:
            return m.group(0)
        if name not in UNTIL_WRITTEN:
            return f'{m.group(1)}title="This chapter is not written yet"'
        return f'{m.group(1)}href="{up}../index.html#{anchor or UNTIL_WRITTEN[name]}"'
    return re.sub(r'(<a\b[^>]*?)href="([\w-]+)\.html(?:#([\w-]+))?"', one, page)


def crumbs_of(name, up, page_title=None):
    if name == "index":
        return ""
    number, (part, _n, title) = next((k, c) for k, c in enumerate(chapters(), 1) if c[1] == name)
    if page_title is None:
        return f'<p class="crumbs">{part} · Chapter {number}</p>\n'
    link = f'<a href="{up}{name}.html">{html.escape(title)}</a>'
    return f'<p class="crumbs">{part} · Chapter {number}, {link} · {html.escape(page_title)}</p>\n'


def chapter_page(name):
    source = GUIDE / "body" / f"{name}.html"
    body = with_old_places(with_diagrams(read(source).strip()), "")
    title = "Start" if name == "index" else next(t for _p, n, t in chapters() if n == name)
    return FRAME.format(up="", title=html.escape(title), source=source.relative_to(ROOT).as_posix(),
                        menu=menu(name, "", body, True), crumbs=crumbs_of(name, ""), body=body, pager=pager(name))


def markdown_page(rel, chapter):
    title, body = docs_markdown.convert(read(DOCS / rel), lambda href: page_link(rel, href))
    body = with_diagrams(body)
    back = (f'<div class="pager"><a href="../{chapter}.html"><small>Back to the chapter</small>'
            f'{html.escape(next(t for _p, n, t in chapters() if n == chapter))}</a></div>\n')
    return FRAME.format(up="../", title=html.escape(title), source=f"docs/{rel}", menu=menu(chapter, "../", body, False),
                        crumbs=crumbs_of(chapter, "../", title), body=body, pager=back)


def page_link(rel, href):
    """A link of a Markdown page, as seen from docs/guide/pages/: to another page of the guide, or to the file itself."""
    if re.match(r"[a-z]+:", href) or href.startswith("#"):
        return href
    path, _, anchor = href.partition("#")
    anchor = "#" + anchor if anchor else ""
    if path in MD_PAGES:
        return Path(path).with_suffix(".html").as_posix() + anchor
    return "../../" + (Path(rel).parent / path).as_posix() + anchor


def build():
    pages = {}
    for name in ["index"] + [n for _p, n, _t in chapters()]:
        if written(name):
            pages[GUIDE / f"{name}.html"] = chapter_page(name)
    for rel, chapter in MD_PAGES.items():
        pages[GUIDE / "pages" / Path(rel).with_suffix(".html")] = markdown_page(rel, chapter)
    return pages


def broken_links(pages):
    """Links to a file or an anchor that is not there."""
    out = []
    for page, text in pages.items():
        for href in re.findall(r'<a\b[^>]*\bhref="([^"]+)"', text):
            if re.match(r"[a-z]+:", href):
                continue
            path, _, anchor = html.unescape(href).partition("#")
            target = (page.parent / path).resolve() if path else page
            content = pages.get(target) or (read(target) if target.is_file() else None)
            if content is None:
                out.append(f"{page.name}: no such file: {href}")
            elif anchor and target.suffix == ".html" and f'id="{anchor}"' not in content:
                out.append(f"{page.name}: no such place: {href}")
    return out


def main():
    pages = build()
    faults = broken_links(pages)
    if "--check" in sys.argv[1:]:
        faults += [f"stale: {p.relative_to(ROOT).as_posix()} (run python tools/build_guide.py)" for p, text in pages.items()
                   if not p.exists() or read(p) != text]
    else:
        for path, text in pages.items():
            path.parent.mkdir(exist_ok=True)
            path.write_text(text, encoding="utf-8", newline="\n")
        print(f"{len(pages)} pages written")
    for f in faults:
        print("FAULT:", f)
    sys.exit(1 if faults else 0)


if __name__ == "__main__":
    main()
