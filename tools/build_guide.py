#!/usr/bin/env python3
"""Build the guide (pure standard library): static pages, opened by a double click on docs/index.html.

    python tools/build_guide.py            write the pages and the search index
    python tools/build_guide.py --check    exit 1 if a file is stale, a link leads nowhere, a page has no chapter

What is edited, and what is made of it:
    docs/guide/body/<chapter>.html      a chapter's text (what stands inside <main>)      -> docs/guide/<chapter>.html
    docs/guide/body/pages/<name>.html   a page of its own                                 -> docs/guide/pages/<name>.html
    docs/**/*.md, tools/README.md, CLAUDE.md   Markdown pages, read by the agents as they are -> docs/guide/pages/<name>.html
    docs/guide/diagrams/<name>.toml     a diagram (tools/docs_diagram.py), at a line <!-- diagram: name -->
    docs/README.md                      the map: which page belongs to which chapter, its title and what it is for
Every page gets the same frame: the bar with the search, the menu of all chapters, one chapter back and one on. A chapter
ends with the list of its pages. docs/index.html and the pages of the guide before 2026-12-24 lead old links on.
"""
import html
import json
import posixpath
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import docs_diagram  # noqa: E402
import docs_markdown  # noqa: E402
import docs_search  # noqa: E402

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
CHAPTERS = [(part, name, title) for part, items in PARTS for name, title in items]
TITLE_OF = {name: title for _part, name, title in CHAPTERS}
PART_OF = {name: part for part, name, _title in CHAPTERS}
# places of the old guide that no longer have a heading of their own, and where they went
OLD_PLACES = {"contents": "documents", "documents": "documents", "docs-search": "documents", "search": "documents", "practice": "recording"}
# the same for a page of the old guide whose text went elsewhere: page -> its place -> the guide's
OLD_PAGE_PLACES = {"result-overview": {"places-spots": "bad-place.html#mark", "places-sections": "bad-place.html#mark",
                                       "places-undo": "bad-place.html#manage", "places-export": "bad-place.html#manage"}}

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

# a page that only leads on: old links keep working
LEAD_ON = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>dMapper guide</title>
<!-- made by tools/build_guide.py: leads old links to the guide's pages -->
<script>
var places = {places};
var place = location.hash.slice(1), page = places[place];
location.replace(page ? "guide/" + page + (page.indexOf("#") < 0 && {keep} ? "#" + place : "") : "{target}" + ({keep_other} ? location.hash : ""));
</script>
<noscript><meta http-equiv="refresh" content="0; url={target}"></noscript>
</head>
<body><p><a href="{target}">The dMapper guide</a></p></body>
</html>
"""


def read(path):
    data = path.read_bytes()
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError:  # an agent's note written in the system's code page
        text = data.decode("cp1252", errors="replace")
    return text.replace("\r\n", "\n")


# ---------- the map (docs/README.md) ----------
RENAMED = {"PERFORMANCE.md": "performance-fixes.html"}  # Windows takes PERFORMANCE.html and performance.html for one file


def page_name(source):
    """A page's file in docs/guide/pages/, from its source as docs/README.md names it."""
    if source.startswith("guide/pages/"):
        return posixpath.basename(source)
    return RENAMED.get(source) or posixpath.splitext(source.replace("../", ""))[0].replace("/", "-") + ".html"


def read_map():
    """docs/README.md: every page as (chapter, group inside the chapter or "", source, title, what it is for)."""
    chapter_of = {title: name for name, title in TITLE_OF.items()}
    out, chapter, group = [], None, ""
    for line in read(DOCS / "README.md").splitlines():
        if m := re.match(r"## (.+)", line):
            chapter, group = chapter_of.get(m.group(1).strip()), ""
        elif m := re.match(r"### (.+)", line):
            group = m.group(1).strip()
        elif chapter and (m := re.match(r"- \[([^\]]+)\]\(([^)]+)\):?\s*(.*)$", line)):
            out.append((chapter, group, m.group(2), m.group(1), m.group(3).strip()))
    return out


def pages_without_chapter(listed):
    """Every page there is, less those the map names: what nobody could find from the guide."""
    sources = {p.relative_to(DOCS).as_posix() for p in DOCS.rglob("*.md")} - {"README.md"}
    sources |= {f"guide/pages/{p.name}" for p in (GUIDE / "body" / "pages").glob("*.html")}
    return sorted(sources - {source for _c, _g, source, _t, _d in listed})


# ---------- parts of a page ----------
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
            mark = ' class="here"' if name == here else ""
            out.append(f'<a{mark} href="{up}{name}.html"><span class="nr">{number}</span><span>{html.escape(title)}</span></a>')
            if name == here and own_page and sections(body):
                out.append('<div class="sections">' + "".join(
                    f'<a href="#{ident}">{text}</a>' for ident, text in sections(body)) + "</div>")
    return "\n".join(out)


def pager(here):
    names = [("index", "Start")] + [(n, t) for _p, n, t in CHAPTERS]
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


def crumbs_of(name, up, page_title=None):
    if name == "index":
        return ""
    number = list(TITLE_OF).index(name) + 1
    if page_title is None:
        return f'<p class="crumbs">{PART_OF[name]} · Chapter {number}</p>\n'
    link = f'<a href="{up}{name}.html">{html.escape(TITLE_OF[name])}</a>'
    return f'<p class="crumbs">{PART_OF[name]} · Chapter {number}, {link} · {html.escape(page_title)}</p>\n'


def heading(text, level):
    ident = "pages-" + re.sub(r"\W+", "-", text.lower())
    return f'<h{level} id="{ident}">{html.escape(text)}</h{level}>'


def pages_list(items, level=3):
    """The pages of a chapter, group by group under headings of the level, each with what it is for."""
    out, group = [], None
    for _chapter, g, source, title, what in items:
        if g != group:
            out += (["</ul>"] if group is not None else []) + ([heading(g, level)] if g else []) + ['<ul class="pages">']
            group = g
        words = docs_markdown.inline(what, lambda href: guide_link("README.md", href, "") or href)
        out.append(f'<li><a href="pages/{page_name(source)}">{html.escape(title)}</a><span>{words}</span></li>')
    return "\n".join(out + ["</ul>"])


# ---------- links ----------
def guide_link(source, href, up):
    """A link of a Markdown page as the guide has it (up: from the page to docs/guide/): to a chapter, to a page, or to the
    file itself."""
    if re.match(r"[a-z]+:", href) or href.startswith("#"):
        return href
    path, _, anchor = href.partition("#")
    target = posixpath.normpath(posixpath.join(posixpath.dirname(source), path))
    tail = "#" + anchor if anchor else ""
    if target == "index.html":
        page = PLACES.get(anchor, "index.html")  # an unknown place stays in the link: --check names it
        return up + (page if "#" in page else page + tail)
    if target == "README.md":
        return up + "documents.html" + tail
    if target in SOURCES:
        return f"{up}pages/{page_name(target)}{tail}"
    return f"{up}../{target}{tail}"


def places_of_the_guide():
    """Every anchor of the chapters and their file, for links to the guide when it was one page."""
    out = {old: f"{chapter}.html#top" for old, chapter in OLD_PLACES.items()}
    for name in TITLE_OF:
        for ident in re.findall(r'\bid="([^"]+)"', read(GUIDE / "body" / f"{name}.html")):
            out.setdefault(ident, f"{name}.html")
    for page in ("fixes",):  # a chapter of the old guide that is a page now
        for ident in re.findall(r'\bid="([^"]+)"', read(GUIDE / "body" / "pages" / f"{page}.html")):
            out.setdefault(ident, f"pages/{page}.html")
    return out


LISTED = read_map()
SOURCES = {source for _c, _g, source, _t, _d in LISTED}
PLACES = places_of_the_guide()


# ---------- pages ----------
def chapter_page(name):
    source = GUIDE / "body" / f"{name}.html"
    body = with_diagrams(read(source).strip())
    own = [item for item in LISTED if item[0] == name]
    if own:
        head = "" if name == "documents" else '<h2 id="more">More on this</h2>\n'
        body += f"\n{head}{pages_list(own, 2 if name == "documents" else 3)}"
    if name == "documents":
        for other in (n for n in TITLE_OF if n != name and any(item[0] == n for item in LISTED)):
            body += (f'\n<h2 id="of-{other}">Pages of "{html.escape(TITLE_OF[other])}"</h2>\n'
                     + pages_list([item for item in LISTED if item[0] == other]))
    title = "Start" if name == "index" else TITLE_OF[name]
    return title, body, FRAME.format(up="", title=html.escape(title), source=source.relative_to(ROOT).as_posix(),
                                     menu=menu(name, "", body, True), crumbs=crumbs_of(name, ""), body=body, pager=pager(name))


def own_page(chapter, source, title):
    if source.endswith(".md"):
        file = DOCS / source
        _title, body = docs_markdown.convert(read(file), lambda href: guide_link(source, href, "../"))
    else:
        file = GUIDE / "body" / "pages" / page_name(source)
        body = read(file).strip()
    body = with_diagrams(body)
    back = (f'<div class="pager"><a href="../{chapter}.html"><small>Back to the chapter</small>'
            f'{html.escape(TITLE_OF[chapter])}</a></div>\n')
    return body, FRAME.format(up="../", title=html.escape(title), source=file.resolve().relative_to(ROOT).as_posix(),
                              menu=menu(chapter, "../", body, False), crumbs=crumbs_of(chapter, "../", title), body=body, pager=back)


def leading_on():
    """docs/index.html, and the pages that were docs/<name>.html."""
    places = json.dumps(PLACES, separators=(",", ":"), sort_keys=True)
    out = {DOCS / "index.html": LEAD_ON.format(places=places, keep="true", keep_other="false", target="guide/index.html")}
    for page in sorted((GUIDE / "body" / "pages").glob("*.html")):
        if page.stem in MOVED:
            places = json.dumps(OLD_PAGE_PLACES.get(page.stem, {}), separators=(",", ":"), sort_keys=True)
            out[DOCS / page.name] = LEAD_ON.format(places=places, keep="false", keep_other="true", target=f"guide/pages/{page.name}")
    return out


MOVED = ("back-end-corrections", "degeneracy-information", "honesty-readings", "loop-closure-research", "ml-research-roadmap",
         "performance", "provenance", "result-overview", "window-chaining", "window-terms")


def build():
    """Every file the guide is made of, and its text."""
    files, index = {}, []
    for name in ["index", *TITLE_OF]:
        title, body, files[GUIDE / f"{name}.html"] = chapter_page(name)
        index += docs_search.entries(f"{name}.html", title, PART_OF.get(name, "Using dMapper"), body)
    for chapter, _group, source, title, _what in LISTED:
        body, files[GUIDE / "pages" / page_name(source)] = own_page(chapter, source, title)
        index += docs_search.entries(f"pages/{page_name(source)}", title, PART_OF[chapter], body)
    files[GUIDE / "search-index.js"] = docs_search.script(index)
    return files | leading_on()


# ---------- checks ----------
def broken_links(files):
    """Links to a file or an anchor that is not there, pictures and scripts included."""
    out, ids = [], {}
    for page, text in files.items():
        if page.suffix != ".html":
            continue
        for href in set(re.findall(r'<(?:a|img|script|link)\b[^>]*\b(?:href|src)="([^"]+)"', text)):
            if re.match(r"[a-z]+:", href):
                continue
            path, _, anchor = html.unescape(href).partition("#")
            target = (page.parent / path).resolve() if path else page
            if target not in files and not target.exists():
                out.append(f"{page.name}: no such file: {href}")
            elif anchor and anchor != "top" and target in files:
                if target not in ids:
                    ids[target] = set(re.findall(r'\bid="([^"]+)"', files[target]))
                if html.unescape(anchor) not in {html.unescape(i) for i in ids[target]}:
                    out.append(f"{page.name}: no such place: {href}")
    return sorted(out)


def missing_pictures(style, folder=GUIDE):
    """The files a style sheet of the folder names that are not there."""
    named = set(re.findall(r"""url\(\s*["']?([^"')]+)""", style))
    return sorted(f"guide.css: no such file: {u}" for u in named if not re.match(r"[a-z]+:|#", u) and not (folder / u).exists())


def one_name_twice(sources):
    """Pages that would be written to one file, upper and lower case taken as the same (as Windows does), and pages the
    map names twice."""
    seen, out = {}, []
    for source in sources:
        name = page_name(source).lower()
        if name in seen:
            out.append(f"named twice in docs/README.md: {source}" if seen[name] == source else f"one file for two pages: {seen[name]} and {source}")
        seen.setdefault(name, source)
    return out


def unknown_chapters(names):
    """Texts of chapters (by file name) that no part of the guide has."""
    return [f"no such chapter in PARTS: docs/guide/body/{n}.html" for n in sorted(names) if n != "index" and n not in TITLE_OF]


def stale(files):
    """Made files that are not as they would be made now."""
    return [f"stale: {p.relative_to(ROOT).as_posix()} (run python tools/build_guide.py)" for p, text in files.items()
            if not p.exists() or read(p) != text]


def left_over(files):
    """Pages in docs/ and docs/guide/ that nothing makes: left from before, or put in the wrong place."""
    made = {p.resolve() for p in files}
    there = [*DOCS.glob("*.html"), *GUIDE.glob("*.html"), *(GUIDE / "pages").glob("*.html")]
    return [f"not made by anything: {p.relative_to(ROOT).as_posix()} (a page is edited in docs/guide/body/)" for p in there if p.resolve() not in made]


def main():
    files = build()
    faults = broken_links(files) + left_over(files) + one_name_twice([item[2] for item in LISTED])
    faults += missing_pictures(read(GUIDE / "guide.css")) + unknown_chapters(p.stem for p in (GUIDE / "body").glob("*.html"))
    faults += [f"no chapter: docs/{p} (give it a line in docs/README.md)" for p in pages_without_chapter(LISTED)]
    if "--check" in sys.argv[1:]:
        faults += stale(files)
    else:
        for path, text in files.items():
            path.parent.mkdir(exist_ok=True)
            if not path.exists() or read(path) != text:
                path.write_text(text, encoding="utf-8", newline="\n")
        print(f"{len(files)} files made")
    for f in faults:
        print("FAULT:", f)
    sys.exit(1 if faults else 0)


if __name__ == "__main__":
    main()
