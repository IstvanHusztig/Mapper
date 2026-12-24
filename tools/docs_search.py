"""The guide's search index (pure standard library): every page cut into sections at its headings."""
import json
import re
from html.parser import HTMLParser


class Sections(HTMLParser):
    """The sections of a page's text: level, title, anchor and what stands under the heading."""

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.found = [{"level": 0, "title": "", "anchor": "", "text": []}]
        self.heading = False
        self.skipped = 0

    def handle_starttag(self, tag, attrs):
        if tag in ("script", "style", "svg"):
            self.skipped += 1
        elif tag in ("h1", "h2", "h3") and not self.skipped:
            self.heading = True
            self.found.append({"level": int(tag[1]), "title": "", "anchor": dict(attrs).get("id") or "", "text": []})

    def handle_endtag(self, tag):
        if tag in ("script", "style", "svg"):
            self.skipped = max(0, self.skipped - 1)
        elif tag in ("h1", "h2", "h3"):
            self.heading = False

    def handle_data(self, data):
        if self.skipped:
            return
        if self.heading:
            self.found[-1]["title"] += data
        else:
            self.found[-1]["text"].append(data)


def one_line(text):
    return re.sub(r"\s+", " ", text).strip()


def entries(page, title, part, body):
    """The index entries of one page: its path in the guide, its title, the guide's part, then section by section."""
    parser = Sections()
    parser.feed(body)
    out = []
    for s in parser.found:
        text, head = one_line(" ".join(s["text"])), one_line(s["title"])
        if head or text:
            out.append({"p": page, "pt": title, "g": part, "s": head, "a": s["anchor"], "l": s["level"], "x": text})
    return out


def script(index):
    """The index as a script, so that a page opened from disk can read it."""
    lines = ",\n".join(json.dumps(e, ensure_ascii=True, separators=(",", ":")) for e in index)
    return "// Made by tools/build_guide.py: do not edit.\nwindow.DOCS_INDEX = [\n" + lines + "\n];\n"
