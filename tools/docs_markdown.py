"""A Markdown page as HTML, for the guide (pure standard library): what the pages of docs/ use, not all of Markdown.

Headings (with the anchors GitHub gives them), paragraphs, lists in lists, tables, code blocks, quotes, links, code, bold
and italic. A line <!-- diagram: name --> before a code block puts the diagram in the block's place: who reads the .md
sees the block, who reads the guide the drawing. The page's top line (docs-nav) is left out, the guide has its own.
"""
import html
import re


def slug_of(text, used):
    text = re.sub(r"[^\w\s-]", "", text.lower())
    slug = re.sub(r"\s", "-", text.strip())
    n = used.get(slug, 0)
    used[slug] = n + 1
    return slug if n == 0 else f"{slug}-{n}"


def inline(text, link):
    """The marks inside a line. Code is taken out first, so that nothing in it is read as a mark."""
    code = []

    def keep(m):
        code.append(f"<code>{html.escape(m.group(2).strip(), quote=False)}</code>")
        return f"\0{len(code) - 1}\0"

    text = re.sub(r"(`+)(.+?)\1", keep, text)
    text = html.escape(text, quote=False)
    text = re.sub(r"\[([^\]]+)\]\(([^)\s]+)\)", lambda m: f'<a href="{html.escape(link(html.unescape(m.group(2))))}">{m.group(1)}</a>', text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    text = re.sub(r"(?<![\w*])\*([^*\s](?:[^*]*[^*\s])?)\*(?![\w*])", r"<i>\1</i>", text)
    return re.sub(r"\0(\d+)\0", lambda m: code[int(m.group(1))], text)


ITEM = re.compile(r"(\s*)([-*+]|\d+[.)])\s+(.*)")
HEADING = re.compile(r"(#{1,5})\s+(.*?)\s*#*$")
DIAGRAM = re.compile(r"<!-- diagram: [\w-]+ -->$")


class Converter:
    def __init__(self, text, link):
        self.lines = text.replace("\r\n", "\n").split("\n")
        self.at = 0
        self.link = link
        self.used = {}
        self.title = ""

    def run(self, lines=None):
        """The blocks of the page, or of the lines given (what stands inside a list item or a quote)."""
        outer = self.lines, self.at
        if lines is not None:
            self.lines, self.at = lines, 0
        out = []
        while self.at < len(self.lines):
            block = self.block()
            if block:
                out.append(block)
        self.lines, self.at = outer
        return "\n".join(out)

    def block(self):
        line = self.lines[self.at]
        text = line.strip()
        if not text:
            self.at += 1
            return ""
        if text == "<!-- docs-nav -->":
            self.at += 1
            self.taken_while(lambda s: s.startswith(">"))
            return ""
        if DIAGRAM.match(text):
            self.at += 1
            if self.at < len(self.lines) and self.lines[self.at].strip().startswith("```"):
                self.code()
            return text
        if text.startswith("```"):
            return self.code()
        if m := HEADING.match(text):
            return self.heading(len(m.group(1)), m.group(2))
        if self.table_starts():
            return self.table()
        if text.startswith(">"):
            inner = [re.sub(r"^\s*> ?", "", s) for s in self.taken_while(lambda s: s.startswith(">"))]
            return f"<blockquote>{self.run(inner)}</blockquote>"
        if ITEM.match(line):
            return self.items()
        if re.fullmatch(r"(-{3,}|\*{3,})", text):
            self.at += 1
            return "<hr>"
        return self.paragraph()

    def taken_while(self, wanted):
        out = []
        while self.at < len(self.lines) and wanted(self.lines[self.at].strip()):
            out.append(self.lines[self.at])
            self.at += 1
        return out

    def code(self):
        self.at += 1
        inside = self.taken_while(lambda s: not s.startswith("```"))
        self.at += 1
        return f"<pre><code>{html.escape(chr(10).join(inside), quote=False)}</code></pre>"

    def heading(self, level, text):
        self.at += 1
        plain = html.unescape(re.sub(r"<[^>]+>", "", inline(text, self.link)))
        if level == 1 and not self.title:
            self.title = plain
        return f'<h{level} id="{html.escape(slug_of(plain, self.used))}">{inline(text, self.link)}</h{level}>'

    def table(self):
        rows = self.taken_while(lambda s: s.startswith("|"))
        cells = [[c.replace("\0", "|").strip() for c in r.strip().replace("\\|", "\0").strip("|").split("|")] for r in rows]
        head = "".join(f"<th>{inline(c, self.link)}</th>" for c in cells[0])
        body = "\n".join("<tr>" + "".join(f"<td>{inline(c, self.link)}</td>" for c in row) + "</tr>" for row in cells[2:])
        return f'<div class="table-wrap"><table>\n<tr>{head}</tr>\n{body}\n</table></div>'

    def items(self):
        """A list: every item with the lines set in below it, read as blocks of their own."""
        first = ITEM.match(self.lines[self.at])
        depth, ordered = len(first.group(1)), first.group(2)[0].isdigit()
        number = int(first.group(2)[:-1]) if ordered else 1
        out = []
        while self.at < len(self.lines) and (m := ITEM.match(self.lines[self.at])) and len(m.group(1)) == depth:
            inner = [m.group(3)]
            self.at += 1
            while self.at < len(self.lines) and self.belongs(depth, ordered):
                inner.append(self.lines[self.at])
                self.at += 1
            width = min((len(s) - len(s.lstrip()) for s in inner[1:] if s.strip()), default=0)
            content = self.run([inner[0]] + [s[width:] for s in inner[1:]])
            out.append("<li>" + re.sub(r"^<p>(.*?)</p>", r"\1", content, count=1, flags=re.S) + "</li>")
        tag = "ol" if ordered else "ul"
        start = f' start="{number}"' if number != 1 else ""
        return f"<{tag}{start}>\n" + "\n".join(out) + f"\n</{tag}>"

    def belongs(self, depth, ordered):
        """The line is still part of the item: set in deeper, or the item's text going on; an empty one if such a line follows."""
        line = self.lines[self.at]
        if line.strip():
            deeper = len(line) - len(line.lstrip()) > depth
            return deeper or (bool(self.lines[self.at - 1].strip()) and not self.starts_block(ordered))
        after = next((s for s in self.lines[self.at:] if s.strip()), "")
        return len(after) - len(after.lstrip()) > depth

    def table_starts(self):
        """The line here is a table's first row: the row of dashes follows."""
        after = self.lines[self.at + 1] if self.at + 1 < len(self.lines) else ""
        return self.lines[self.at].strip().startswith("|") and bool(re.match(r"\s*\|[\s:|-]+\|?\s*$", after))

    def starts_block(self, in_numbers=False):
        """The line here ends the text above it. A sentence may go on with a number or a |, as in "(gain\\n0) and": as on
        GitHub only a list from 1 on ends it, or the next number of a numbered list (in_numbers)."""
        line = self.lines[self.at]
        if m := ITEM.match(line):
            return in_numbers or not m.group(2)[0].isdigit() or int(m.group(2)[:-1]) == 1
        return bool(HEADING.match(line.strip())) or line.strip().startswith(("```", ">", "<!--")) or self.table_starts()

    def paragraph(self):
        out = [self.lines[self.at].strip()]
        self.at += 1
        while self.at < len(self.lines) and self.lines[self.at].strip() and not self.starts_block():
            out.append(self.lines[self.at].strip())
            self.at += 1
        text = " ".join(out)
        return "" if re.fullmatch(r"<!--.*?-->", text) else f"<p>{inline(text, self.link)}</p>"


def convert(text, link=lambda href: href):
    """(title, HTML of the page). link: what a link of the page becomes in the guide."""
    c = Converter(text, link)
    body = c.run()
    return c.title, body
