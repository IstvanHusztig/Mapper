"""The guide's tools: the diagrams (tools/docs_diagram.py), Markdown as HTML (tools/docs_markdown.py), the search index
(tools/docs_search.py) and the guide itself (tools/build_guide.py --check)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import build_guide  # noqa: E402
import docs_diagram  # noqa: E402
import docs_markdown  # noqa: E402
import docs_search  # noqa: E402


def two_boxes(**arrow):
    return {"title": "t", "size": [400, 200],
            "box": [{"id": "a", "at": [10, 20, 120, 60], "title": "First", "link": "#one"},
                    {"id": "b", "at": [250, 20, 120, 60], "title": "Second", "text": "one line\nanother"}],
            "arrow": [{"from": "a", "to": "b", **arrow}]}


class Diagram(unittest.TestCase):
    def test_boxes_side_by_side_are_joined_by_a_straight_line(self):
        svg = docs_diagram.draw(two_boxes(), "x")
        self.assertIn('d="M130,50 L250,50"', svg)
        self.assertIn('<a class="d-node d-plain" href="#one">', svg)

    def test_an_arrow_with_a_way_of_its_own_leaves_straight_across_from_it(self):
        points = docs_diagram.route({"via": [[100, 150], [300, 150]], "sides": ["bottom", "bottom"]}, [10, 20, 120, 60], [250, 20, 120, 60])
        self.assertEqual(points, [(100, 80), (100, 150), (300, 150), (300, 80)])

    def test_faults_are_named_and_not_drawn(self):
        def fault(change):
            spec = two_boxes()
            change(spec)
            with self.assertRaises(docs_diagram.DiagramError) as e:
                docs_diagram.draw(spec, "x")
            return str(e.exception)
        self.assertIn("wider than the box", fault(lambda s: s["box"][0].update(title="A title much too long for its box")))
        self.assertIn("lies over", fault(lambda s: s["box"][1].update(at=[100, 20, 120, 60])))
        self.assertIn("unknown box", fault(lambda s: s["arrow"][0].update(to="c")))
        self.assertIn("unknown kind", fault(lambda s: s["box"][0].update(kind="pink")))
        self.assertIn("outside", fault(lambda s: s["box"][1].update(at=[300, 20, 120, 60])))


class Markdown(unittest.TestCase):
    def html(self, text):
        return docs_markdown.convert(text)[1]

    def test_headings_have_the_anchors_of_github(self):
        title, body = docs_markdown.convert("# A page\n\n## The `x_y` rule: a, b\n\n## Twice\n\n## Twice\n")
        self.assertEqual(title, "A page")
        self.assertIn('<h2 id="the-x_y-rule-a-b">The <code>x_y</code> rule: a, b</h2>', body)
        self.assertIn('id="twice"', body)
        self.assertIn('id="twice-1"', body)

    def test_lists_in_lists_and_lines_going_on(self):
        self.assertEqual(self.html("- one\n  goes on\n  - inner\n- two\n").replace("\n", ""),
                         "<ul><li>one goes on<ul><li>inner</li></ul></li><li>two</li></ul>")
        self.assertIn("<ol>", self.html("1. one\n2. two\n"))

    def test_a_numbered_list_keeps_its_first_number(self):
        self.assertEqual(self.html("0. zero\n1. one\n\nText\n\n8. eight\n9. nine\n").replace("\n", ""),
                         '<ol start="0"><li>zero</li><li>one</li></ol><p>Text</p><ol start="8"><li>eight</li><li>nine</li></ol>')

    def test_a_sentence_goes_on_with_a_number_or_a_bar(self):
        self.assertEqual(self.html("- lost (0.048 m with gain\n  0) and more\n- two\n").replace("\n", ""),
                         "<ul><li>lost (0.048 m with gain 0) and more</li><li>two</li></ul>")
        self.assertEqual(self.html("a / `b /\n|c|`\n#5 too"), "<p>a / <code>b / |c|</code> #5 too</p>")
        self.assertIn("<ol>", self.html("Text\n1. a list from one\n"))
        self.assertIn("<table>", self.html("Text\n| a |\n|---|\n| 1 |\n"))

    def test_marks_inside_code_stay_as_they_are(self):
        self.assertEqual(self.html("a `**b** <c>` **d** *e* 2 * 3 * 4"),
                         "<p>a <code>**b** &lt;c&gt;</code> <b>d</b> <i>e</i> 2 * 3 * 4</p>")

    def test_a_table_and_a_code_block(self):
        body = self.html("| a | b |\n|---|---|\n| `x` | 1 \\| 2 |\n\n```\n# no heading\n```\n")
        self.assertIn("<td><code>x</code></td><td>1 | 2</td>", body)
        self.assertIn("<pre><code># no heading</code></pre>", body)

    def test_a_diagram_takes_the_place_of_the_block_below_it(self):
        self.assertEqual(self.html("<!-- diagram: x -->\n```\na -> b\n```\nText\n"), "<!-- diagram: x -->\n<p>Text</p>")


class Search(unittest.TestCase):
    def test_a_page_is_cut_at_its_headings_and_drawings_are_left_out(self):
        found = docs_search.entries("p.html", "Page", "Part", '<h1>Page</h1><p>a</p><svg><text>no</text></svg><h2 id="x">Two <i>words</i></h2>b')
        self.assertEqual([(e["s"], e["a"], e["x"]) for e in found], [("Page", "", "a"), ("Two words", "x", "b")])


class Guide(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.files = build_guide.build()

    def test_every_page_has_a_chapter_and_every_link_leads_somewhere(self):
        self.assertEqual(build_guide.pages_without_chapter(build_guide.LISTED), [])
        self.assertEqual(build_guide.broken_links(self.files), [])

    def test_a_dead_link_and_a_page_without_a_chapter_are_found(self):
        page = build_guide.GUIDE / "result.html"
        files = {**self.files, page: self.files[page] + '<a href="nowhere.html">x</a><a href="terms.html#t-nothing">y</a>'}
        self.assertEqual(build_guide.broken_links(files), ["result.html: no such file: nowhere.html", "result.html: no such place: terms.html#t-nothing"])
        fewer = [item for item in build_guide.LISTED if item[2] != "roadmap.md"]
        self.assertEqual(build_guide.pages_without_chapter(fewer), ["roadmap.md"])

    def test_a_missing_picture_or_script_and_a_mistyped_place_are_found(self):
        page = build_guide.GUIDE / "result.html"
        links = [build_guide.guide_link("roadmap.md", href, "") for href in ("index.html#t-nothing", "README.md#nothing")]
        files = {**self.files, page: self.files[page] + '<img src="pictures/none.webp"><script src="none.js"></script>'
                 + "".join(f'<a href="{href}">x</a>' for href in links)}
        self.assertEqual(build_guide.broken_links(files), [
            "result.html: no such file: none.js", "result.html: no such file: pictures/none.webp",
            "result.html: no such place: documents.html#nothing", "result.html: no such place: index.html#t-nothing"])
        self.assertEqual(build_guide.missing_pictures(build_guide.read(build_guide.GUIDE / "guide.css")), [])
        self.assertEqual(build_guide.missing_pictures('a { background: url("pictures/none.webp"), url(data:x) }'),
                         ["guide.css: no such file: pictures/none.webp"])

    def test_the_made_files_are_as_they_would_be_made_now(self):
        self.assertEqual(build_guide.stale(self.files), [])
        page = build_guide.GUIDE / "result.html"
        self.assertEqual(build_guide.stale({page: self.files[page] + "x"}), ["stale: docs/guide/result.html (run python tools/build_guide.py)"])

    def test_a_page_in_the_wrong_place_and_a_chapter_without_a_part_are_found(self):
        self.assertEqual(build_guide.left_over(self.files), [])
        fewer = {p: t for p, t in self.files.items() if p != build_guide.DOCS / "performance.html"}
        self.assertEqual(build_guide.left_over(fewer), ["not made by anything: docs/performance.html (a page is edited in docs/guide/body/)"])
        self.assertEqual(build_guide.unknown_chapters(["index", "window", "forgotten"]), ["no such chapter in PARTS: docs/guide/body/forgotten.html"])

    def test_two_pages_never_share_a_file(self):
        self.assertEqual(build_guide.one_name_twice([item[2] for item in build_guide.LISTED]), [])
        self.assertEqual(build_guide.one_name_twice(["Notes.md", "guide/pages/notes.html"]),
                         ["one file for two pages: Notes.md and guide/pages/notes.html"])
        self.assertEqual(build_guide.one_name_twice(["Notes.md", "Notes.md"]), ["named twice in docs/README.md: Notes.md"])

    def test_places_of_the_old_guide_are_led_on(self):
        self.assertEqual(build_guide.guide_link("regions/gui.md", "../index.html#t-pose", "../"), "../terms.html#t-pose")
        self.assertEqual(build_guide.guide_link("roadmap.md", "index.html#p-loop", "../"), "../settings.html#p-loop")
        self.assertEqual(build_guide.guide_link("roadmap.md", "regions/gui.md#x", "../"), "../pages/regions-gui.html#x")
        self.assertEqual(build_guide.guide_link("roadmap.md", "index.html#practice", "../"), "../recording.html#top")
        for places in build_guide.OLD_PAGE_PLACES.values():
            for page, _, place in (target.partition("#") for target in places.values()):
                self.assertIn(f'id="{place}"', self.files[build_guide.GUIDE / page])
        self.assertEqual(build_guide.guide_link("regions/gui.md", "../../src/main.cpp", "../"), "../../../src/main.cpp")


if __name__ == "__main__":
    unittest.main()
