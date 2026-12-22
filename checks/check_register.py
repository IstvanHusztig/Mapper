#!/usr/bin/env python3
"""The check register: what the tests assert, as data, and what proves each instrument.

Reads the test sources (tests/*.cpp, tests/*.h, tests/test_*.py) and writes / compares ONE text file,
checks/tests.register: per test case its file, name and markers, every assertion as one line, the calls it makes to
helpers that assert, and the constants and tables its limits come from. See openspec/changes/check-register
(design D1-D7).

    python checks/check_register.py                 compare the sources with checks/tests.register
    python checks/check_register.py --print         write the generated register to stdout
    python checks/check_register.py --record        write checks/tests.register (the orchestrator's; refuses with
                                                    uncommitted changes under tests/ and outside the main working
                                                    tree unless --allow-worktree)
    python checks/check_register.py --instruments   check checks/instruments.toml against the register, print the table
    --root DIR                                      another tree (default: the repository this file is in)

Exit codes of a comparison: 0 no difference, 3 additions only (cases, assertions, calls, values, loops added), 1 a
change (anything removed; any difference in the normalised text of an assertion, a call or a value; a case moved to
another file; a marker, a conditional or a #define/#undef added or removed; an instruments fault), 2 a source cannot be
read (file:line on stderr) or no register is recorded ("no register: cannot compare"). --record refuses with 4.

Assertions are the doctest macros CHECK*, REQUIRE*, WARN*, FAIL and FAIL_CHECK, and in Python assert statements and the
assert*/fail calls. A helper is a function, a lambda bound to a name (`auto X = [..](..){..};`, at file scope or in a
body) or, in Python, a method, function or lambda bound to a name that asserts or calls a helper that does; its
assertions are lines (of the file block, of the case that defines the lambda, prefixed `[X]` like a subcase), and every
call of it is a `call:` line with its arguments (C++: also `x.must_hold(..)` of a struct under tests/). Markers include
those of an enclosing TEST_SUITE / TEST_SUITE_BEGIN (`suite:<decorator>`) and, in Python, EVERY decorator of a test
method or class whatever its name (`class:<decorator>` for a class, with its arguments as written), and `skipTest` for a
test that skips itself. Every #define and #undef is a `conditional:` line; an assertion inside the arguments of a
function-like macro, defined in tests/ or not (any plain identifier that wraps an assertion macro call), carries the
prefix `[macro NAME]`.

Lines of the other kinds, in every function body under tests/ (cases, helpers, any other function, lambdas) and for
Python in tests, helpers, module functions, class bodies and the module level:
  value:    file-scope declarations with a numeric literal, every local declaration with one in its initialiser (a call,
            brace or paren initialiser too), enumerators with a literal (`Mode :: matched = 1`);
  loop:     the list of a range-based for with a numeric literal or over a braced list, the header of a classic for
            whose init or condition holds a literal (Python: a `for` header with a literal in it, or over a tuple, list,
            set or dict written out, strings too);
  number:   every other statement that holds a numeric literal (assignment, call argument, return, condition, expression,
            case label; up to its `;` or the header of an if / while / switch), unless an assert, call, value or loop line
            records it already; a literal after the parameter list of a function (a constructor's initialisers);
  default:  the whole normalised parameter list of every function and lambda that has a default argument;
  guarded:  the statements of a Python `with self.assertRaises(..)` block (replacing its body is a change);
  built:    the sources of add_executable(lidar_odometry_tests ...) in tests/CMakeLists.txt (a tests/*.cpp with cases
            that is in neither this list nor gui_panel_tests' (the panels drawn by ImGui, recorded as
            "gui_panel_tests: <file>") stops the reader, exit 2; removing one from a list is a change).
In Python a conditional line is also made by a module hook (setUpModule, tearDownModule, load_tests), an assignment to or
deletion of an assert*/fail* name or of a test class, a setattr / patch naming a TestCase assertion, and a try/except
(or contextlib.suppress) that can swallow an AssertionError round an assertion.

`--counts` prints what a complete run must report (the C++ cases and their skips, the Python tests and their skips) for
tools/step_checks.py, which compares it with what doctest and unittest say they ran: that catches a whole case that does
not run (a filter in main.cpp, DOCTEST_CONFIG_DISABLE, a skipped class), not an assertion that is not reached inside a
case.

What it does NOT see (also in the register's header, the same words): an assertion in a branch never taken (`if (false)`,
Python `if False:`), a `return` or `continue` before an assertion, a lambda or a nested def that is never called; a limit
computed while a test runs from data (a function's result, a file the test reads, a string or character literal that is
parsed); a macro or a monkey-patch defined outside tests/; limits in src/ (the verdict limits, the settings hash); the
meaning of a test. A lambda handed to a function that never calls it is the same blind spot as a lambda never called.

Pure standard library; imports nothing from tools/.
"""
from __future__ import annotations

import argparse
import ast
import collections
import json
import os
import re
import subprocess
import sys
import tomllib
import unittest
from pathlib import Path

REGISTER_PATH = "checks/tests.register"
INSTRUMENTS_PATH = "checks/instruments.toml"

EXIT_SAME, EXIT_CHANGE, EXIT_UNREADABLE, EXIT_ADDITIONS, EXIT_REFUSED = 0, 1, 2, 3, 4

NOT_SEEN = [
    "# Not seen: an assertion in a branch never taken (if (false), Python if False:), a return or continue before an assertion,",
    "# a lambda or nested def that is never called, a limit computed while a test runs from data (a function's result, a file",
    "# the test reads, a number written in a string), a macro or monkey-patch defined outside tests/, limits in src/ (the",
    "# verdict limits, the settings hash), the meaning of a test. The executed counts of tools/step_checks.py catch whole",
    "# cases that do not run, not assertions inside a case.",
]


class ReadError(Exception):
    def __init__(self, path, line, message):
        super().__init__(f"{path}:{line}: {message}")
        self.path, self.line, self.message = path, line, message


# ---------------------------------------------------------------------------------------------------------------
# C++ lexer: comments out, literals whole, brackets matched, #if 0 out, other conditionals noted
# ---------------------------------------------------------------------------------------------------------------

class Tok:
    __slots__ = ("k", "t", "s", "e", "ln")

    def __init__(self, k, t, s, e, ln):
        self.k, self.t, self.s, self.e, self.ln = k, t, s, e, ln

    def __repr__(self):
        return f"Tok({self.k},{self.t!r},{self.ln})"


PUNCT3 = ("<<=", ">>=", "<=>", "->*", "...")
PUNCT2 = ("::", "->", "++", "--", "<<", ">>", "<=", ">=", "==", "!=", "&&", "||", "+=", "-=", "*=", "/=", "%=", "&=",
          "|=", "^=", ".*", "##")
IDENT = re.compile(r"[^\W\d]\w*")
RAW_PREFIX = {"R", "u8R", "uR", "UR", "LR"}
STR_PREFIX = {"u8", "u", "U", "L"}
OPENERS = {"(": ")", "[": "]", "{": "}"}
CLOSERS = {")": "(", "]": "[", "}": "{"}


def collapse(text):
    return re.sub(r"\s+", " ", text).strip()


class Lexed:
    def __init__(self, path, src, toks, match, conds, clean, macros=()):
        self.path, self.src, self.toks, self.match, self.conds, self.clean = path, src, toks, match, conds, clean
        self.macros = set(macros)        # names of the function-like macros this file defines


def lex(src, path):
    return _Lexer(src, path).run()


class _Lexer:
    def __init__(self, src, path):
        self.src, self.path = src, path
        self.n = len(src)
        self.i = 0
        self.line = 1
        self.toks = []
        self.conds = []          # (token index, line, text)
        self.macros = set()
        self.clean = list(src)
        self.ifstack = []        # ("live" | "if0", line)
        self.bstack = []         # token indices of open brackets
        self.match = {}

    def err(self, message, line=None):
        raise ReadError(self.path, self.line if line is None else line, message)

    def blank(self, a, b):
        c = self.clean
        for k in range(a, b):
            if c[k] != "\n":
                c[k] = " "

    def line_comment_end(self, i):
        src, n = self.src, self.n
        j = i
        while True:
            e = src.find("\n", j)
            if e < 0:
                return n
            if e > i and src[e - 1] == "\\":
                j = e + 1
                self.line += 1
                continue
            return e

    def quoted(self, j, q, what):
        src, n = self.src, self.n
        k = j + 1
        start_line = self.line
        while True:
            if k >= n or src[k] == "\n":
                self.err(f"unterminated {what} literal", start_line)
            ch = src[k]
            if ch == "\\":
                if src[k + 1:k + 2] == "\n":
                    self.line += 1
                k += 2
                continue
            if ch == q:
                return k + 1
            k += 1

    def add(self, kind, text, s, e, ln):
        self.toks.append(Tok(kind, text, s, e, ln))

    def run(self):
        src, n = self.src, self.n
        bol = True
        while self.i < n:
            i = self.i
            c = src[i]
            if c == "\n":
                self.line += 1
                self.i += 1
                bol = True
                continue
            if c in " \t\f\v":
                self.i += 1
                continue
            if c == "\\" and src.startswith("\\\n", i):
                self.line += 1
                self.i += 2
                continue
            if c == "/" and src.startswith("//", i):
                e = self.line_comment_end(i)
                self.blank(i, e)
                self.i = e
                continue
            if c == "/" and src.startswith("/*", i):
                e = src.find("*/", i + 2)
                if e < 0:
                    self.err("unterminated comment")
                self.line += src.count("\n", i, e + 2)
                self.blank(i, e + 2)
                self.i = e + 2
                continue
            if c == "#" and bol:
                self.directive()
                continue
            bol = False
            ln = self.line
            if c == '"' or c == "'":
                e = self.quoted(i, c, "string" if c == '"' else "character")
                self.blank(i, e)
                self.add("str" if c == '"' else "chr", src[i:e], i, e, ln)
                self.i = e
                continue
            m = IDENT.match(src, i)
            if m:
                word, e = m.group(), m.end()
                nxt = src[e:e + 1]
                if nxt == '"' and word in RAW_PREFIX:
                    p = src.find("(", e + 1)
                    delim = src[e + 1:p] if p >= 0 else ""
                    if p < 0 or len(delim) > 16 or re.search(r"[\s()\\]", delim):
                        self.err("cannot read the raw string literal")
                    term = ")" + delim + '"'
                    q = src.find(term, p + 1)
                    if q < 0:
                        self.err("unterminated raw string literal")
                    end = q + len(term)
                    self.line += src.count("\n", e, end)
                    self.blank(i, end)
                    self.add("str", src[i:end], i, end, ln)
                    self.i = end
                    continue
                if nxt in ('"', "'") and word in STR_PREFIX:
                    end = self.quoted(e, nxt, "string" if nxt == '"' else "character")
                    self.blank(i, end)
                    self.add("str" if nxt == '"' else "chr", src[i:end], i, end, ln)
                    self.i = end
                    continue
                self.add("id", word, i, e, ln)
                self.i = e
                continue
            if c.isdigit() or (c == "." and src[i + 1:i + 2].isdigit()):
                j = i + 1
                hexa = src.startswith(("0x", "0X"), i)
                while j < n:
                    ch = src[j]
                    if ch.isalnum() or ch in "_.":
                        j += 1
                    elif ch == "'" and src[j + 1:j + 2].isalnum():
                        j += 1
                    elif ch in "+-" and src[j - 1] in ("pP" if hexa else "eEpP"):
                        j += 1
                    else:
                        break
                self.add("num", src[i:j], i, j, ln)
                self.i = j
                continue
            if c in OPENERS:
                self.bstack.append(len(self.toks))
            elif c in CLOSERS:
                if not self.bstack:
                    self.err(f"unmatched '{c}'")
                if self.toks[self.bstack[-1]].t != CLOSERS[c]:
                    o = self.toks[self.bstack[-1]]
                    self.err(f"unmatched '{o.t}' (the '{c}' at line {self.line} does not close it)", o.ln)
                o = self.bstack.pop()
                self.match[o] = len(self.toks)
                self.match[len(self.toks)] = o
            op = None
            for cand in PUNCT3:
                if src.startswith(cand, i):
                    op = cand
                    break
            if op is None:
                for cand in PUNCT2:
                    if src.startswith(cand, i):
                        op = cand
                        break
            if op is None:
                op = c
            self.add("p", op, i, i + len(op), ln)
            self.i = i + len(op)
        if self.bstack:
            o = self.toks[self.bstack[-1]]
            self.err(f"unmatched '{o.t}'", o.ln)
        if self.ifstack:
            self.err("unterminated #if", self.ifstack[-1][1])
        match = [self.match.get(k, -1) for k in range(len(self.toks))]
        return Lexed(self.path, src, self.toks, match, self.conds, "".join(self.clean), self.macros)

    def directive(self):
        src, n = self.src, self.n
        start, ln0 = self.i, self.line
        j = start + 1
        parts = []
        while j < n:
            ch = src[j]
            if ch == "\n":
                break
            if ch == "\\" and src.startswith("\\\n", j):
                j += 2
                self.line += 1
                parts.append(" ")
                continue
            if ch == "/" and src.startswith("/*", j):
                e = src.find("*/", j + 2)
                if e < 0:
                    self.err("unterminated comment", self.line)
                self.line += src.count("\n", j, e + 2)
                self.blank(j, e + 2)
                j = e + 2
                parts.append(" ")
                continue
            if ch == "/" and src.startswith("//", j):
                e = self.line_comment_end(j)
                self.blank(j, e)
                j = e
                break
            if ch == '"':
                e = j + 1
                while e < n and src[e] not in '"\n':
                    e += 2 if src[e] == "\\" else 1
                self.blank(j, min(e + 1, n))
                parts.append('""')
                j = e + 1
                continue
            parts.append(ch)
            j += 1
        end = min(j, n)
        self.i = end
        text = "".join(parts)
        m = re.match(r"\s*(\w+)\s*(.*)", text, re.S)
        if not m:
            return
        name, rest = m.group(1), collapse(m.group(2))
        if name == "if" and rest == "0":
            self.skip_if0(start, end, ln0)
            return
        shown = "#" + name + (" " + rest if rest else "")
        if name in ("if", "ifdef", "ifndef"):
            self.ifstack.append(("live", ln0))
            self.conds.append((len(self.toks), ln0, shown))
        elif name in ("else", "elif"):
            if not self.ifstack:
                self.err(f"#{name} without #if", ln0)
            self.conds.append((len(self.toks), ln0, shown))
        elif name == "endif":
            if not self.ifstack:
                self.err("#endif without #if", ln0)
            kind, _ = self.ifstack.pop()
            if kind == "live":
                self.conds.append((len(self.toks), ln0, shown))
        elif name in ("define", "undef"):
            self.conds.append((len(self.toks), ln0, shown))
            md = re.match(r"\s*define\s+([A-Za-z_]\w*)\(", text)
            if md:
                self.macros.add(md.group(1))

    def skip_if0(self, start, end, ln0):
        """`#if 0` removed like a comment up to its #endif; the #else branch of it stays."""
        src, n = self.src, self.n
        self.blank(start, end)
        depth = 1
        pos = end + 1
        cur = self.line + 1
        while True:
            if pos > n:
                self.err("unterminated #if 0", ln0)
            e = src.find("\n", pos)
            e = n if e < 0 else e
            m = re.match(r"\s*#\s*(\w+)\s*(.*)", src[pos:e])
            self.blank(pos, e)
            if m:
                nm = m.group(1)
                if nm in ("if", "ifdef", "ifndef"):
                    depth += 1
                elif nm == "endif":
                    depth -= 1
                    if depth == 0:
                        break
                elif nm in ("else", "elif") and depth == 1:
                    if nm == "else":
                        self.ifstack.append(("if0", ln0))
                    else:
                        self.ifstack.append(("live", ln0))
                        self.conds.append((len(self.toks), cur, "#elif " + collapse(m.group(2))))
                    break
            if e >= n:
                self.err("unterminated #if 0", ln0)
            pos = e + 1
            cur += 1
        self.line = cur
        self.i = e


# ---------------------------------------------------------------------------------------------------------------
# C++ structure: scopes, cases, functions, values
# ---------------------------------------------------------------------------------------------------------------

ASSERT_NAME = re.compile(r"(?:(?:CHECK|REQUIRE|WARN)(?:_[A-Za-z0-9_]+)?|FAIL(?:_CHECK)?)\Z")
ASSERT_WORD = re.compile(r"(?<![A-Za-z0-9_])(?:(?:CHECK|REQUIRE|WARN)(?:_[A-Za-z0-9_]+)?|FAIL(?:_CHECK)?)(?![A-Za-z0-9_])")


class Func:
    __slots__ = ("name", "is_case", "case_name", "markers", "line", "lo", "hi", "cls", "plp")

    def __init__(self, name, is_case, line, lo, hi, cls, case_name="", markers=(), plp=None):
        self.name, self.is_case, self.line, self.lo, self.hi, self.cls = name, is_case, line, lo, hi, cls
        self.case_name, self.markers = case_name, list(markers)
        self.plp = plp                   # index of the `(` of its parameter list, if any


class FileScan:
    def __init__(self, lx):
        self.lx = lx
        self.path = lx.path
        self.funcs = []          # in source order
        self.values = []         # (token index, text) outside function bodies
        self.defaults = []       # (token index, text): declarations whose parameter list has a default argument
        self.declared = set()    # names of functions declared (not defined) at scope level


def render(lx, a, b, abbreviate=False):
    """The tokens a..b-1 as one line: comments gone, white space collapsed to one blank (or none where there was none)."""
    toks, src = lx.toks, lx.src
    out = []
    k = a
    prev_end = None
    while k < b:
        t = toks[k]
        if prev_end is not None:
            out.append(" " if src[prev_end:t.s] else "")
        if abbreviate and t.t == "{" and lx.match[k] > k:
            close = lx.match[k]
            if any(toks[q].t == ";" for q in range(k + 1, close)):
                out.append("{...}")
                prev_end = toks[close].e
                k = close + 1
                continue
        out.append(t.t)
        prev_end = t.e
        k += 1
    text = collapse("".join(out))
    return re.sub(r"([(\[]) | ([)\]])| (,)", lambda m: m.group(1) or m.group(2) or m.group(3), text)


def decode_string(tok_text):
    m = re.match(r'(?:u8|u|U|L)?(R)?"', tok_text)
    body_start = m.end()
    if m.group(1):
        p = tok_text.index("(", body_start)
        delim = tok_text[body_start:p]
        return tok_text[p + 1:len(tok_text) - len(delim) - 2]
    body = tok_text[body_start:-1]
    return re.sub(r"\\(.)", lambda mm: mm.group(1) if mm.group(1) in "\"\\'" else mm.group(0), body)


def read_case_head(scan, lp, what="TEST_CASE"):
    """TEST_CASE( name [* decorators] ) (also TEST_SUITE and TEST_SUITE_BEGIN): the name and the markers."""
    lx = scan.lx
    toks = lx.toks
    rp = lx.match[lp]
    parts, cur, k = [], [], lp + 1
    while k < rp:
        t = toks[k]
        if t.t in OPENERS:
            cur.append(k)
            cur.extend(range(k + 1, lx.match[k] + 1))
            k = lx.match[k] + 1
            continue
        if t.t == "*":
            parts.append(cur)
            cur = []
        else:
            cur.append(k)
        k += 1
    parts.append(cur)
    name_toks = parts[0]
    if not name_toks or any(toks[q].k != "str" for q in name_toks):
        raise ReadError(scan.path, toks[lp].ln, f"{what} name is not made of string literals")
    name = collapse("".join(decode_string(toks[q].t) for q in name_toks))
    markers = []
    for part in parts[1:]:
        if not part:
            raise ReadError(scan.path, toks[lp].ln, f"empty decorator in {what}")
        text = render(lx, part[0], part[-1] + 1)
        text = text.split("::")[-1].strip()
        text = re.sub(r"\(\s*\)$", "", text)
        markers.append(text)
    return name, markers


def skip_template_header(lx, i, hi):
    toks = lx.toks
    if toks[i].t == "template" and i + 1 < hi and toks[i + 1].t == "<":
        depth = 0
        k = i + 1
        while k < hi:
            t = toks[k].t
            if t in OPENERS:
                k = lx.match[k] + 1
                continue
            if t == "<":
                depth += 1
            elif t == ">":
                depth -= 1
            elif t == ">>":
                depth -= 2
            k += 1
            if depth <= 0:
                return k
    return i


def stmt_end(lx, k, hi):
    toks = lx.toks
    while k < hi:
        t = toks[k].t
        if t in OPENERS:
            k = lx.match[k] + 1
            continue
        if t == ";" or t in CLOSERS:
            return k
        k += 1
    return hi


def has_number(lx, a, b):
    return any(lx.toks[q].k == "num" for q in range(a, b))


def has_default(lx, lp):
    """True when the parameter list whose `(` is token lp has a default argument (an `=` outside nested brackets)."""
    toks = lx.toks
    q, close = lp + 1, lx.match[lp]
    while q < close:
        if toks[q].t in OPENERS:
            q = lx.match[q] + 1
            continue
        if toks[q].t == "=":
            return True
        q += 1
    return False


def enumerator_values(scan, head, j, close, prefix):
    """`Name :: enumerator = literal` for the enumerators of an enum whose braces are j..close."""
    lx = scan.lx
    toks = lx.toks
    name = ""
    for q in head:
        if toks[q].t in ("enum", "class", "struct") and q + 1 < j and toks[q + 1].k == "id" and toks[q + 1].t not in ("class", "struct"):
            name = toks[q + 1].t
            break
    a, q = j + 1, j + 1
    while q <= close:
        if q == close or toks[q].t == ",":
            if a < q and any(toks[x].t == "=" for x in range(a, q)) and has_number(lx, a, q):
                scan.values.append((a, prefix + (name or "(anonymous)") + " :: " + render(lx, a, q, True)))
            a = q + 1
            q += 1
        elif toks[q].t in OPENERS:
            q = lx.match[q] + 1
        else:
            q += 1


def walk_scope(scan, lo, hi, cls, suite=()):
    """suite: the markers (`suite:<decorator>`) of the TEST_SUITE blocks round this scope; the TEST_SUITE_BEGIN of this
    scope adds its own from there to its TEST_SUITE_END."""
    lx = scan.lx
    toks, match = lx.toks, lx.match
    begin = []

    def active():
        return tuple(suite) + tuple("suite:" + m for m in begin)

    i = lo
    while i < hi:
        t = toks[i]
        if t.t == ";":
            i += 1
            continue
        if t.t in ("public", "private", "protected") and i + 1 < hi and toks[i + 1].t == ":":
            i += 2
            continue
        start = i
        j = skip_template_header(lx, i, hi)
        paren_idx = None
        mode = None
        while j < hi:
            tj = toks[j]
            if tj.t == ";":
                mode = "semi"
                break
            if tj.t == "{":
                mode = "brace"
                break
            if tj.t in ("(", "["):
                if tj.t == "(" and paren_idx is None:
                    paren_idx = j
                j = match[j] + 1
                continue
            if tj.t in CLOSERS:
                raise ReadError(scan.path, tj.ln, f"unexpected '{tj.t}' in a declaration")
            if tj.t == "=" and not (j > start and toks[j - 1].t == "operator"):
                mode = "assign"
                break
            j += 1
        if mode is None:
            raise ReadError(scan.path, toks[start].ln, "a declaration does not end before the end of its scope")
        first = toks[start].t
        prefix = "".join(c + " :: " for c in cls)
        if mode == "assign":
            k = stmt_end(lx, j, hi)
            if first not in ("using", "typedef", "static_assert") and has_number(lx, j + 1, k):
                scan.values.append((start, prefix + render(lx, start, k, True)))
            i = k + 1
            continue
        if mode == "semi":
            if first == "TEST_SUITE_BEGIN" and paren_idx == start + 1:
                begin[:] = read_case_head(scan, paren_idx, first)[1]
            elif first == "TEST_SUITE_END":
                begin[:] = []
            if paren_idx is not None and paren_idx > start and toks[paren_idx - 1].k == "id":
                scan.declared.add(toks[paren_idx - 1].t)
            if first not in ("using", "typedef", "static_assert", "friend") and paren_idx is not None:
                close = match[paren_idx]
                inside = range(paren_idx + 1, close)
                if has_default(lx, paren_idx):
                    scan.defaults.append((start, prefix + "defaults of " + render(lx, start, j, True)))
                elif has_number(lx, paren_idx + 1, close) and not any(toks[q].t == "=" for q in inside):
                    scan.values.append((start, prefix + render(lx, start, j, True)))
            i = j + 1
            continue
        # mode == "brace"
        head = range(start, j)
        words = [toks[q].t for q in head]
        close = match[j]
        if first == "TEST_CASE" and j == match[start + 1] + 1 and toks[start + 1].t == "(":
            name, markers = read_case_head(scan, start + 1)
            scan.funcs.append(Func("TEST_CASE", True, toks[start].ln, j + 1, close, cls, name, markers + list(active())))
            i = close + 1
            continue
        if "namespace" in words[:2] or first == "TEST_SUITE" or (first == "extern" and len(words) > 1 and toks[start + 1].k == "str"):
            inner = active()
            if first == "TEST_SUITE" and start + 1 < j and toks[start + 1].t == "(":
                inner += tuple("suite:" + m for m in read_case_head(scan, start + 1, first)[1])
            walk_scope(scan, j + 1, close, cls, inner)
            i = close + 1
            continue
        if "enum" in words and paren_idx is None:
            enumerator_values(scan, head, j, close, prefix)
            i = close + 1
            continue
        if paren_idx is None and any(w in ("struct", "class", "union") for w in words):
            name = ""
            for q in head:
                if toks[q].t in ("struct", "class", "union") and q + 1 < j and toks[q + 1].k == "id":
                    name = toks[q + 1].t
            walk_scope(scan, j + 1, close, cls + ((name or "(anonymous)"),), active())
            i = close + 1
            continue
        if paren_idx is not None:
            nt = toks[paren_idx - 1] if paren_idx > start else toks[paren_idx]
            if nt.k == "id" and nt.t != "operator" and not (paren_idx - 2 >= start and toks[paren_idx - 2].t == "operator"):
                name = nt.t
            else:
                name = "operator"
            scan.funcs.append(Func(name, False, nt.ln, j + 1, close, cls, plp=paren_idx))
            i = close + 1
            continue
        # a declaration initialised with braces: Foo x{1, 2};
        k = stmt_end(lx, close + 1, hi)
        if first not in ("using", "typedef") and has_number(lx, j, k):
            scan.values.append((start, prefix + render(lx, start, k, True)))
        i = k + 1
    return scan


def scan_cpp(path, src):
    lx = lex(src, path)
    scan = FileScan(lx)
    walk_scope(scan, 0, len(lx.toks), ())
    find_lambdas(scan)
    return scan


class Lam:
    """A lambda bound to a name inside a function body: `name = [..](..){ body }`; body tokens lo..hi-1."""
    __slots__ = ("name", "br", "lo", "hi", "owner")

    def __init__(self, name, br, lo, hi, owner):
        self.name, self.br, self.lo, self.hi, self.owner = name, br, lo, hi, owner


def lambda_body(lx, q, hi):
    """(first body token, index of the closing brace) of the lambda whose introducer `[` is token q, or None."""
    toks = lx.toks
    if q >= hi or toks[q].t != "[":
        return None
    k = lx.match[q] + 1
    while k < hi:
        t = toks[k].t
        if t == "{":
            return k + 1, lx.match[k]
        if t == ";" or t in CLOSERS:
            return None
        if t in OPENERS:
            k = lx.match[k] + 1
            continue
        k += 1
    return None


def find_lambdas(scan):
    """Lambdas bound to a name (`X = [..](..){..}`). One with no enclosing function (file or class scope) becomes a
    function of its own, named X; one in a body is a Lam of its function (scan.lambdas)."""
    lx = scan.lx
    toks = lx.toks
    scan.lambdas = []
    for q in range(1, len(toks) - 1):
        if toks[q].t == "=" and toks[q + 1].t == "[" and toks[q - 1].k == "id":
            body = lambda_body(lx, q + 1, len(toks))
            if body is None:
                continue
            owner = None
            for f in scan.funcs:
                if f.lo <= q + 1 <= f.hi and (owner is None or f.lo > owner.lo):
                    owner = f
            if owner is None:
                after = lx.match[q + 1] + 1
                scan.funcs.append(Func(toks[q - 1].t, False, toks[q - 1].ln, body[0], body[1], (),
                                       plp=after if after < len(toks) and toks[after].t == "(" else None))
            else:
                scan.lambdas.append(Lam(toks[q - 1].t, q + 1, body[0], body[1], owner))


NOT_DECL = {"return", "throw", "delete", "case", "goto", "else", "new", "co_return", "co_yield", "co_await", "using",
            "typedef", "static_assert", "break", "continue", "do", "sizeof", "struct", "class", "union", "enum",
            "namespace", "template", "operator", "typename", "default", "if", "for", "while", "switch", "catch", "try"}


def decl_value(lx, i, hi):
    """The end of a local declaration that starts at token i and whose initialiser (after `=`, in braces or in
    parentheses) holds a numeric literal, else None. `Type name = init`, `Type name{init}`, `Type name(init)`; a plain
    assignment, a call, a lambda initialiser and a statement that is no declaration give None."""
    toks, match = lx.toks, lx.match
    k = stmt_end(lx, i, hi)
    left = []
    stop = None
    q = i
    while q < k:
        t = toks[q].t
        if t in ("=", "(", "{"):
            stop = q
            break
        if t == "[":
            left.append(q)
            q = match[q] + 1
            continue
        left.append(q)
        q += 1
    if stop is None:
        return None
    if any(toks[x].t in NOT_DECL or toks[x].t in (".", "->") for x in left):
        return None
    core = [x for x in left]
    while core and toks[core[-1]].t == "[":
        core.pop()
    if len(core) < 2 or toks[core[-1]].k != "id":
        return None
    before = toks[core[-2]]
    if before.k == "id":
        pass
    elif before.t in (">", ">>"):
        pass
    elif before.t in ("*", "&", "&&") and len(core) >= 3 and (toks[core[-3]].k == "id" or toks[core[-3]].t in (">", ">>")):
        pass
    else:
        return None
    if toks[stop].t == "=":
        a, b, end = stop + 1, k, k
        if a < k and toks[a].t == "[":
            return None
    else:
        close = match[stop]
        if close + 1 != k:
            return None
        a, b, end = stop + 1, close, close + 1
    if not has_number(lx, a, b):
        return None
    return end


def asserting_helpers(scans):
    """({file: names visible in it}, {file: {id(function): names of its asserting lambdas}}, {file: {introducer token:
    lambda name}}). A function defined in a .cpp is visible in its own file only, unless a header declares or defines the
    name (then it is global). A lambda is visible in the function that defines it. A helper asserts, or calls a helper
    (closure over calls)."""
    global_names = set()
    for s in scans:
        if s.path.endswith(".h"):
            global_names |= s.declared | {f.name for f in s.funcs if not f.is_case}

    def node(path, name):
        return ("*", name) if name in global_names else (path, name)

    direct, calls = set(), collections.defaultdict(set)
    lam_node = {}
    for s in scans:
        toks = s.lx.toks
        owned = collections.defaultdict(dict)
        for L in s.lambdas:
            lam_node[(s.path, L.br)] = ((s.path, "lambda", L.lo), L.name)
            owned[id(L.owner)][L.name] = lam_node[(s.path, L.br)]

        def collect(me, f, lo, hi, s=s, toks=toks, owned=owned):
            calls[me]
            for q in range(lo, hi):
                t = toks[q]
                if t.k == "id" and q + 1 < len(toks) and toks[q + 1].t == "(":
                    if ASSERT_NAME.match(t.t):
                        direct.add(me)
                    else:
                        calls[me].add(owned[id(f)].get(t.t) or node(s.path, t.t))

        for f in s.funcs:
            if f.is_case or f.name.startswith("operator"):
                continue
            collect(node(s.path, f.name), f, f.lo, f.hi)
        for L in s.lambdas:
            collect(lam_node[(s.path, L.br)], L.owner, L.lo, L.hi)
    helpers = set(direct)
    changed = True
    while changed:
        changed = False
        for me, called in calls.items():
            if me not in helpers and called & helpers:
                helpers.add(me)
                changed = True
    visible, local, starts = {}, {}, {}
    for s in scans:
        visible[s.path] = {n for (scope, n) in helpers if scope == s.path or scope == "*"}
        local[s.path] = collections.defaultdict(set)
        starts[s.path] = {}
        for L in s.lambdas:
            if lam_node[(s.path, L.br)] in helpers:
                local[s.path][id(L.owner)].add(L.name)
                starts[s.path][L.br] = L.name
    return visible, local, starts


def loop_item(lx, i):
    """The text of the `for` whose keyword is token i when its header holds a numeric literal in a range-based list,
    or in the init or the condition of a classic for; else None."""
    toks, match = lx.toks, lx.match
    lp = i + 1
    rp = match[lp]
    parts, cur, colon = [], [lp + 1], None
    q = lp + 1
    while q < rp:
        t = toks[q].t
        if t in OPENERS:
            q = match[q] + 1
            continue
        if t == ";":
            parts.append((cur[0], q))
            cur = [q + 1]
        elif t == ":" and colon is None:
            colon = q
        q += 1
    parts.append((cur[0], rp))
    if len(parts) > 1:
        hit = any(has_number(lx, a, b) for a, b in parts[:2])
    elif colon is not None:
        hit = has_number(lx, colon + 1, rp) or toks[colon + 1].t == "{"
    else:
        hit = False
    return render(lx, i, rp + 1, True) if hit else None


STATEMENT_HEADS = ("if", "while", "switch", "for", "catch")
WRAPPER_SKIP = NOT_DECL | {"if", "while", "for", "switch", "catch", "SUBCASE"}


def wraps_assertion(lx, lp):
    """True when an assertion macro is called anywhere inside the parentheses whose `(` is token lp."""
    toks = lx.toks
    return any(toks[q].k == "id" and ASSERT_NAME.match(toks[q].t) and toks[q + 1].t == "(" for q in range(lp + 1, lx.match[lp]))


def number_statements(lx, lo, hi, covered):
    """(start, end) token ranges of the statements of lo..hi that hold a numeric literal outside the `covered` token
    indices and outside the nested braced bodies (lambdas, local types), which are statements of their own: an
    assignment, a call, a return, a condition (the header of an if / while / switch / for), an expression, a `case`
    label. A statement ends at its `;`."""
    toks, match = lx.toks, lx.match
    found = []

    def free(a, b, nested):
        return any(toks[q].k == "num" and q not in covered and not any(x <= q < y for x, y in nested) for q in range(a, b))

    def inner(a, b):
        """Nested braced bodies with statements in a..b (found at any depth of the parentheses)."""
        nested = []
        q = a
        while q < b:
            if toks[q].t == "{" and any(toks[x].t == ";" for x in range(q + 1, match[q])):
                nested.append((q, match[q] + 1))
                walk(q + 1, match[q])
                q = match[q] + 1
            else:
                q += 1
        return nested

    def walk(a, b):
        i = a
        while i < b:
            t = toks[i].t
            if t in (";", "{", "}", "else", "do", "try"):
                i += 1
                continue
            s = i
            if t in STATEMENT_HEADS and i + 1 < b and toks[i + 1].t in ("(", "constexpr"):
                lp = i + 1 + (toks[i + 1].t == "constexpr")
                e = match[lp] + 1 if lp < b and toks[lp].t == "(" else stmt_end(lx, i, b)
            elif t in ("case", "default"):
                e = i + 1
                while e < b and toks[e].t != ":":
                    e = match[e] + 1 if toks[e].t in OPENERS else e + 1
                nxt = e + 1
                if free(s, e, []):
                    found.append((s, e))
                i = nxt
                continue
            else:
                e = stmt_end(lx, i, b)
            nested = inner(s, e)
            if free(s, e, nested):
                found.append((s, e))
            i = e + 1 if e < b and toks[e].t == ";" else max(e, i + 1)

    walk(lo, hi)
    return found


def lambda_introducers(lx, lo, hi):
    """(introducer token, index of the `(` of its parameter list or None) of every lambda in lo..hi."""
    toks = lx.toks
    out = []
    for q in range(lo, hi):
        if toks[q].t != "[" or lambda_body(lx, q, hi) is None:
            continue
        prev = toks[q - 1] if q > lo else None
        if prev is not None and ((prev.k == "id" and prev.t not in ("return", "co_return", "throw")) or prev.t in (")", "]") or prev.k in ("num", "str", "chr")):
            continue
        after = lx.match[q] + 1
        out.append((q, after if after < hi and toks[after].t == "(" else None))
    return out


def scan_functions(scan):
    """The names of the functions defined or declared under tests/ (set by build_register on every scan; the file's own
    when a scan is read alone)."""
    names = getattr(scan, "all_functions", None)
    if names is None:
        names = {f.name for f in scan.funcs if not f.is_case} | scan.declared
    return names


def call_start(lx, i, lo):
    """The first token of a call whose name is token i: the receiver chain of a member call (`x.f(..)`, `Foo{}.f(..)`,
    `a.b().f(..)`, `p->f(..)`) included."""
    toks, match = lx.toks, lx.match
    j = i
    while j - 1 >= lo and toks[j - 1].t in (".", "->"):
        j -= 1
        if j - 1 >= lo and toks[j - 1].t in CLOSERS:
            j = match[j - 1]
            if toks[j].t == "(" and j - 1 >= lo and toks[j - 1].k == "id":
                j -= 1
            elif toks[j].t == "{" and j - 1 >= lo and toks[j - 1].k == "id":
                j -= 1
        elif j - 1 >= lo and toks[j - 1].k == "id":
            j -= 1
        else:
            j += 1
            break
    return j


def walk_body(scan, lo, hi, helpers, macros=frozenset(), lam_starts=None):
    """Items (pos, kind, text) of one body in source order; also counts per macro name and subcases. The items include
    the number lines (`number`): every statement with a numeric literal that no other line records, with the prefix of
    the named lambdas it is in; the defaults of the lambdas of the body (`default`)."""
    lx = scan.lx
    toks, match = lx.toks, lx.match
    items = []
    covered = set()
    macro_counts = collections.Counter()
    subcases = 0
    sub = []                 # (end index, name): subcases, asserting lambdas, arguments of a function-like macro
    ostack = []
    i = lo
    while i < hi:
        while sub and i >= sub[-1][0]:
            sub.pop()
        t = toks[i]
        if t.k == "p":
            if lam_starts and t.t == "[" and i in lam_starts:
                body = lambda_body(lx, i, hi)
                if body is not None:
                    sub.append((body[1], lam_starts[i]))
            if t.t in OPENERS:
                ostack.append(t.t)
            elif t.t in CLOSERS and ostack:
                ostack.pop()
            i += 1
            continue
        if t.k != "id":
            i += 1
            continue
        prefix = "[" + "/".join(n for _, n in sub) + "] " if sub else ""
        nxt = toks[i + 1] if i + 1 < len(toks) else None
        call = nxt is not None and nxt.t == "("
        if t.t == "SUBCASE" and call:
            lp = i + 1
            rp = match[lp]
            strs = [toks[q] for q in range(lp + 1, rp)]
            name = collapse("".join(decode_string(x.t) for x in strs)) if strs and all(x.k == "str" for x in strs) else render(lx, lp + 1, rp)
            if rp + 1 >= hi or toks[rp + 1].t != "{":
                raise ReadError(scan.path, t.ln, "SUBCASE without a braced body")
            sub.append((match[rp + 1], name))
            subcases += 1
        elif call and ASSERT_NAME.match(t.t):
            items.append((i, "assert", prefix + render(lx, i, match[i + 1] + 1)))
            covered.update(range(i, match[i + 1] + 1))
            macro_counts[t.t] += 1
        elif call and t.t in helpers:
            first = call_start(lx, i, lo)
            items.append((i, "call", prefix + render(lx, first, match[i + 1] + 1)))
            covered.update(range(first, match[i + 1] + 1))
        elif call and t.t in macros:
            sub.append((match[i + 1], "macro " + t.t))
        elif call and t.t not in WRAPPER_SKIP and (i == lo or toks[i - 1].t not in (".", "->", "::"))                 and t.t not in scan_functions(scan) and wraps_assertion(lx, i + 1):
            sub.append((match[i + 1], "macro " + t.t))
        elif t.t == "for" and call:
            text = loop_item(lx, i)
            if text is not None:
                items.append((i, "loop", prefix + text))
                covered.update(range(i, match[i + 1] + 1))
        else:
            prev = toks[i - 1].t if i > lo else "{"
            if prev in ("{", "}", ";") and (not ostack or ostack[-1] == "{") and t.t not in NOT_DECL:
                end = decl_value(lx, i, hi)
                if end is not None:
                    items.append((i, "value", prefix + render(lx, i, end, True)))
                    covered.update(range(i, end))
        i += 1
    lams = sorted(scan.lambdas, key=lambda L: L.lo)
    introducers = lambda_introducers(lx, lo, hi)
    for q, lp in introducers:
        if lp is not None and has_default(lx, lp):
            covered.update(range(lp, match[lp] + 1))
    for a, b in number_statements(lx, lo, hi, covered):
        names = [L.name for L in lams if L.lo <= a < L.hi]
        items.append((a, "number", ("[" + "/".join(names) + "] " if names else "") + render(lx, a, b, True)))
    bound = {L.br: L.name for L in scan.lambdas}
    for q, lp in introducers:
        if lp is not None and has_default(lx, lp):
            names = [L.name for L in lams if L.lo <= q < L.hi]
            items.append((q, "default", ("[" + "/".join(names) + "] " if names else "") + "lambda " + (bound.get(q, "") + " " if q in bound else "")
                          + "defaults of " + render(lx, lp, match[lp] + 1)))
    return items, macro_counts, subcases


# ---------------------------------------------------------------------------------------------------------------
# The register model
# ---------------------------------------------------------------------------------------------------------------

class Block:
    """A [file] block (name None) or a [case] block."""

    def __init__(self, file, name=None, markers=(), lines=None):
        self.file, self.name = file, name
        self.markers = list(markers)
        self.lines = list(lines or [])      # (kind, text)

    def key(self):
        return (self.file, self.name)


class Register:
    def __init__(self, blocks=None):
        self.blocks = list(blocks or [])


def read_text(path, shown=None):
    try:
        data = Path(path).read_bytes().decode("utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        raise ReadError(shown or str(path), 0, f"cannot read: {exc}")
    return data.replace("\r\n", "\n").replace("\r", "\n")


def cross_check(scan, found_macros, n_cases, n_subcases):
    clean = scan.lx.clean
    plain = collections.Counter(m.group() for m in ASSERT_WORD.finditer(clean))
    problems = []
    if plain != found_macros:
        diff = {k: (found_macros.get(k, 0), plain.get(k, 0)) for k in set(plain) | set(found_macros)
                if plain.get(k, 0) != found_macros.get(k, 0)}
        problems.append("assertion macros read vs found by plain search " + ", ".join(f"{k} {a} vs {b}" for k, (a, b) in sorted(diff.items())))
    for word, found in (("TEST_CASE", n_cases), ("SUBCASE", n_subcases)):
        plain_n = len(re.findall(r"(?<![A-Za-z0-9_])" + word + r"(?![A-Za-z0-9_])", clean))
        if plain_n != found:
            problems.append(f"{word} read {found} vs plain search {plain_n}")
    if problems:
        raise ReadError(scan.path, 1, "cross-count differs: " + "; ".join(problems))


def cpp_blocks(scan, helpers, macros=frozenset(), lam_local=None, lam_starts=None):
    """Blocks of one C++ file: its [file] block then its cases in source order; also the per-macro counts."""
    lx = scan.lx
    lam_local = lam_local if lam_local is not None else {}
    found = collections.Counter()
    n_cases = n_subcases = 0
    funcs = sorted(scan.funcs, key=lambda f: f.lo)

    def owner(pos):
        for f in funcs:
            if f.lo <= pos <= f.hi:
                return f
        return None

    file_items = [(pos, 1, "value", text) for pos, text in scan.values]
    file_items += [(pos, 1, "default", text) for pos, text in scan.defaults]
    case_items = {}
    for f in funcs:
        visible = helpers | lam_local.get(id(f), set())
        items, macs, subs = walk_body(scan, f.lo, f.hi, visible, macros, lam_starts)
        found.update(macs)
        n_subcases += subs
        if f.is_case:
            n_cases += 1
            case_items[id(f)] = [(pos, 1, kind, text) for pos, kind, text in items]
        else:
            extra = []
            if f.plp is not None and has_default(lx, f.plp):
                extra.append((f.plp, "default", "defaults of " + render(lx, f.plp, lx.match[f.plp] + 1, True)))
            if f.plp is not None and has_number(lx, lx.match[f.plp] + 1, f.lo - 1):
                extra.append((lx.match[f.plp], "number", "after the parameters: " + render(lx, lx.match[f.plp] + 1, f.lo - 1, True)))
            keep = ("value", "loop", "number", "default")
            file_items += [(pos, 1, kind, f"{f.name}() :: {text}") for pos, kind, text in extra + items
                           if f.name in helpers or kind in keep]
    for pos, ln, text in lx.conds:
        f = owner(pos)
        if f is None or not (f.is_case or f.name in helpers):
            file_items.append((pos, 0, "conditional", text))
        elif f.is_case:
            case_items[id(f)].append((pos, 0, "conditional", text))
        else:
            file_items.append((pos, 0, "conditional", f"{f.name}() :: {text}"))
    cross_check(scan, found, n_cases, n_subcases)
    blocks = [Block(scan.path, None, (), [(k, t) for _, _, k, t in sorted(file_items, key=lambda x: (x[0], x[1]))])]
    for f in funcs:
        if f.is_case:
            lines = [(k, t) for _, _, k, t in sorted(case_items[id(f)], key=lambda x: (x[0], x[1]))]
            blocks.append(Block(scan.path, f.case_name, f.markers, lines))
    return blocks


# ---------------------------------------------------------------------------------------------------------------
# Python tests
# ---------------------------------------------------------------------------------------------------------------

DEFS = (ast.FunctionDef, ast.AsyncFunctionDef)
TRYS = tuple({ast.Try, getattr(ast, "TryStar", ast.Try)})
NUMBER_TYPES = (int, float, complex)


def _is_number(x):
    return isinstance(x, ast.Constant) and isinstance(x.value, NUMBER_TYPES) and not isinstance(x.value, bool)


def _has_number(node):
    return any(_is_number(n) for n in ast.walk(node))


def _is_number_literal(node):
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
        node = node.operand
    return _is_number(node)


def _assign_value(stmt):
    if isinstance(stmt, ast.Assign):
        return stmt.targets, stmt.value
    if isinstance(stmt, ast.AnnAssign) and stmt.value is not None:
        return [stmt.target], stmt.value
    return None, None


def _marker_of(dec):
    """A decorator as written, whatever its name: the last part of the name and, for a call, its arguments."""
    base = ast.unparse(dec.func if isinstance(dec, ast.Call) else dec).split(".")[-1]
    if isinstance(dec, ast.Call):
        args = [ast.unparse(a) for a in dec.args]
        args += [f"{k.arg}={ast.unparse(k.value)}" if k.arg else "**" + ast.unparse(k.value) for k in dec.keywords]
        return f"{base}(" + ", ".join(args) + ")"
    return base


def _markers_of(node):
    return [_marker_of(d) for d in node.decorator_list]


def _self_call(node):
    f = node.func
    return f.attr if isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name) and f.value.id == "self" else None


def _is_assert_call(node):
    """The assert*/fail method a call names, on any plain name (self, a test case handed in)."""
    if not isinstance(node, ast.Call):
        return None
    f = node.func
    a = f.attr if isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name) else None
    return a if a and (a.startswith("assert") or a == "fail") else None


def _skip_node(n):
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "skipTest":
        return True
    if isinstance(n, ast.Raise) and n.exc is not None:
        e = n.exc.func if isinstance(n.exc, ast.Call) else n.exc
        return (e.attr if isinstance(e, ast.Attribute) else getattr(e, "id", "")) == "SkipTest"
    return False


def _called_names(fn):
    out = set()
    for n in ast.walk(fn):
        if isinstance(n, ast.Call):
            s = _self_call(n)
            if s:
                out.add(s)
            elif isinstance(n.func, ast.Name):
                out.add(n.func.id)
    return out


def _asserts_directly(fn):
    return any(isinstance(n, ast.Assert) or _is_assert_call(n) for n in ast.walk(fn))


SET_UPS = {"setUp", "setUpClass", "tearDown", "tearDownClass", "asyncSetUp", "asyncTearDown"}
MODULE_HOOKS = {"setUpModule", "tearDownModule", "load_tests"}
TESTCASE_NAMES = {n for n in dir(unittest.TestCase) if n.startswith(("assert", "fail"))}
RAISES_GUARDS = ("assertRaises", "assertWarns", "assertLogs", "assertNoLogs")
BROAD_EXCEPTIONS = {"AssertionError", "Exception", "BaseException"}


def _binds_lambda(n):
    """(names, lambda) of `name = lambda ...: ...` (also several names), else None."""
    targets, value = _assign_value(n)
    if isinstance(value, ast.Lambda) and targets and all(isinstance(t, ast.Name) for t in targets):
        return [t.id for t in targets], value
    return None


def _broad_handler(h):
    """An except clause that can swallow an AssertionError (bare, Exception, BaseException, AssertionError) and does not
    re-raise."""
    def broad(t):
        if t is None:
            return True
        if isinstance(t, ast.Tuple):
            return any(broad(e) for e in t.elts)
        return (t.attr if isinstance(t, ast.Attribute) else getattr(t, "id", "")) in BROAD_EXCEPTIONS
    return broad(h.type) and not any(isinstance(x, ast.Raise) for x in ast.walk(h))


def _target_names(t):
    if isinstance(t, (ast.Tuple, ast.List)):
        for e in t.elts:
            yield from _target_names(e)
    elif isinstance(t, ast.Starred):
        yield from _target_names(t.value)
    else:
        yield t


def _python_neutralisers(tree, test_classes):
    """(line, column, text) of what can switch the tests off from outside a test: the module hooks (setUpModule,
    tearDownModule, load_tests), an assignment to or deletion of an assert*/fail* name or of a test class or of an
    attribute of one, a call that hands a TestCase assertion's name to setattr / delattr / patch."""
    out = []

    def flag(n, scope, what):
        out.append((n.lineno, n.col_offset, f"{scope}{what}: " + collapse(ast.unparse(n))[:160]))

    def bad_target(t, in_function):
        if isinstance(t, ast.Attribute):
            base = t.value.id if isinstance(t.value, ast.Name) else ""
            return t.attr.startswith(("assert", "fail")) or t.attr in MODULE_HOOKS or base in test_classes
        if isinstance(t, ast.Name):
            if t.id in test_classes or t.id in MODULE_HOOKS:
                return True
            return t.id.startswith(("assert", "fail")) and (not in_function or t.id in TESTCASE_NAMES)
        if isinstance(t, ast.Subscript):
            k = t.slice
            return isinstance(k, ast.Constant) and isinstance(k.value, str) and k.value.startswith(("assert", "fail"))
        return False

    def visit(node, scope, in_function):
        for n in ast.iter_child_nodes(node):
            sc, inf = scope, in_function
            if isinstance(n, DEFS):
                if n.name in MODULE_HOOKS and node is tree:
                    flag(n, scope, "module hook " + n.name)
                sc, inf = f"{scope}{n.name}() :: ", True
            elif isinstance(n, ast.ClassDef):
                sc = f"{scope}{n.name} :: "
            if isinstance(n, (ast.Assign, ast.AugAssign, ast.AnnAssign, ast.Delete, ast.NamedExpr)):
                targets = n.targets if isinstance(n, (ast.Assign, ast.Delete)) else [n.target]
                if any(bad_target(x, in_function) for t in targets for x in _target_names(t)):
                    flag(n, scope, "delete of a name the tests rely on" if isinstance(n, ast.Delete) else "assignment to a name the tests rely on")
            elif isinstance(n, ast.Call) and not _is_assert_call(n):
                strings = [a.value for a in n.args[1:] if isinstance(a, ast.Constant) and isinstance(a.value, str)]
                if any(x in TESTCASE_NAMES for x in strings):
                    flag(n, scope, "call naming a TestCase assertion")
            visit(n, sc, inf)

    visit(tree, "", False)
    return out


def python_blocks(path, src):
    try:
        tree = ast.parse(src, filename=path)
    except SyntaxError as exc:
        raise ReadError(path, exc.lineno or 0, f"cannot parse: {exc.msg}")
    file_lines = []
    cases = []
    classes = [n for n in tree.body if isinstance(n, ast.ClassDef)]
    by_name = {c.name: c for c in classes}
    funcs = [n for n in tree.body if isinstance(n, DEFS)]
    test_classes = python_test_classes(tree)

    def is_test(cls, m):
        return cls.name in test_classes and m.name.startswith("test")

    # helpers: methods that are no tests, module-level functions and lambdas bound to a module-level or class-level
    # name; asserting directly or through a helper they call
    defs = [(m.name, m) for c in classes for m in c.body if isinstance(m, DEFS) and not is_test(c, m)]
    defs += [(f.name, f) for f in funcs]
    for body in [tree.body] + [c.body for c in classes]:
        for n in body:
            bound = _binds_lambda(n)
            if bound:
                defs += [(name, bound[1]) for name in bound[0]]
    asserting = {name for name, m in defs if _asserts_directly(m)}
    changed = True
    while changed:
        changed = False
        for name, m in defs:
            if name not in asserting and _called_names(m) & asserting:
                asserting.add(name)
                changed = True

    def class_markers(cls, seen=()):
        out = ["class:" + m for m in _markers_of(cls)]
        for b in cls.bases:
            base = by_name.get(ast.unparse(b))
            if base is not None and base.name not in seen:
                out += class_markers(base, seen + (cls.name,))
        return out

    # the module level: what is neither a function nor a class
    module_roots = [n for n in tree.body if not isinstance(n, DEFS) and not isinstance(n, ast.ClassDef)]
    file_lines += _python_lines(module_roots, asserting, loose_values=True)
    file_lines += [("conditional", "python " + t) for _, _, t in sorted(_python_neutralisers(tree, test_classes))]

    for node in tree.body:
        if isinstance(node, ast.ClassDef):
            shell = ast.ClassDef(name=node.name, bases=node.bases, keywords=node.keywords, body=[], decorator_list=node.decorator_list)
            ast.copy_location(shell, node)
            roots = [shell] + [m for m in node.body if not isinstance(m, DEFS)]
            file_lines += [(k, f"{node.name} :: {t}") for k, t in _python_lines(roots, asserting, loose_values=True)]
            cmarks = class_markers(node)
            for m in node.body:
                if not isinstance(m, DEFS):
                    continue
                if is_test(node, m):
                    lines = _python_lines([m], asserting)
                    markers = _markers_of(m) + cmarks + (["skipTest"] if any(k == "skip" for k, _ in lines) else [])
                    cases.append((m.lineno, Block(path, f"{node.name}.{m.name}", markers, lines)))
                else:
                    file_lines += [(k, f"{node.name}.{m.name}() :: {t}") for k, t in _python_lines([m], asserting)]
        elif isinstance(node, DEFS):
            file_lines += [(k, f"{node.name}() :: {t}") for k, t in _python_lines([node], asserting)]
    blocks = [Block(path, None, (), file_lines)]
    blocks += [b for _, b in sorted(cases, key=lambda x: x[0])]
    return blocks


def python_test_classes(tree):
    """Names of the classes of the module that derive (through classes of the module) from a TestCase."""
    classes = [n for n in tree.body if isinstance(n, ast.ClassDef)]
    test_classes = set()
    changed = True
    while changed:
        changed = False
        for c in classes:
            if c.name not in test_classes and any(ast.unparse(b).endswith("TestCase") or ast.unparse(b) in test_classes for b in c.bases):
                test_classes.add(c.name)
                changed = True
    return test_classes


def _header_parts(n):
    """(label, expression nodes) of what a statement holds itself: the whole of a simple statement, only the header of a
    compound one (its body is made of statements of their own); (None, []) for a node that is no statement."""
    if isinstance(n, ast.If):
        return "if", [n.test]
    if isinstance(n, ast.While):
        return "while", [n.test]
    if isinstance(n, (ast.For, ast.AsyncFor)):
        return "for", [n.target, n.iter]
    if isinstance(n, (ast.With, ast.AsyncWith)):
        return "with", [x for it in n.items for x in (it.context_expr, it.optional_vars) if x is not None]
    if isinstance(n, TRYS):
        return "try", []
    if isinstance(n, ast.Match):
        return "match", [n.subject]
    if isinstance(n, ast.match_case):
        return "case", [n.pattern] + ([n.guard] if n.guard is not None else [])
    if isinstance(n, DEFS):
        return "def", list(n.decorator_list)
    if isinstance(n, ast.ClassDef):
        return "class", list(n.decorator_list) + list(n.bases) + [k.value for k in n.keywords]
    if isinstance(n, ast.stmt):
        return "", [n]
    return None, []


def _header_text(n, label):
    if label == "if":
        return "if " + collapse(ast.unparse(n.test))
    if label == "while":
        return "while " + collapse(ast.unparse(n.test))
    if label == "for":
        return "for " + collapse(ast.unparse(n.target)) + " in " + collapse(ast.unparse(n.iter))
    if label == "with":
        return "with " + ", ".join(collapse(ast.unparse(it)) for it in n.items)
    if label == "match":
        return "match " + collapse(ast.unparse(n.subject))
    if label == "case":
        return "case " + collapse(ast.unparse(n.pattern)) + (" if " + collapse(ast.unparse(n.guard)) if n.guard is not None else "")
    if label == "def":
        return "".join("@" + collapse(ast.unparse(d)) + " " for d in n.decorator_list) + f"def {n.name}"
    if label == "class":
        return f"class {n.name}(" + ", ".join(collapse(ast.unparse(x)) for x in list(n.bases) + [k.value for k in n.keywords]) + ")"
    return collapse(ast.unparse(n))


def _python_lines(roots, asserting, loose_values=False):
    """Lines (kind, text) of the statements under `roots` (a test, a helper, a set-up, any function, or the loose
    statements of a module or a class body): assertions, calls of asserting helpers (also functions and lambdas bound to a
    name inside), skips, the bodies of `with self.assertRaises(...)` blocks (`guarded`), a try/except that can swallow an
    assertion (`conditional`), the defaults of every function and lambda (`default`, the whole parameter list), a `for`
    header with a numeric literal (`loop`), a single-literal assignment (`value`; at module and class level any
    assignment with a number) and every other statement with a numeric literal (`number`)."""
    nodes = []
    for r in roots:
        nodes += list(ast.walk(r))
    names = set(asserting)
    changed = True
    while changed:
        changed = False
        for n in nodes:
            bound = _binds_lambda(n)
            if isinstance(n, DEFS) and n.name not in names and not any(n is r for r in roots) and (_asserts_directly(n) or _called_names(n) & names):
                names.add(n.name)
                changed = True
            elif bound and not set(bound[0]) <= names and (_asserts_directly(bound[1]) or _called_names(bound[1]) & names):
                names.update(bound[0])
                changed = True
    items = []
    covered = set()

    def cover(n):
        covered.update(id(d) for d in ast.walk(n))

    def is_helper_call(n):
        return _self_call(n) in names or (isinstance(n.func, ast.Name) and n.func.id in names)

    def asserts_inside(stmts):
        return any(isinstance(x, ast.Assert) or (isinstance(x, ast.Call) and (_is_assert_call(x) or is_helper_call(x)))
                   for s_ in stmts for x in ast.walk(s_))

    for n in nodes:
        if isinstance(n, ast.Assert):
            items.append((n.lineno, n.col_offset, "assert", collapse(ast.unparse(n))))
            cover(n)
        elif _skip_node(n):
            items.append((n.lineno, n.col_offset, "skip", collapse(ast.unparse(n))))
            cover(n)
        elif isinstance(n, ast.Call):
            if _is_assert_call(n):
                items.append((n.lineno, n.col_offset, "assert", collapse(ast.unparse(n))))
                cover(n)
            elif is_helper_call(n):
                items.append((n.lineno, n.col_offset, "call", collapse(ast.unparse(n))))
                cover(n)
        elif isinstance(n, (ast.With, ast.AsyncWith)):
            for it in n.items:
                c = it.context_expr
                if isinstance(c, ast.Call) and (_is_assert_call(c) or "").startswith(RAISES_GUARDS):
                    for stmt in n.body:
                        if not asserts_inside([stmt]):
                            items.append((stmt.lineno, stmt.col_offset, "guarded", collapse(ast.unparse(stmt))))
                            cover(stmt)
                    break
            for it in n.items:
                c = it.context_expr
                if isinstance(c, ast.Call) and (c.func.attr if isinstance(c.func, ast.Attribute) else getattr(c.func, "id", "")) == "suppress" \
                        and any((isinstance(x, ast.Name) and x.id in BROAD_EXCEPTIONS) or (isinstance(x, ast.Attribute) and x.attr in BROAD_EXCEPTIONS) for x in ast.walk(c)) \
                        and asserts_inside(n.body):
                    items.append((n.lineno, n.col_offset, "conditional", "try/except round asserts"))
        elif isinstance(n, TRYS):
            if any(_broad_handler(h) for h in n.handlers) and asserts_inside(n.body):
                items.append((n.lineno, n.col_offset, "conditional", "try/except round asserts"))
    for n in nodes:
        if isinstance(n, (*DEFS, ast.Lambda)) and any(d is not None for d in n.args.defaults + n.args.kw_defaults):
            what = "lambda" if isinstance(n, ast.Lambda) else n.name
            items.append((n.lineno, n.col_offset, "default", f"defaults of {what}({collapse(ast.unparse(n.args))})"))
    for n in nodes:
        label, parts = _header_parts(n)
        if label is None:
            continue
        display = label == "for" and isinstance(n.iter, (ast.Tuple, ast.List, ast.Set, ast.Dict))
        if not display and not any(_is_number(x) and id(x) not in covered for p in parts for x in ast.walk(p)):
            continue
        targets, value = _assign_value(n)
        if label == "for":
            items.append((n.lineno, n.col_offset, "loop", _header_text(n, label)))
        elif label == "" and value is not None and id(value) not in covered and (
                (loose_values and _has_number(value)) or (_is_number_literal(value) and all(isinstance(t, ast.Name) for t in targets))):
            items.append((n.lineno, n.col_offset, "value", collapse(", ".join(ast.unparse(t) for t in targets) + " = " + ast.unparse(value))))
        else:
            items.append((n.lineno, n.col_offset, "number", _header_text(n, label)))
    items.sort(key=lambda x: (x[0], x[1], x[2]))
    return [(k, t) for _, _, k, t in items]


# ---------------------------------------------------------------------------------------------------------------
# Building, writing, reading the register
# ---------------------------------------------------------------------------------------------------------------

def test_files(root):
    tests = Path(root) / "tests"
    if not tests.is_dir():
        raise ReadError(str(tests), 0, "no tests folder")
    cpp = sorted(p for p in tests.iterdir() if p.is_file() and p.suffix in (".cpp", ".h"))
    py = sorted(p for p in tests.iterdir() if p.is_file() and p.name.startswith("test_") and p.suffix == ".py")
    return cpp, py


BUILD_PATH = "tests/CMakeLists.txt"
BUILD_TARGET = "lidar_odometry_tests"
PANEL_TARGET = "gui_panel_tests"  # a program of its own: its tests need ImGui, which the first one must not have


def built_files(root):
    """The test sources listed in the add_executable(lidar_odometry_tests ...) of tests/CMakeLists.txt, in order; None
    when the file is absent. A name that is no plain file name (a variable, a generator expression) is an error."""
    path = Path(root) / BUILD_PATH
    if not path.is_file():
        return None
    text = read_text(path, BUILD_PATH)
    text = re.sub(r"#[^\n]*", "", text)
    m = re.search(r"add_executable\s*\(\s*" + BUILD_TARGET + r"\b([^)]*)\)", text)
    if not m:
        raise ReadError(BUILD_PATH, 0, f"no add_executable({BUILD_TARGET} ...) source list found")
    names = m.group(1).split()
    for n in names:
        if not re.fullmatch(r"[A-Za-z0-9_./+-]+", n):
            raise ReadError(BUILD_PATH, 0, f"cannot read the source list: {n!r} is no plain file name")
    panel = re.search(r"add_executable\s*\(\s*" + PANEL_TARGET + r"\b([^)]*)\)", text)
    # its sources outside tests/ (${GUI}/...) are the program's code, not tests
    return names + [f"{PANEL_TARGET}: {n}" for n in (panel.group(1).split() if panel else []) if not n.startswith("${")]


def build_register(root):
    root = Path(root)
    cpp, py = test_files(root)
    scans = []
    for p in cpp:
        rel = p.relative_to(root).as_posix()
        scans.append(scan_cpp(rel, read_text(p, rel)))
    helpers, lam_local, lam_starts = asserting_helpers(scans)
    macros = set()
    every_function = set()
    for s in scans:
        macros |= s.lx.macros
        every_function |= {f.name for f in s.funcs if not f.is_case} | s.declared
    for s in scans:
        s.all_functions = every_function
    per_file = {}
    for s in scans:
        per_file[s.path] = cpp_blocks(s, helpers[s.path], macros, lam_local[s.path], lam_starts[s.path])
    for p in py:
        rel = p.relative_to(root).as_posix()
        per_file[rel] = python_blocks(rel, read_text(p, rel))
    built = built_files(root)
    if built is not None:
        listed = {Path(n.split(": ")[-1]).name for n in built}
        for s in scans:
            name = Path(s.path).name
            if s.path.endswith(".cpp") and any(f.is_case for f in s.funcs) and name not in listed:
                raise ReadError(BUILD_PATH, 0, f"{s.path} has test cases but is not in the {BUILD_TARGET} source list, nor in {PANEL_TARGET}'s")
        per_file[BUILD_PATH] = [Block(BUILD_PATH, None, (), [("built", n) for n in built])]
    blocks = []
    for path in sorted(per_file):
        blocks += per_file[path]
    return Register(blocks)


def macro_of(text):
    t = re.sub(r"^\[[^\]]*\] ", "", text)
    t = re.sub(r"^[A-Za-z_]\w*\(\) :: ", "", t)
    m = re.match(r"[A-Za-z_]\w*", t)
    return m.group() if m else "?"


def totals(reg):
    cases = [b for b in reg.blocks if b.name is not None and b.file.endswith((".cpp", ".h"))]
    pycases = [b for b in reg.blocks if b.name is not None and b.file.endswith(".py")]
    marker_counts = collections.Counter(m.split("(")[0] for b in cases for m in set(b.markers))
    py_markers = collections.Counter(m.split("(")[0] for b in pycases for m in set(b.markers))
    macros = collections.Counter()
    n_assert = n_helper = n_calls = n_values = n_loops = n_numbers = 0
    for b in reg.blocks:
        if not b.file.endswith((".cpp", ".h")):
            continue
        for k, t in b.lines:
            if k == "assert":
                macros[macro_of(t)] += 1
                n_assert += 1
                if b.name is None:
                    n_helper += 1
            elif k == "call":
                n_calls += 1
            elif k == "value":
                n_values += 1
            elif k == "loop":
                n_loops += 1
            elif k == "number":
                n_numbers += 1
    py_assert = sum(1 for b in pycases for k, _ in b.lines if k == "assert")
    pyfiles = [b for b in reg.blocks if b.file.endswith(".py")]
    py_kinds = collections.Counter(k for b in pyfiles for k, _ in b.lines)
    built = sum(1 for b in reg.blocks if b.name is None and b.file == BUILD_PATH for k, _ in b.lines if k == "built")
    return dict(cases=len(cases), markers=marker_counts, assertions=n_assert, helper_assertions=n_helper, macros=macros,
                calls=n_calls, values=n_values, loops=n_loops, numbers=n_numbers, built=built, py_tests=len(pycases),
                py_markers=py_markers, py_assertions=py_assert, py_kinds=py_kinds)


def skip_class(markers):
    """How a case's markers skip it: "always" (skip(), skip(true), a Python skip), "maybe" (a condition the register
    cannot evaluate: skip(<name>), skipIf, skipUnless, skipTest) or None."""
    out = None
    for m in markers:
        text, name = marker_text(m), marker_name(m)
        arg = text[len(name):].strip()
        if name == "skip":
            if arg in ("", "(true)") or arg.startswith(("('", '("', "(reason")):
                kind = "always"          # doctest::skip(), skip(true); unittest.skip("reason")
            else:
                kind = None if arg == "(false)" else "maybe"
        elif name in ("skipIf", "skipUnless", "skipTest"):
            kind = "maybe"
        else:
            continue
        if kind == "always":
            return "always"
        out = out or kind
    return out


def python_runs(root):
    """(runs, skipped always, skipped maybe) of the Python tests as unittest counts them: every test method of a test
    class, also the ones it inherits from a class of its module (a class-level skip reaches each of them)."""
    runs = always = maybe = 0
    _, py = test_files(root)
    for p in py:
        rel = p.relative_to(root).as_posix()
        src = read_text(p, rel)
        try:
            tree = ast.parse(src, filename=rel)
        except SyntaxError as exc:
            raise ReadError(rel, exc.lineno or 0, f"cannot parse: {exc.msg}")
        by_name = {c.name: c for c in tree.body if isinstance(c, ast.ClassDef)}

        def chain(c, seen=()):
            out = [c]
            for b in c.bases:
                base = by_name.get(ast.unparse(b))
                if base is not None and base.name not in seen:
                    out += chain(base, seen + (c.name,))
            return out

        for name in sorted(python_test_classes(tree)):
            classes = chain(by_name[name])
            cmarks = [m for c in classes for m in _markers_of(c)]
            done = set()
            for c in classes:
                for m in c.body:
                    if isinstance(m, DEFS) and m.name.startswith("test") and m.name not in done:
                        done.add(m.name)
                        marks = _markers_of(m) + cmarks + (["skipTest"] if any(_skip_node(n) for n in ast.walk(m)) else [])
                        runs += 1
                        kind = skip_class(marks)
                        always += kind == "always"
                        maybe += kind == "maybe"
    return runs, always, maybe


def executed_counts(root):
    """What a complete run must report: the C++ cases (doctest's `test cases: N | .. | S skipped`: N + S), the C++ cases
    skipped always (S at least) and those skipped by a condition the register cannot evaluate (S at most with them);
    the Python tests unittest runs (`Ran N tests`) and their skips (`skipped=K`) in the same way."""
    reg = build_register(root)
    cases = [b for b in reg.blocks if b.name is not None and b.file.endswith((".cpp", ".h"))]
    kinds = [skip_class(b.markers) for b in cases]
    runs, always, maybe = python_runs(Path(root))
    return {"cpp_cases": len(cases), "cpp_skip_always": kinds.count("always"), "cpp_skip_maybe": kinds.count("maybe"),
            "py_runs": runs, "py_skip_always": always, "py_skip_maybe": maybe, "py_blocks": totals(reg)["py_tests"]}


def totals_line(tot):
    mk = ", ".join(f"{n} {m}" for m, n in sorted(tot["markers"].items(), key=lambda x: (x[0] not in ("skip", "should_fail"), x[0])))
    py = f"{tot['py_tests']} python tests"
    if tot["py_markers"]:
        py += " (" + ", ".join(f"{n} {m}" for m, n in sorted(tot["py_markers"].items())) + ")"
    return f"# totals: {tot['cases']} cases" + (f" ({mk})" if mk else "") + f", {tot['assertions']} assertions, {py}"


def render_register(reg):
    tot = totals(reg)
    out = ["# check register of the tests. Written by checks/check_register.py --record; do not edit."]
    out += NOT_SEEN
    out.append(totals_line(tot))
    out.append("# assertions by macro: " + ", ".join(f"{m} {n}" for m, n in sorted(tot["macros"].items()))
               + f"; {tot['helper_assertions']} of them in asserting helpers; {tot['calls']} calls of helpers, {tot['values']} values, {tot['loops']} loop lines, {tot['numbers']} number lines;"
               + f" {tot['built']} built files; {tot['py_assertions']} python assertions")
    out.append("# python lines by kind: " + ", ".join(f"{k} {n}" for k, n in sorted(tot["py_kinds"].items())))
    for b in reg.blocks:
        out.append("")
        if b.name is None:
            out.append(f"[file] {b.file}")
        else:
            out.append(f"[case] {b.file} :: {b.name}")
            out.append("  markers: " + (", ".join(b.markers) if b.markers else "-"))
        for k, t in b.lines:
            out.append(f"  {k}: {t}")
    return "\n".join(out) + "\n"


def split_markers(rest):
    """The markers of a `markers:` line: separated by ', ' outside parentheses and quotes."""
    out, cur, depth, quote = [], "", 0, None
    k = 0
    while k < len(rest):
        ch = rest[k]
        if quote:
            if ch == "\\" and k + 1 < len(rest):
                cur += ch + rest[k + 1]
                k += 2
                continue
            if ch == quote:
                quote = None
        elif ch in "\"'":
            quote = ch
        elif ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
        elif ch == "," and depth == 0 and rest[k + 1:k + 2] == " ":
            out.append(cur.strip())
            cur = ""
            k += 2
            continue
        cur += ch
        k += 1
    out.append(cur.strip())
    return out


def parse_register(text, path=REGISTER_PATH):
    blocks = []
    cur = None
    for n, raw in enumerate(text.split("\n"), 1):
        if not raw.strip() or raw.startswith("#"):
            continue
        if raw.startswith("[file] "):
            cur = Block(raw[7:])
            blocks.append(cur)
        elif raw.startswith("[case] "):
            body = raw[7:]
            if " :: " not in body:
                raise ReadError(path, n, "a [case] line without ' :: '")
            f, name = body.split(" :: ", 1)
            cur = Block(f, name)
            blocks.append(cur)
        elif raw.startswith("  ") and cur is not None:
            kind, sep, rest = raw[2:].partition(": ")
            if not sep:
                kind, rest = raw[2:].rstrip(":"), ""
            if kind == "markers":
                cur.markers = [] if rest == "-" else split_markers(rest)
            else:
                cur.lines.append((kind, rest))
        else:
            raise ReadError(path, n, "cannot read this line of the register")
    return Register(blocks)


# ---------------------------------------------------------------------------------------------------------------
# Comparison (D4)
# ---------------------------------------------------------------------------------------------------------------

ADDITION, CHANGE = "addition", "change"
def lcs_align(a, b):
    n, m = len(a), len(b)
    dp = [[0] * (m + 1) for _ in range(n + 1)]
    for i in range(n - 1, -1, -1):
        ai, row, nxt = a[i], dp[i], dp[i + 1]
        for j in range(m - 1, -1, -1):
            row[j] = nxt[j + 1] + 1 if ai == b[j] else max(nxt[j], row[j + 1])
    i = j = 0
    gaps = []
    go, gn = [], []
    while i < n or j < m:
        if i < n and j < m and a[i] == b[j]:
            if go or gn:
                gaps.append((go, gn))
                go, gn = [], []
            i += 1
            j += 1
        elif j >= m or (i < n and dp[i + 1][j] >= dp[i][j + 1]):
            go.append(a[i])
            i += 1
        else:
            gn.append(b[j])
            j += 1
    if go or gn:
        gaps.append((go, gn))
    return gaps


class Diff:
    def __init__(self, cls, kind, where, old=None, new=None, note=""):
        self.cls, self.kind, self.where, self.old, self.new, self.note = cls, kind, where, old, new, note


def where_of(b):
    return b.file if b.name is None else f"{b.file} :: {b.name}"


def diff_lines(where, old, new, diffs):
    for go, gn in lcs_align(old, new):
        kinds = []
        for k, _ in go + gn:
            if k not in kinds:
                kinds.append(k)
        for kind in kinds:
            o = [x for x in go if x[0] == kind]
            n = [x for x in gn if x[0] == kind]
            noun = {"assert": "assertion"}.get(kind, kind)
            paired = 0 if kind == "conditional" else min(len(o), len(n))
            for (k, ot), (_, nt) in zip(o[:paired], n[:paired]):
                diffs.append(Diff(CHANGE, f"{noun} changed", where, ot, nt))
            for k, ot in o[paired:]:
                diffs.append(Diff(CHANGE, f"{noun} removed", where, ot, None))
            for k, nt in n[paired:]:
                diffs.append(Diff(CHANGE_KINDS.get(kind, ADDITION), f"{noun} added", where, None, nt))


# line kinds whose addition is a change, not a record-me: they can switch a test off
CHANGE_KINDS = {"conditional": CHANGE, "skip": CHANGE}


def count_kinds(b):
    c = collections.Counter(k for k, _ in b.lines)
    return f"{c['assert']} assertions, {c['call']} calls, {c['value']} values, {c['loop']} loops, {c['number']} numbers"


def compare(old, new):
    diffs = []
    old_files = {b.file: b for b in old.blocks if b.name is None}
    new_files = {b.file: b for b in new.blocks if b.name is None}
    for path in sorted(set(old_files) | set(new_files)):
        if path in old_files and path in new_files:
            diff_lines(path, old_files[path].lines, new_files[path].lines, diffs)
        elif path in new_files:
            d = Diff(ADDITION, "file added", path, None, None, count_kinds(new_files[path]))
            d.counts = collections.Counter(k for k, _ in new_files[path].lines)
            diffs.append(d)
        else:
            diffs.append(Diff(CHANGE, "file removed", path, None, None, count_kinds(old_files[path])))
    old_cases = collections.defaultdict(list)
    new_cases = collections.defaultdict(list)
    order = []
    for b in old.blocks:
        if b.name is not None:
            old_cases[b.name].append(b)
    for b in new.blocks:
        if b.name is not None:
            new_cases[b.name].append(b)
            order.append(b.name)
    names = list(dict.fromkeys(order)) + [n for n in dict.fromkeys(b.name for b in old.blocks if b.name is not None) if n not in new_cases]
    for name in names:
        olds, news = list(old_cases.get(name, [])), list(new_cases.get(name, []))
        matched = []
        for nb in list(news):
            for ob in olds:
                if ob.file == nb.file:
                    matched.append((ob, nb))
                    olds.remove(ob)
                    news.remove(nb)
                    break
        if len(olds) == 1 and len(news) == 1 and olds[0].lines == news[0].lines and sorted(olds[0].markers) == sorted(news[0].markers):
            d = Diff(CHANGE, "case moved", where_of(news[0]), None, None, f"from {olds[0].file}")
            diffs.append(d)
            olds, news = [], []
        for ob in olds:
            diffs.append(Diff(CHANGE, "case removed", where_of(ob), None, None, count_kinds(ob)))
        for nb in news:
            d = Diff(ADDITION, "case added", where_of(nb), None, None,
                     ("markers: " + ", ".join(nb.markers) + "; " if nb.markers else "") + count_kinds(nb))
            d.counts = collections.Counter(k for k, _ in nb.lines)
            diffs.append(d)
        for ob, nb in matched:
            where = where_of(nb)
            for m in nb.markers:
                if m not in ob.markers:
                    diffs.append(Diff(CHANGE, "marker added", where, None, m))
            for m in ob.markers:
                if m not in nb.markers:
                    diffs.append(Diff(CHANGE, "marker removed", where, m, None))
            diff_lines(where, ob.lines, nb.lines, diffs)
    return diffs


PLURAL = {"case": "cases", "assertion": "assertions", "call": "calls", "value": "values", "marker": "markers",
          "conditional": "conditionals", "file": "files", "loop": "loops", "skip": "skips", "number": "numbers",
          "default": "defaults", "guarded": "guarded", "built": "built"}


def kind_phrase(kind, n):
    noun, rest = kind.split(" ", 1)
    noun = PLURAL.get(noun, noun) if n != 1 else noun
    return f"{n} {noun} {rest}"


def summarise(diffs):
    if not diffs:
        return "IDENTICAL"
    changes = [d for d in diffs if d.cls == CHANGE]
    adds = [d for d in diffs if d.cls == ADDITION]
    parts = []
    if changes:
        label = collections.Counter()
        for d in changes:
            noun, rest = d.kind.split(" ", 1)
            label[(noun, rest)] += 1
        parts.append(", ".join(kind_phrase(f"{n} {r}", c) for (n, r), c in label.items()))
    if adds:
        added = collections.Counter()
        for d in adds:
            noun, rest = d.kind.split(" ", 1)
            counts = getattr(d, "counts", None)
            if d.kind == "case added":
                added["cases"] += 1
                added["assertions"] += counts["assert"]
                added["calls"] += counts["call"]
                added["values"] += counts["value"]
                added["loops"] += counts["loop"]
                added["numbers"] += counts["number"]
            elif d.kind == "file added":
                added["files"] += 1
                added["values"] += counts["value"]
                added["assertions"] += counts["assert"]
                added["calls"] += counts["call"]
                added["loops"] += counts["loop"]
                added["numbers"] += counts["number"]
                added["built"] += counts["built"]
            else:
                added[PLURAL.get(noun, noun)] += 1
        singular = {v: k for k, v in PLURAL.items()}

        def phrase(k, v):
            return f"+{v} {singular.get(k, k) if v == 1 else k}"

        text = ", ".join(phrase(k, added[k]) for k in ("cases", "files", "assertions", "calls", "values", "loops", "numbers", "built") if added[k])
        parts.append("to record: " + text)
    return "; ".join(parts)


def format_diffs(diffs):
    out = []
    for cls in (CHANGE, ADDITION):
        for d in diffs:
            if d.cls != cls:
                continue
            head = f"{'CHANGE' if cls == CHANGE else 'ADD'} {d.kind}: {d.where}"
            if d.note:
                head += f"  ({d.note})"
            out.append(head)
            if d.old is not None:
                out.append(f"  - {d.old}")
            if d.new is not None:
                out.append(f"  + {d.new}")
    return out


# ---------------------------------------------------------------------------------------------------------------
# Instruments (D7)
# ---------------------------------------------------------------------------------------------------------------

ITEMS = ("known_answer", "smallest_effect", "planted_fault", "valid_for", "guards")
SKIP_MARKERS = {"skip", "skipIf", "skipUnless", "skipTest"}
FAIL_MARKERS = {"should_fail", "expectedFailure"}


def marker_text(m):
    """A marker without its `suite:` / `class:` origin."""
    return re.sub(r"^(?:suite|class):", "", m)


def marker_name(m):
    return marker_text(m).split("(")[0]


def case_index(reg):
    idx = collections.defaultdict(list)
    for b in reg.blocks:
        if b.name is not None:
            idx[b.name].append(b)
    return idx


def check_instruments(root, reg):
    """Returns (faults, rows, instrument names). rows: (instrument, [status per item])."""
    path = Path(root) / INSTRUMENTS_PATH
    try:
        with open(path, "rb") as fh:
            data = tomllib.load(fh)
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise ReadError(INSTRUMENTS_PATH, 0, f"cannot read: {exc}")
    idx = case_index(reg)
    faults, rows = [], []
    for inst, table in data.items():
        if not isinstance(table, dict):
            continue
        statuses = []
        for item in ITEMS:
            where = f"{inst}.{item}"
            if item not in table:
                faults.append(f"instrument {inst}: item {item} is missing (give cases, not_established or not_applicable)")
                statuses.append("MISSING")
                continue
            v = table[item]
            if not isinstance(v, dict):
                faults.append(f"instrument {inst}: item {item} is not a table")
                statuses.append("MISSING")
                continue
            if "not_applicable" in v:
                statuses.append("n/a")
                continue
            if "not_established" in v:
                statuses.append("NOT ESTABLISHED")
                continue
            cases = v.get("cases", [])
            if not isinstance(cases, list) or not all(isinstance(c, str) for c in cases):
                faults.append(f"instrument {inst}: item {item}: cases must be a list of case names")
                statuses.append("MISSING")
                continue
            measured = v.get("measured")
            bad = False
            skipped = 0
            for c in cases:
                blocks = idx.get(c)
                if not blocks:
                    faults.append(f"instrument {inst}: item {item}: case not in the register: {c!r}")
                    bad = True
                    continue
                markers = {marker_name(m) for b in blocks for m in b.markers if marker_text(m) != "skip(false)"}
                if markers & FAIL_MARKERS:
                    faults.append(f"instrument {inst}: item {item}: case is marked {sorted(markers & FAIL_MARKERS)[0]} and cannot be proof: {c!r}")
                    bad = True
                elif markers & SKIP_MARKERS:
                    skipped += 1
                    if not measured:
                        faults.append(f"instrument {inst}: item {item}: case is skipped in the regular run and the item has no 'measured' (date, file): {c!r}")
                        bad = True
            if bad:
                statuses.append("FAULT")
            elif cases and skipped == len(cases):
                statuses.append(f"established, skipped set of {str(measured).split(',')[0].strip()}")
            elif cases:
                statuses.append(f"established ({len(cases)} case{'s' if len(cases) != 1 else ''})")
            elif v.get("says"):
                statuses.append("stated (no case)")
            else:
                faults.append(f"instrument {inst}: item {item} has no cases, no says, no not_established and no not_applicable")
                statuses.append("MISSING")
        rows.append((inst, statuses, [c for item in ITEMS if isinstance(table.get(item), dict) for c in table[item].get("cases", []) if isinstance(c, str)]))
    return faults, rows


def format_table(rows):
    header = ["instrument"] + [i.replace("_", " ") for i in ITEMS]
    body = [[r[0]] + r[1] for r in rows]
    widths = [max(len(x[c]) for x in [header] + body) for c in range(len(header))]
    lines = [" | ".join(x.ljust(widths[c]) for c, x in enumerate(row)).rstrip() for row in [header] + body]
    lines.insert(1, "-+-".join("-" * w for w in widths))
    return lines


# ---------------------------------------------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------------------------------------------

def git(root, *args):
    return subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True)


def refuse_record(root, allow_worktree):
    st = git(root, "status", "--porcelain", "--", "tests")
    if st.returncode != 0:
        return "not a git repository (cannot tell whether tests/ has uncommitted changes)"
    if st.stdout.strip():
        return "tests/ has uncommitted changes:\n" + st.stdout.rstrip()
    if not allow_worktree:
        a = git(root, "rev-parse", "--absolute-git-dir")
        c = git(root, "rev-parse", "--git-common-dir")
        if a.returncode != 0 or c.returncode != 0:
            return "cannot read the git directories"
        gd = os.path.normcase(os.path.realpath(a.stdout.strip()))
        cd = os.path.normcase(os.path.realpath(os.path.join(str(root), c.stdout.strip())))
        if gd != cd:
            return "not the main working tree (a linked worktree); only the orchestrator records, or pass --allow-worktree"
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description="the check register of the tests and of the instruments")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent.parent))
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--allow-worktree", action="store_true")
    ap.add_argument("--print", dest="print_", action="store_true")
    ap.add_argument("--instruments", action="store_true")
    ap.add_argument("--counts", action="store_true", help="print the counts a complete run of the tests must report (JSON)")
    args = ap.parse_args(argv)
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass
    root = Path(args.root)
    try:
        if args.counts:
            print(json.dumps(executed_counts(root), sort_keys=True))
            return EXIT_SAME
        new = build_register(root)
        if args.print_:
            sys.stdout.write(render_register(new))
            return EXIT_SAME
        if args.record:
            why = refuse_record(root, args.allow_worktree)
            if why:
                print("check register: refused: " + why)
                return EXIT_REFUSED
            target = root / REGISTER_PATH
            target.parent.mkdir(parents=True, exist_ok=True)
            with open(target, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(render_register(new))
            print(f"check register: recorded {REGISTER_PATH}")
            print(totals_line(totals(new))[2:])
            return EXIT_SAME
        diffs = []
        code = EXIT_SAME
        reg_file = root / REGISTER_PATH
        recorded = reg_file.is_file()
        if not args.instruments:
            if recorded:
                old = parse_register(read_text(reg_file, REGISTER_PATH), REGISTER_PATH)
                diffs = compare(old, new)
                for line in format_diffs(diffs):
                    print(line)
                if any(d.cls == CHANGE for d in diffs):
                    code = EXIT_CHANGE
                elif diffs:
                    code = EXIT_ADDITIONS
            else:
                print(f"no register: cannot compare ({REGISTER_PATH} is absent; --record writes it)", file=sys.stderr)
                return EXIT_UNREADABLE
        faults, inst_note = [], ""
        if (root / INSTRUMENTS_PATH).is_file():
            faults, rows = check_instruments(root, new)
            if args.instruments:
                for line in format_table(rows):
                    print(line)
            for f in faults:
                print("INSTRUMENTS FAULT: " + f)
            if recorded and diffs:
                touched = {d.where.split(" :: ", 1)[1] for d in diffs if " :: " in d.where}
                for inst, _, names in rows:
                    hit = sorted(set(names) & touched)
                    if hit:
                        print(f"instruments: review section {inst}: its case differs from the register ({hit[0]!r})")
            gaps = sum(s in ("NOT ESTABLISHED", "stated (no case)") for _, st, _ in rows for s in st)
            inst_note = (f"instruments: {len(faults)} fault{'s' if len(faults) != 1 else ''}" if faults else "instruments: ok")                 + f" ({len(rows)} instruments, {gaps} items not established or only stated)"
            if faults:
                code = EXIT_CHANGE
        elif args.instruments:
            print(f"cannot read {INSTRUMENTS_PATH}: the file is absent", file=sys.stderr)
            return EXIT_UNREADABLE
        else:
            print(f"no {INSTRUMENTS_PATH}: instruments not checked")
        if inst_note:
            print(inst_note)
        if args.instruments:
            return code
        summary = summarise(diffs)
        if faults:
            summary += f"; instruments: {len(faults)} fault{'s' if len(faults) != 1 else ''}"
        print(summary)
        return code
    except ReadError as exc:
        print(str(exc), file=sys.stderr)
        return EXIT_UNREADABLE


if __name__ == "__main__":
    sys.exit(main())
