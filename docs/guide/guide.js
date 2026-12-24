// The guide's few moving parts: the theme, the menu on a narrow screen, the section one reads marked in the menu, the search.
(function () {
  "use strict";
  var page = document.documentElement, up = page.getAttribute("data-up") || "";

  // the theme button; the choice is kept in this browser (the first theme is set in the page's head, before it is drawn)
  document.getElementById("theme").addEventListener("click", function () {
    var next = page.getAttribute("data-theme") === "dark" ? "light" : "dark";
    page.setAttribute("data-theme", next);
    try { localStorage.setItem("mapper-docs-theme", next); } catch (e) { /* not kept, still changed */ }
  });

  document.getElementById("menu").addEventListener("click", function () { document.body.classList.toggle("menu-open"); });
  document.querySelector("nav.menu").addEventListener("click", function (e) {
    if (e.target.closest("a")) document.body.classList.remove("menu-open");
  });

  // the section being read
  var links = Array.prototype.slice.call(document.querySelectorAll("nav.menu .sections a"));
  var heads = links.map(function (a) { return document.getElementById(decodeURIComponent(a.hash.slice(1))); });
  function markSection() {
    var now = -1;
    heads.forEach(function (h, i) { if (h && h.getBoundingClientRect().top < 140) now = i; });
    links.forEach(function (a, i) { a.classList.toggle("now", i === now); });
  }
  window.addEventListener("scroll", markSection, { passive: true });
  markSection();

  // the search over every page: the index is read when the box is first used
  var box = document.getElementById("q"), hits = document.getElementById("hits"), entries = null, asked = false;
  function load() {
    if (asked) return;
    asked = true;
    var s = document.createElement("script");
    s.src = up + "search-index.js";
    s.onload = function () {
      entries = (window.DOCS_INDEX || []).map(function (e) { return { e: e, s: e.s.toLowerCase(), pt: e.pt.toLowerCase(), x: e.x.toLowerCase() }; });
      show();
    };
    document.head.appendChild(s);
  }
  function esc(t) { return t.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;"); }
  function marked(t, words) {
    var re = new RegExp("(" + words.map(function (w) { return w.replace(/[.*+?^${}()|[\]\\]/g, "\\$&"); }).join("|") + ")", "gi");
    return t.split(re).map(function (part, k) { return k % 2 ? "<mark>" + esc(part) + "</mark>" : esc(part); }).join("");
  }
  function score(h, words) {
    var sum = 0;
    for (var k = 0; k < words.length; k++) {
      var inTitle = h.s.indexOf(words[k]) >= 0, inPage = h.pt.indexOf(words[k]) >= 0, count = h.x.split(words[k]).length - 1;
      if (!inTitle && !inPage && !count) return 0;
      sum += (inTitle ? 30 : 0) + (inPage ? 6 : 0) + Math.min(count, 10) + (count ? 2 : 0);
    }
    return h.e.g === "For developers" ? sum / 2 : sum; // the developers' notes come after the guide, their own order kept
  }
  function piece(h, words) {
    var at = Math.max(0, h.x.indexOf(words[0]) - 40);
    return (at ? "… " : "") + h.e.x.slice(at, at + 130) + (at + 130 < h.e.x.length ? " …" : "");
  }
  function show() {
    var words = box.value.toLowerCase().match(/[\p{L}\p{N}_.\-]+/gu) || [];
    hits.hidden = !words.length;
    if (!words.length) return;
    if (!entries) { hits.innerHTML = "<p>Reading the index …</p>"; return; }
    var found = entries.map(function (h) { return { h: h, n: score(h, words) }; }).filter(function (f) { return f.n > 0; });
    found.sort(function (a, b) { return b.n - a.n; });
    hits.innerHTML = found.length ? found.slice(0, 25).map(function (f) {
      var e = f.h.e;
      return '<a href="' + esc(up + e.p + (e.a ? "#" + e.a : "")) + '"><b>' + marked(e.s || e.pt, words) + "</b><small>" +
        esc(e.pt) + "</small><small>" + marked(piece(f.h, words), words) + "</small></a>";
    }).join("") : "<p>Nothing found.</p>";
  }
  box.addEventListener("focus", load);
  box.addEventListener("input", function () { load(); show(); });
  document.addEventListener("keydown", function (e) {
    if (e.key === "Escape") { hits.hidden = true; box.blur(); }
  });
  document.addEventListener("click", function (e) { if (!e.target.closest(".search")) hits.hidden = true; });
})();
