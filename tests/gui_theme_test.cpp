#include <doctest/doctest.h>

#include "theme.h"

#include <initializer_list>

// The GUI's themes: every text can be read on every surface it is drawn on (a contrast of at least 4.5:1, WCAG 2 AA).

TEST_CASE("gui theme: the contrast ratio")
{
    const Colour black{0.0f, 0.0f, 0.0f}, white{1.0f, 1.0f, 1.0f};
    CHECK(contrast(black, white) == doctest::Approx(21.0));
    CHECK(contrast(white, black) == doctest::Approx(21.0));
    CHECK(contrast(white, white) == doctest::Approx(1.0));
    const Colour grey{118.0f / 255.0f, 118.0f / 255.0f, 118.0f / 255.0f}; // the lightest grey of 4.5:1 on white
    CHECK(contrast(grey, white) == doctest::Approx(4.54).epsilon(0.002));
}

TEST_CASE("gui theme: the trajectory's window colours stand out from the view and differ in lightness")
{
    for (const bool dark : {true, false})
    {
        CAPTURE(dark);
        const Theme &t = theme(dark);
        for (const Colour &c : {t.window_good, t.window_warning, t.window_bad})
            CHECK(contrast(c, t.view) >= 3.0);
        CHECK(contrast(t.window_good, t.window_warning) >= 1.5);
        CHECK(contrast(t.window_good, t.window_bad) >= 1.5);
        CHECK(contrast(t.window_warning, t.window_bad) >= 1.5);
    }
}

TEST_CASE("gui theme: text has a contrast of at least 4.5:1")
{
    for (const bool dark : {true, false})
    {
        CAPTURE(dark);
        const Theme &t = theme(dark);
        struct Pair
        {
            const char *what;
            Colour text, surface;
        };
        const Pair pairs[] = {
            {"text on the panel", t.text, t.panel},
            {"text on a field", t.text, t.field},
            {"text on a hovered button", t.text, t.border},
            {"muted on the panel", t.muted, t.panel},
            {"muted on a field", t.muted, t.field},
            {"muted on the status bar", t.muted, t.chrome},
            {"accent on the panel", t.accent, t.panel},
            {"accent on a field", t.accent, t.field},
            {"text on a pressed toggle", t.text, t.accent_soft},
            {"on the main button", t.on_button, t.button},
            {"on the hovered main button", t.on_button, t.button_hovered},
            {"on the pressed main button", t.on_button, t.button_pressed},
            {"ok on the panel", t.ok, t.panel},
            {"info on the panel", t.info, t.panel},
            {"warning on the panel", t.warning, t.panel},
            {"error on the panel", t.error, t.panel},
            {"overlay on the view", t.overlay_text, t.view},
            {"x axis on the view", t.axis[0], t.view},
            {"y axis on the view", t.axis[1], t.view},
            {"z axis on the view", t.axis[2], t.view},
        };
        for (const Pair &p : pairs)
        {
            CAPTURE(p.what);
            CHECK(contrast(p.text, p.surface) >= 4.5);
        }
    }
}
