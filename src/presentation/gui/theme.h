#pragma once

// The window's colours, dark and light (presentation layer), without ImGui, GLFW or OpenGL. Everything the GUI draws
// takes its colours from here.

struct Colour
{
    float r = 0.0f, g = 0.0f, b = 0.0f, a = 1.0f;
};

struct Theme
{
    // surfaces
    Colour background, chrome, panel, field, border, accent_soft, view;
    // text on them
    Colour text, muted, accent, ok, info, warning, error;
    // in the view
    Colour trajectory, axis[3], overlay_text, overlay_line;
    // the trajectory's windows: apart in lightness too
    Colour window_good, window_warning, window_bad;
    // the main button (Start processing), and the text on it
    Colour button, button_hovered, button_pressed, on_button;
};

const Theme &theme(bool dark);

// the contrast ratio of two opaque colours, 1 to 21 (WCAG 2)
double contrast(const Colour &a, const Colour &b);
