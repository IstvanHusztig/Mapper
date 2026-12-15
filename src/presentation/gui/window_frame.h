#pragma once

// The window without the system's title bar (presentation layer): the toolbar takes its place. Resizing at the edges,
// snapping, the shadow, double click and the system menu stay Windows' own.

#include <functional>

struct GLFWwindow;

// Takes the title bar away; drags(x, y) says whether the window is moved by this pixel of its content, and pressed() is
// called when a mouse button goes down there (Windows takes that press, so the program's menus never see it). False
// where that isn't possible (not on Windows): the title bar stays.
bool hide_title_bar(GLFWwindow *window, std::function<bool(float x, float y)> drags, std::function<void()> pressed);
