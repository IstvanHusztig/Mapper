#pragma once

// What the panels are built of (presentation layer): the fonts and the theme applied to Dear ImGui, the icons and the
// buttons. Except load_fonts and apply_style every function is called within an ImGui frame.

#include "clock_text.h"
#include "theme.h"

#include <imgui.h>

#include <string>

struct Fonts
{
    ImFont *text = nullptr;   // Inter
    ImFont *strong = nullptr; // Inter, semi-bold
    ImFont *mono = nullptr;   // JetBrains Mono: times and numbers
};

// text sizes in pixels at a scale of 1
constexpr float text_size = 16.0f;
constexpr float small_text_size = 14.5f;

// embedded in the program, so no file has to be found
Fonts load_fonts();
// the theme's colours and the sizes for the screen's scale, as ImGui's style; not within a frame
void apply_style(const Theme &theme, float scale);

ImVec4 vec4(const Colour &c);
ImU32 u32(const Colour &c);
// so many pixels of the design on this screen
float px(float design_pixels);
// a path or message as ImGui shows it (UTF-8); text that is not valid UTF-8 (a file's bytes) read in the code page
std::string utf8(const std::string &text);
// the folder's or file's last name ("built-in defaults" stays as it is)
std::string short_name(const std::string &path);

enum class Icon
{
    None,
    Play,
    Pause,
    Folder,
    File,
    Pencil,
    Sun,
    Moon,
    Menu,  // three lines
    Target, // a ring with a cross: go to a place
    Trash,  // a bin: delete
    Eye,    // shown: hide it
    EyeShut, // hidden: show it
    Export  // an arrow out of a tray: into a file
};
// in a square of this size from its upper left corner
void draw_icon(Icon icon, ImVec2 at, float size, ImU32 colour);

// a small heading in capitals
void heading(const Theme &theme, const Fonts &fonts, const char *text);
// A group's heading with an arrow; a click folds or unfolds the group. note: shown beside the heading while it is folded.
// true: the group is open, its entries are to be drawn.
bool group_heading(const Theme &theme, const Fonts &fonts, const char *text, bool &folded, const char *note = "");
// an open menu or dialog lies at this place, in the window's pixels: a press there is its own
bool over_open_menu(float x, float y);
// small text in one colour; wrapped at the window's edge
void small_text(const Fonts &fonts, const Colour &colour, const std::string &text);
// A message with its sign and colour (the user, 2026-12-23): something goes on or waits, needs attention, failed. Help
// and plain details stay small_text in the muted colour, or nothing would stand out.
enum class Note
{
    Info,
    Warning,
    Error
};
void note(const Theme &theme, const Fonts &fonts, Note kind, const std::string &text);
// a bar of a share in [0, 1]; a negative share (a step without a count) is a full bar that blinks in place, dim and bright
// every half second (the user, 2026-12-16: not a block that hops along it)
void progress_bar(float share, const char *text);
// a text field of several lines, its words wrapped at its width, editing a std::string (per-term-probes 10.3b)
bool text_field_multiline(const char *id, std::string &text, ImVec2 size);
// a frameless square button with an icon only, the height of a text field; danger: red when hovered
bool icon_only_button(const Theme &theme, const char *id, Icon icon, bool danger = false);
// a text field of one line, over the whole width unless one is given, editing a std::string
bool text_field(const char *id, std::string &text, float width = 0.0f);
// the same with its letters hidden; true when Enter was pressed in it
bool password_field(const char *id, std::string &text, float width);
// a button with an icon before its label; primary: larger, and filled unless it is disabled
bool icon_button(const Theme &theme, const char *label, Icon icon, float width, bool primary = false, bool enabled = true);
// a button that shows whether something is on
bool toggle_button(const Theme &theme, const char *label, bool on);
// a switch, on or off; true when it was turned
bool switch_button(const Theme &theme, const char *id, bool &on);
// a button with an arrow that says it opens a menu
bool dropdown_button(const Theme &theme, const char *label);
// a file or folder with a Load action at its right end, and beside it, with edit, a pencil that sets it; true when Load
// is pressed
bool path_field(const Theme &theme, const Fonts &fonts, const char *id, Icon icon, const std::string &path, const char *none, const char *load_tooltip, bool *edit = nullptr);
// the tooltip of the last item, also when it is disabled
void tooltip(const char *text);
// on hover: a setting's name in bold, then what it does (the settings editor's list, the Settings window)
void name_tooltip(const Fonts &fonts, const char *name, const char *text);
