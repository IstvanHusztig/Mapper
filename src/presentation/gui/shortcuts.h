#pragma once

// The GUI's keyboard shortcuts (presentation layer, without ImGui): what each does, its key, as text for the settings
// file and the tooltips. The view's fixed directions are the view cube's only (the user, 2026-12-15); every shortcut can
// be changed in the Settings window.

#include <array>
#include <cstddef>
#include <optional>
#include <string>

enum class Action
{
    RotateAroundPickedNode, // the picked trajectory node becomes the rotation point
    RotationPointDialog,    // type the rotation point
    ResetView,
    Orthographic,
    ViewCube,
    MapAxes,
    LockZ,
    LoadRecording,
    UndoMark, // the places list's last change taken back (10.4, D35)
    RedoMark,
    HideBehind, // points behind surfaces hidden or shown (10.6m)
};
constexpr std::size_t action_count = 11;

// a key with its modifiers; key: "A".."Z", "0".."9", "F1".."F12"; empty: none
struct Shortcut
{
    std::string key;
    bool ctrl = false, shift = false, alt = false;

    bool operator==(const Shortcut &) const = default;
};

struct Shortcuts
{
    std::array<Shortcut, action_count> keys = {
        Shortcut{"R"},              // RotateAroundPickedNode
        Shortcut{"R", false, true}, // RotationPointDialog: Shift+R
        Shortcut{"Z"},              // ResetView
        Shortcut{"O"},              // Orthographic
        Shortcut{"C"},              // ViewCube
        Shortcut{"X"},              // MapAxes
        Shortcut{"Z", false, true}, // LockZ: Shift+Z
        Shortcut{"O", true},        // LoadRecording: Ctrl+O
        Shortcut{"Z", true},        // UndoMark: Ctrl+Z
        Shortcut{"Y", true},        // RedoMark: Ctrl+Y
        Shortcut{"H", true},        // HideBehind: Ctrl+H
    };

    const Shortcut &of(Action action) const { return keys[static_cast<std::size_t>(action)]; }
    Shortcut &of(Action action) { return keys[static_cast<std::size_t>(action)]; }
    // gives the action this key, and takes it from any other action that had it; the action that lost it, if one did
    std::optional<Action> assign(Action action, const Shortcut &key);

    bool operator==(const Shortcuts &) const = default;
};

// the name in the settings file, and the words in the Settings window
const char *action_name(Action action);
const char *action_words(Action action);
// "Ctrl+Shift+R"; "none" without a key
std::string shortcut_text(const Shortcut &shortcut);
// the text above back; nullopt for anything else ("none" is a shortcut without a key)
std::optional<Shortcut> parse_shortcut(const std::string &text);
// a key the shortcuts can take
bool valid_key(const std::string &key);
