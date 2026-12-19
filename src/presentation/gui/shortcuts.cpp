#include "shortcuts.h"

#include <sstream>
#include <vector>

std::optional<Action> Shortcuts::assign(Action action, const Shortcut &key)
{
    std::optional<Action> lost;
    if (!key.key.empty())
        for (std::size_t a = 0; a < keys.size(); a++)
            if (static_cast<Action>(a) != action && keys[a] == key)
            {
                keys[a] = Shortcut{};
                lost = static_cast<Action>(a);
            }
    of(action) = key;
    return lost;
}

const char *action_name(Action action)
{
    switch (action)
    {
    case Action::RotateAroundPickedNode:
        return "rotate_around_picked_node";
    case Action::RotationPointDialog:
        return "rotation_point_dialog";
    case Action::ResetView:
        return "reset_view";
    case Action::Orthographic:
        return "orthographic";
    case Action::ViewCube:
        return "view_cube";
    case Action::MapAxes:
        return "map_axes";
    case Action::LockZ:
        return "lock_z";
    case Action::LoadRecording:
        return "load_recording";
    case Action::UndoMark:
        return "undo_mark";
    case Action::RedoMark:
        return "redo_mark";
    case Action::HideBehind:
        return "hide_behind_surfaces";
    }
    return "";
}

const char *action_words(Action action)
{
    switch (action)
    {
    case Action::RotateAroundPickedNode:
        return "Rotate around the picked trajectory node";
    case Action::RotationPointDialog:
        return "Type the rotation point";
    case Action::ResetView:
        return "Reset the view";
    case Action::Orthographic:
        return "Orthographic projection on or off";
    case Action::ViewCube:
        return "View cube on or off";
    case Action::MapAxes:
        return "Axes in the map on or off";
    case Action::LockZ:
        return "Lock Z";
    case Action::LoadRecording:
        return "Pick a recording";
    case Action::UndoMark:
        return "Undo the last change of the places";
    case Action::RedoMark:
        return "Redo a change of the places";
    case Action::HideBehind:
        return "Hide points behind surfaces, on or off";
    }
    return "";
}

bool valid_key(const std::string &key)
{
    if (key.size() == 1)
        return (key[0] >= 'A' && key[0] <= 'Z') || (key[0] >= '0' && key[0] <= '9');
    if (key.size() >= 2 && key.size() <= 3 && key[0] == 'F')
    {
        int n = 0;
        for (std::size_t i = 1; i < key.size(); i++)
        {
            if (key[i] < '0' || key[i] > '9')
                return false;
            n = n * 10 + (key[i] - '0');
        }
        return key[1] != '0' && n >= 1 && n <= 12;
    }
    return false;
}

std::string shortcut_text(const Shortcut &shortcut)
{
    if (shortcut.key.empty())
        return "none";
    std::string text;
    if (shortcut.ctrl)
        text += "Ctrl+";
    if (shortcut.shift)
        text += "Shift+";
    if (shortcut.alt)
        text += "Alt+";
    return text + shortcut.key;
}

std::optional<Shortcut> parse_shortcut(const std::string &text)
{
    if (text == "none")
        return Shortcut{};
    std::vector<std::string> parts;
    std::stringstream in(text);
    std::string part;
    while (std::getline(in, part, '+'))
        parts.push_back(part);
    if (parts.empty())
        return std::nullopt;
    Shortcut s;
    for (std::size_t i = 0; i + 1 < parts.size(); i++)
    {
        bool &flag = parts[i] == "Ctrl" ? s.ctrl : parts[i] == "Shift" ? s.shift : s.alt;
        if ((parts[i] != "Ctrl" && parts[i] != "Shift" && parts[i] != "Alt") || flag)
            return std::nullopt;
        flag = true;
    }
    s.key = parts.back();
    if (!valid_key(s.key))
        return std::nullopt;
    return s;
}
