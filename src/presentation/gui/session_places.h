#pragma once
// The places to check of a session (per-term-probes 10.3b, 10.4; merge-two-clouds): from the notes saved with a result and
// back, the ones the user adds (at a node, a section, a spot, a merging spot), and where on the walk they lie. Of the
// session's data only: no tabs, no run, no ImGui, GLFW or OpenGL.

#include "scene.h"

#include <place_notes.h>

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

// the radius an added place is drawn and approached with, around its node
inline constexpr float added_place_radius_m = 5.0f;
// notes as the session's places, located on its nodes (a range of windows: their nodes' mean; an added place: the node
// nearest its time); a note whose windows the session does not have is left out, and added to left_out
std::vector<ScenePlace> scene_places(const Session &session, const PlaceNotes &notes, PlaceNotes *left_out = nullptr);
// the session's places as notes, to be saved; after them the ones it could not show (places_not_here), so that a save
// never loses what the user wrote
PlaceNotes place_notes_of(const Session &session);
// how many found places the list no longer has, and those appended again at its end (how many)
int missing_found_places(const Session &session);
int restore_found_places(Session &session);
// a place the user adds at a node of the session's trajectory, at the end of the list (id A<n>); false: no such node
bool add_place_at(Session &session, std::size_t node, const std::string &title);
// a section the user marks (per-term-probes 10.4): the nodes from one to the other (either order) and their windows, at
// the end of the list (id A<n>); false: no such node, or the same one twice
bool add_section(Session &session, std::size_t from_node, std::size_t to_node, const std::string &title);
// a spot of the cloud the user marks (per-term-probes 10.4, design D35): at position (the session's coordinates), its
// time on the recording's clock (the point's), the window that measured it and the walk's passes within near_m of it, at
// the end of the list (id A<n>); false: the session has no nodes
bool add_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title, double near_m);
// the same without passes: a merging spot, only its name and position
bool add_merging_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title);
// a spot's passes (D35, passes_near with 2 s): the walk's nodes within near_m; the window that measured it is one of them
// even when its node was farther
std::vector<std::array<double, 2>> spot_passes(const Session &session, const Eigen::Vector3f &position, double time_s, double near_m);
// what of a place is loaded at full density: a section its time range, a spot to look into each of its passes, others nothing
std::vector<std::array<double, 2>> section_ranges(const ScenePlace &place);
// the node whose time is the last at or before a time on the recording's clock (the first node before it); empty: no nodes.
// For a point's time: a point belongs to the node before it (points are stamped after their node), unlike nearest_node
std::optional<std::size_t> node_at_time(const Session &session, double time_s);
// the nodes between two times on the recording's clock: their mean and the largest distance from it; false: none
bool locate_range(const Session &session, double from_s, double to_s, Eigen::Vector3f &centre, float &radius_m);
// the node nearest a time on the recording's clock; empty: no nodes. For a node's own time (a picked node, a section's
// ends), where both rules give that node; a point's time takes node_at_time
std::optional<std::size_t> nearest_node(const Session &session, double time_s);
// a place on the nodes a..b (indices, inclusive): their mean, the largest distance from it, their windows
void locate_section(const Session &session, std::size_t a, std::size_t b, ScenePlace &place);
// the marked section whose nodes hold this node (the one marked last, drawn on top); empty: none
std::optional<std::size_t> section_at_node(const Session &session, std::size_t node);
