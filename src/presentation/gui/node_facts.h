#pragma once

// What the view says about a picked node (presentation layer), without ImGui, GLFW or OpenGL.

#include "scene.h"

#include <string>
#include <utility>
#include <vector>

struct NodeFacts
{
    std::string window;                                        // "Window 12", counted from 1 as in the run's messages
    std::string time;                                          // of the node, since the recording's start: "1:03.4"
    std::vector<std::pair<std::string, std::string>> readings; // the node's distances, then the window's: name and value, or "not measured"
};

NodeFacts node_facts(const Session &session, const TrajectoryNode &node);
