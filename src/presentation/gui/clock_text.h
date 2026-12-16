// A time as the GUI shows it: m:ss, or h:mm:ss from an hour on. No ImGui here: the view-model's code names sections with it.
#pragma once

#include <string>

std::string clock_text(double seconds);
