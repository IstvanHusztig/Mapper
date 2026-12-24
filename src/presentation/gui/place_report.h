#pragma once
// The report of a result's places (per-term-probes 10.7): the places the user marked and what the run recorded there, as
// a text for whoever gets the result folder. Without ImGui, GLFW or OpenGL.

#include "card_words.h"
#include "scene.h"
#include "spot_seen.h"

#include <saved_result.h>

#include <string>
#include <vector>

// what the place's box shows beside the place itself
struct ReportedPlace
{
    SpotSeen seen;              // a spot's
    std::vector<CardLine> said; // the box's sentences
};

// whether the list holds anything of the user's: a place added, or a found one renamed or with a note
bool has_marks(const Session &session);

// The report's text, UTF-8, without any path; box: one per place of the session. before: the report written so far, if
// any: a spot whose points are not loaded now keeps the passes and sentences it has there, as long as the spot is the
// same one (place, radius) of the same walk.
std::string places_report(const Session &session, const SavedResult &result, const std::vector<ReportedPlace> &box, const std::string &before = {});
