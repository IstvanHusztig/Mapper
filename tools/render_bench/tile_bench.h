#pragma once

#include <filesystem>

// render_bench <result> --card [<csv>]: how the graphics card's time for a cloud follows the points sent, where they
// are, their size on the screen, their size in memory and their order in the buffer.
int card_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --tiles [<csv>]: how many points a view needs when the cloud is cut into cubes, each drawn at
// the density its distance can show and not at all outside the view, and the time that takes; seen from outside and
// from inside along the walk. The overview, and the walk's middle 120 s with every recorded point.
int tile_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --hide [<folder for pictures>]: the points behind surfaces hidden (10.6m) and the surfaces
// filled (10.6n) across gaps of 4, 6 and 8 cm, against every point drawn (2 px): the frame's time, the share of the
// picture coloured and the share covered, the pictures (.ppm).
int hiding_bench(const std::filesystem::path &folder, const char *pictures);
// render_bench - --hide-check: the hiding and the filling on made-up points with known answers (a wall with a hole and
// a missing point, points behind it, a doubled wall seen along it); 0 if all hold. No result is read.
int hiding_check();
