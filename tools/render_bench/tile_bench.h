#pragma once

#include <filesystem>

// render_bench <result> --card [<csv>]: how the graphics card's time for a cloud follows the points sent, where they
// are, their size on the screen, their size in memory and their order in the buffer.
int card_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --tiles [<csv>]: how many points a view needs when the cloud is cut into cubes, each drawn at
// the density its distance can show and not at all outside the view, and the time that takes; seen from outside and
// from inside along the walk. The overview, and the walk's middle 120 s with every recorded point.
int tile_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --hide [<folder for pictures>]: the points behind surfaces hidden (10.6m) across gaps of 4, 8 and
// 16 cm, against every point drawn (2 px): the frame's time, the share of the picture filled, the pictures (.ppm).
int hiding_bench(const std::filesystem::path &folder, const char *pictures);
