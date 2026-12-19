#pragma once

#include <filesystem>

// render_bench <result> --card [<csv>]: how the graphics card's time for a cloud follows the points sent, where they
// are, their size on the screen, their size in memory and their order in the buffer.
int card_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --tiles [<csv>]: how many points a view needs when the cloud is cut into cubes, each drawn at
// the density its distance can show and not at all outside the view, and the time that takes; seen from outside and
// from inside along the walk. The overview, and the walk's middle 120 s with every recorded point.
int tile_bench(const std::filesystem::path &folder, const char *csv);

// render_bench <result> --discs [<folder for pictures> | - [<finest cm> <coarsest cm>]]: the overview's points on a
// surface drawn as discs (per-term-probes 10.6l) against plain points of 1, 2 and 4 px: the time to find the surfaces,
// the frame's time and the share of the picture filled, from outside and from inside along the walk; with a folder,
// the first views' pictures (.ppm). The overview's two grids as the window's settings have them (2.5 and 10 without):
// an overview saved in the result with other grids is built again and saved, as by an opening in the window.
int disc_bench(const std::filesystem::path &folder, const char *pictures, double finest_cm = 2.5, double coarsest_cm = 10.0);
// A test: a web of lines between neighbouring points (the Gabriel graph on the overview's one grid), beside points
// and discs of half the distance to the neighbour: frame time, picture filled, the first views' pictures.
int web_bench(const std::filesystem::path &folder, const char *pictures, double grid_cm = 2.5);

// render_bench <result> --hide [<folder for pictures>]: the points behind surfaces hidden (10.6m) across gaps of 4, 8 and
// 16 cm, against every point drawn (2 px): the frame's time, the share of the picture filled, the pictures (.ppm).
int hiding_bench(const std::filesystem::path &folder, const char *pictures);
