#pragma once
// The result view's memory budget (per-term-probes 10.6e; the user, 2026-12-17: no fixed limit): the overview's most
// points from this computer's free memory.

#include <cstddef>
#include <cstdint>

// the free physical memory now (4 GB where it cannot be asked)
std::uint64_t free_memory_bytes();

// The overview's most points: a quarter of the free memory at 64 bytes a point (the loader's, the scene's and the
// graphics card's copies), rounded down to a power of two of millions (at least 1 M), so that the saved overview's key
// does not change with every small change of the free memory
std::size_t overview_points_for_memory(std::uint64_t free_bytes);

// The most points one more marked section may have (design D37: only the memory bounds a section): half of the free
// memory at 96 bytes a point (the reader's, the scene's and the graphics card's copies). The sections already loaded
// are no longer in the free memory.
std::size_t section_points_for_memory(std::uint64_t free_bytes);
