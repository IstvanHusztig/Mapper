#pragma once

// The process's peak memory (infrastructure): read for reports only (the passage stage's peak_gb and its log line);
// nothing decides on it (passage-fit-stage design D6).

#include <optional>

// the peak working set of this process so far [GB]; empty where the system does not say
std::optional<double> process_peak_memory_gb();
