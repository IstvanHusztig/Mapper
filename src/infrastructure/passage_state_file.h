#pragma once

// The state exchange between tools/revisit_fit.py and dMapper's passage stage (change passage-fit-stage, task 5.4,
// design D8): a plain binary file of named arrays, little-endian. b"DMPSTATE", uint32 version (1), uint32 count; per
// array uint32 name length, the name (UTF-8), one byte type ('d' float64, 'q' int64, 'i' int32, 'B' uint8), one byte
// ndim, ndim uint64 sizes, the values in C order. The same form as revisit_fit.py's write_state_file / read_state_file.
//
// Read here, in the infrastructure, because the stage (application) does no file I/O: the CLI reads the file and hands
// the arrays to the stage.

#include "revisit_fit.h"

#include <string>

// false, with `error` set, when the file cannot be read or is not such a file
bool read_passage_state(const std::string &path, RevisitStateFile &out, std::string &error);
// false, with `error` set, when the file cannot be written
bool write_passage_state(const std::string &path, const RevisitStateFile &arrays, std::string &error);
