#pragma once

// Writes a LAZ file (infrastructure): taken over unchanged from HDMapping core's export_laz.h (retire-core), plus the
// reflectivity's extra fields (change reflectivity-normalization, design D6).

#include "reflectivity.h"

#include <Eigen/Dense>
#include <laszip/laszip_api.h>

#include <cstddef>
#include <string>
#include <vector>

// reading the extra fields back: whether the file has the recorded reflectivity beside the intensity, and a point's
bool has_raw_intensity(const laszip_header &header);
unsigned short raw_intensity_of(const laszip_point &point);

// points (with offset_x/y/alt added), their intensity and timestamps, LASzip-compressed into filename; with fields, the
// reflectivity's extra fields too (without them the file is written exactly as before they existed)
bool exportLaz(const std::string &filename,
               const std::vector<Eigen::Vector3d> &pointcloud,
               const std::vector<unsigned short> &intensity,
               const std::vector<double> &timestamps,
               double offset_x = 0.0, double offset_y = 0.0, double offset_alt = 0.0,
               const ReflectivityFields *fields = nullptr);

// The reflectivity's extra fields as LAS "extra bytes": raw_intensity (uint16), range_m (float32), incidence_deg
// (float32, NaN without a normal), mark (uint8), without scale or offset, so a reader gives them in their own types.
// Call before laszip_open_writer, after the header's point_data_record_length is set for the point format: it adds the
// descriptor record and the bytes per point.
bool add_reflectivity_extra_bytes(laszip_POINTER writer, laszip_header *header);
// point i's fields into the writer's point (whose extra bytes add_reflectivity_extra_bytes declared)
void set_reflectivity_extra_bytes(laszip_point *point, const ReflectivityFields &fields, std::size_t i);
