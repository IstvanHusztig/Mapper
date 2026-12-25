#include "laz_export.h"

#include <laszip/laszip_api.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <limits>

namespace
{
// one LAS extra bytes descriptor (LAS 1.4 R15, table 24), 192 bytes
struct ExtraBytesDescriptor
{
    std::uint8_t reserved[2];
    std::uint8_t data_type;
    std::uint8_t options;
    char name[32];
    std::uint8_t unused[4];
    std::uint8_t no_data[24];
    std::uint8_t min[24];
    std::uint8_t max[24];
    double scale[3];
    double offset[3];
    char description[32];
};
static_assert(sizeof(ExtraBytesDescriptor) == 192, "LAS extra bytes descriptor");

// LAS data types: 1 unsigned char, 3 unsigned short, 9 float
constexpr struct
{
    std::uint8_t data_type;
    const char *name;
    const char *description;
} REFLECTIVITY_EXTRA_BYTES[] = {{3, "raw_intensity", "reflectivity as recorded"},
                                {9, "range_m", "sensor to point [m]"},
                                {9, "incidence_deg", "incidence [deg], NaN: no normal"},
                                {1, "mark", "reliability mark 0-4"}};
// lets its file go also after a failed write: a file still open keeps its folder from being renamed or deleted
struct LaszipWriter
{
    laszip_POINTER writer = nullptr;
    LaszipWriter() = default;
    LaszipWriter(const LaszipWriter &) = delete;
    LaszipWriter &operator=(const LaszipWriter &) = delete;
    ~LaszipWriter()
    {
        if (!writer)
            return;
        laszip_close_writer(writer); // refused without effect when it is closed already
        laszip_destroy(writer);
    }
};
constexpr laszip_U16 REFLECTIVITY_EXTRA_BYTES_PER_POINT = 2 + 4 + 4 + 1;
} // namespace

bool add_reflectivity_extra_bytes(laszip_POINTER writer, laszip_header *header)
{
    ExtraBytesDescriptor d[4];
    std::memset(d, 0, sizeof(d));
    for (int i = 0; i < 4; i++)
    {
        d[i].data_type = REFLECTIVITY_EXTRA_BYTES[i].data_type;
        std::strncpy(d[i].name, REFLECTIVITY_EXTRA_BYTES[i].name, sizeof(d[i].name));
        std::strncpy(d[i].description, REFLECTIVITY_EXTRA_BYTES[i].description, sizeof(d[i].description));
        d[i].scale[0] = d[i].scale[1] = d[i].scale[2] = 1.0; // as LASzip's own descriptor; unused without option bit 3
    }
    if (laszip_add_vlr(writer, "LASF_Spec", 4, laszip_U16(sizeof(d)), "reflectivity fields", reinterpret_cast<const laszip_U8 *>(d)))
        return false;
    header->point_data_record_length += REFLECTIVITY_EXTRA_BYTES_PER_POINT;
    return true;
}

void set_reflectivity_extra_bytes(laszip_point *point, const ReflectivityFields &fields, std::size_t i)
{
    laszip_U8 *b = point->extra_bytes;
    std::memcpy(b + 0, &fields.raw_intensity[i], 2);
    std::memcpy(b + 2, &fields.range_m[i], 4);
    std::memcpy(b + 6, &fields.incidence_deg[i], 4);
    std::memcpy(b + 10, &fields.mark[i], 1);
}

bool has_raw_intensity(const laszip_header &header)
{
    for (laszip_U32 i = 0; i < header.number_of_variable_length_records; i++)
    {
        const laszip_vlr_struct &vlr = header.vlrs[i];
        if (std::strncmp(vlr.user_id, "LASF_Spec", sizeof(vlr.user_id)) != 0 || vlr.record_id != 4 ||
            vlr.record_length_after_header < sizeof(ExtraBytesDescriptor))
            continue;
        ExtraBytesDescriptor first;
        std::memcpy(&first, vlr.data, sizeof(first));
        return std::strncmp(first.name, REFLECTIVITY_EXTRA_BYTES[0].name, sizeof(first.name)) == 0;
    }
    return false;
}

unsigned short raw_intensity_of(const laszip_point &point)
{
    unsigned short raw = 0;
    std::memcpy(&raw, point.extra_bytes, sizeof(raw)); // the first of the extra fields
    return raw;
}

bool exportLaz(const std::string &filename,
                      const std::vector<Eigen::Vector3d> &pointcloud,
                      const std::vector<unsigned short> &intensity,
                      const std::vector<double> &timestamps,
                      double offset_x, double offset_y, double offset_alt,
                      const ReflectivityFields *fields)
{
    double min_ts = std::numeric_limits<double>::max();
    double max_ts = std::numeric_limits<double>::lowest();
    int number_of_points_with_timestamp_eq_0 = 0;

    constexpr float scale = 0.0001f; // one tenth of milimeter
    // find max
    Eigen::Vector3d _max(std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest());
    Eigen::Vector3d _min(std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max());

    for (auto &p : pointcloud)
    {
        if (p.x() < _min.x())
        {
            _min.x() = p.x();
        }
        if (p.y() < _min.y())
        {
            _min.y() = p.y();
        }
        if (p.z() < _min.z())
        {
            _min.z() = p.z();
        }

        if (p.x() > _max.x())
        {
            _max.x() = p.x();
        }
        if (p.y() > _max.y())
        {
            _max.y() = p.y();
        }
        if (p.z() > _max.z())
        {
            _max.z() = p.z();
        }
    }

    // create the writer
    LaszipWriter owner;
    laszip_POINTER &laszip_writer = owner.writer;
    if (laszip_create(&laszip_writer))
    {
        fprintf(stderr, "DLL ERROR: creating laszip writer\n");
        return false;
    }

    // get a pointer to the header of the writer so we can populate it

    laszip_header *header;

    if (laszip_get_header_pointer(laszip_writer, &header))
    {
        fprintf(stderr, "DLL ERROR: getting header pointer from laszip writer\n");
        return false;
    }

    // populate the header

    header->file_source_ID = 4711;
    header->global_encoding = (1 << 0); // see LAS specification for details
    header->version_major = 1;
    header->version_minor = 2;
    //    header->file_creation_day = 120;
    //    header->file_creation_year = 2013;
    header->point_data_format = 1;
    header->point_data_record_length = 0;
    header->number_of_point_records = pointcloud.size();
    header->number_of_points_by_return[0] = pointcloud.size();
    header->number_of_points_by_return[1] = 0;
    header->point_data_record_length = 28;
    header->x_scale_factor = scale;
    header->y_scale_factor = scale;
    header->z_scale_factor = scale;

    header->max_x = _max.x() + offset_x;
    header->min_x = _min.x() + offset_x;
    header->max_y = _max.y() + offset_y;
    header->min_y = _min.y() + offset_y;
    header->max_z = _max.z() + offset_alt;
    header->min_z = _min.z() + offset_alt;

    header->x_offset = offset_x;
    header->y_offset = offset_y;
    header->z_offset = offset_alt;

    if (fields && !add_reflectivity_extra_bytes(laszip_writer, header))
    {
        fprintf(stderr, "DLL ERROR: adding the reflectivity fields to '%s'\n", filename.c_str());
        return false;
    }

    // optional: use the bounding box and the scale factor to create a "good" offset
    // open the writer
    laszip_BOOL compress = (strstr(filename.c_str(), ".laz") != 0);

    if (laszip_open_writer(laszip_writer, filename.c_str(), compress))
    {
        fprintf(stderr, "DLL ERROR: opening laszip writer for '%s'\n", filename.c_str());
        return false;
    }

    fprintf(stderr, "writing %scompressed file '%s'\n", (compress ? "" : "un"), filename.c_str());

    // get a pointer to the point of the writer that we will populate and write

    laszip_point *point;
    if (laszip_get_point_pointer(laszip_writer, &point))
    {
        fprintf(stderr, "DLL ERROR: getting point pointer from laszip writer\n");
        return false;
    }

    laszip_I64 p_count = 0;
    laszip_F64 coordinates[3];

    for (int i = 0; i < pointcloud.size(); i++)
    {
        const auto &p = pointcloud[i];
        point->intensity = intensity[i];
        point->gps_time = timestamps[i] * 1e9;
        if (fields)
            set_reflectivity_extra_bytes(point, *fields, i);

        if (point->gps_time < min_ts)
        {
            min_ts = point->gps_time;
        }

        if (point->gps_time > max_ts)
        {
            max_ts = point->gps_time;
        }

        if (point->gps_time == 0.0)
        {
            number_of_points_with_timestamp_eq_0++;
        }
        // std::setprecision(20);
        // std::cout << "point->gps_time " << point->gps_time << " " << timestamps[i] << " " << timestamps[i] * 1e9 << std::endl;

        p_count++;
        coordinates[0] = p.x() + offset_x;
        coordinates[1] = p.y() + offset_y;
        coordinates[2] = p.z() + offset_alt;
        if (laszip_set_coordinates(laszip_writer, coordinates))
        {
            fprintf(stderr, "DLL ERROR: setting coordinates for point %I64d\n", p_count);
            return false;
        }

        if (laszip_write_point(laszip_writer))
        {
            fprintf(stderr, "DLL ERROR: writing point %I64d\n", p_count);
            return false;
        }
    }

    if (laszip_get_point_count(laszip_writer, &p_count))
    {
        fprintf(stderr, "DLL ERROR: getting point count\n");
        return false;
    }

    fprintf(stderr, "successfully written %I64d points\n", p_count);

    // close the writer

    if (laszip_close_writer(laszip_writer))
    {
        fprintf(stderr, "DLL ERROR: closing laszip writer\n");
        return false;
    }

    std::cout << "min_ts " << min_ts << std::endl;
    std::cout << "max_ts " << max_ts << std::endl;
    std::cout << "number_of_points_with_timestamp_eq_0: " << number_of_points_with_timestamp_eq_0 << std::endl;

    return true;
}
