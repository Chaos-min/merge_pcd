#include "pcd_merge.hpp"

#include <pcl/PCLPointCloud2.h>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace {

bool ends_with_pcd(const std::string& name) {
  return name.size() >= 4 && name.compare(name.size() - 4, 4, ".pcd") == 0;
}

std::optional<long long> trailing_number(const std::string& filename) {
  const auto dot = filename.rfind('.');
  if (dot == std::string::npos) {
    return std::nullopt;
  }
  const std::string stem = filename.substr(0, dot);
  if (stem.empty() ||
      !std::isdigit(static_cast<unsigned char>(stem.back()))) {
    return std::nullopt;
  }
  std::size_t begin = stem.size();
  while (begin > 0 &&
         std::isdigit(static_cast<unsigned char>(stem[begin - 1]))) {
    --begin;
  }
  try {
    return std::stoll(stem.substr(begin));
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

}  // namespace

std::vector<PcdInput> list_pcd_files(const std::filesystem::path& input_dir,
                                     const std::filesystem::path& output_pcd) {
  std::error_code output_ec;
  const auto output_canon = std::filesystem::weakly_canonical(output_pcd, output_ec);
  std::vector<PcdInput> files;
  for (const auto& entry : std::filesystem::directory_iterator(input_dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const std::string name = entry.path().filename().string();
    if (!ends_with_pcd(name)) {
      continue;
    }
    std::error_code file_ec;
    const auto file_canon = std::filesystem::weakly_canonical(entry.path(), file_ec);
    if (!output_ec && !file_ec && file_canon == output_canon) {
      continue;
    }
    PcdInput item;
    item.path = entry.path();
    if (const auto number = trailing_number(name)) {
      item.has_number = true;
      item.number = *number;
    }
    files.push_back(std::move(item));
  }
  std::sort(files.begin(), files.end(), [](const PcdInput& a, const PcdInput& b) {
    if (a.has_number != b.has_number) {
      return a.has_number && !b.has_number;
    }
    if (a.has_number && a.number != b.number) {
      return a.number < b.number;
    }
    return a.path.filename().string() < b.path.filename().string();
  });
  return files;
}

std::vector<long long> missing_frame_numbers(const std::vector<PcdInput>& files) {
  std::vector<long long> numbers;
  for (const auto& file : files) {
    if (file.has_number) {
      numbers.push_back(file.number);
    }
  }
  if (numbers.empty()) {
    return {};
  }
  std::sort(numbers.begin(), numbers.end());
  numbers.erase(std::unique(numbers.begin(), numbers.end()), numbers.end());
  std::vector<long long> missing;
  for (long long value = numbers.front(); value <= numbers.back(); ++value) {
    if (!std::binary_search(numbers.begin(), numbers.end(), value)) {
      missing.push_back(value);
    }
  }
  return missing;
}

namespace {

char type_letter(std::uint8_t datatype) {
  using Field = pcl::PCLPointField;
  switch (datatype) {
    case Field::INT8:
    case Field::INT16:
    case Field::INT32:
      return 'I';
    case Field::UINT8:
    case Field::UINT16:
    case Field::UINT32:
      return 'U';
    case Field::FLOAT32:
    case Field::FLOAT64:
      return 'F';
    default:
      return '?';
  }
}

std::uint32_t defined_point_step(const pcl::PCLPointCloud2& cloud) {
  std::uint64_t step = 0;
  for (const auto& field : cloud.fields) {
    const int size = pcl::getFieldSize(field.datatype);
    if (size <= 0 || field.count == 0) {
      return 0;
    }
    step += static_cast<std::uint64_t>(size) * static_cast<std::uint64_t>(field.count);
  }
  if (step == 0 || step > 0xffffffffu) {
    return 0;
  }
  return static_cast<std::uint32_t>(step);
}

bool same_layout(const pcl::PCLPointCloud2& reference, const pcl::PCLPointCloud2& cloud) {
  if (reference.point_step != cloud.point_step ||
      reference.fields.size() != cloud.fields.size()) {
    return false;
  }
  for (std::size_t i = 0; i < reference.fields.size(); ++i) {
    const auto& left = reference.fields[i];
    const auto& right = cloud.fields[i];
    if (left.name != right.name || left.datatype != right.datatype ||
        left.count != right.count || left.offset != right.offset) {
      return false;
    }
  }
  return true;
}

std::string describe_layout(const pcl::PCLPointCloud2& cloud) {
  std::ostringstream fields, size, type, count;
  for (std::size_t i = 0; i < cloud.fields.size(); ++i) {
    if (i != 0) {
      fields << ' ';
      size << ' ';
      type << ' ';
      count << ' ';
    }
    fields << cloud.fields[i].name;
    size << pcl::getFieldSize(cloud.fields[i].datatype);
    type << type_letter(cloud.fields[i].datatype);
    count << cloud.fields[i].count;
  }
  std::ostringstream out;
  out << "FIELDS " << fields.str() << " SIZE " << size.str()
      << " TYPE " << type.str() << " COUNT " << count.str();
  return out.str();
}

std::string field_names(const pcl::PCLPointCloud2& cloud) {
  std::ostringstream out;
  for (std::size_t i = 0; i < cloud.fields.size(); ++i) {
    if (i != 0) {
      out << ' ';
    }
    out << cloud.fields[i].name;
  }
  return out.str();
}

std::uint64_t frame_points(const pcl::PCLPointCloud2& cloud) {
  return static_cast<std::uint64_t>(cloud.width) *
         static_cast<std::uint64_t>(cloud.height);
}

struct FrameHeader {
  pcl::PCLPointCloud2 cloud;
  Eigen::Vector4f origin = Eigen::Vector4f::Zero();
  Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
};

std::string read_frame_header(const std::filesystem::path& path, FrameHeader& header) {
  pcl::PCDReader reader;
  int version = 0;
  int data_type = 0;
  unsigned int data_idx = 0;
  int rc = -1;
  try {
    rc = reader.readHeader(path.string(), header.cloud, header.origin,
                           header.orientation, version, data_type, data_idx);
  } catch (const std::exception& ex) {
    return std::string("failed to read ") + path.string() + ": " + ex.what();
  }
  header.cloud.data.clear();
  header.cloud.data.shrink_to_fit();
  const std::uint32_t defined = defined_point_step(header.cloud);
  const bool empty_ok = rc < 0 && frame_points(header.cloud) == 0 && defined != 0 &&
                        header.cloud.point_step == defined;
  if (rc < 0 && !empty_ok) {
    return "failed to read " + path.string();
  }
  if (defined == 0 || header.cloud.point_step != defined) {
    return "point layout does not match field definition: " + path.string();
  }
  return {};
}

void write_binary_pcd(const std::filesystem::path& path, const pcl::PCLPointCloud2& cloud,
                      const Eigen::Vector4f& origin,
                      const Eigen::Quaternionf& orientation) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    throw std::runtime_error("failed to open " + path.string());
  }
  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\nFIELDS";
  for (const auto& field : cloud.fields) {
    out << ' ' << field.name;
  }
  out << "\nSIZE";
  for (const auto& field : cloud.fields) {
    out << ' ' << pcl::getFieldSize(field.datatype);
  }
  out << "\nTYPE";
  for (const auto& field : cloud.fields) {
    out << ' ' << type_letter(field.datatype);
  }
  out << "\nCOUNT";
  for (const auto& field : cloud.fields) {
    out << ' ' << field.count;
  }
  const std::uint64_t points = frame_points(cloud);
  out << "\nWIDTH " << points << "\nHEIGHT 1\n";
  out << "VIEWPOINT " << origin[0] << ' ' << origin[1] << ' ' << origin[2] << ' '
      << orientation.w() << ' ' << orientation.x() << ' ' << orientation.y() << ' '
      << orientation.z() << '\n';
  out << "POINTS " << points << "\nDATA binary\n";
  if (!cloud.data.empty()) {
    out.write(reinterpret_cast<const char*>(cloud.data.data()),
              static_cast<std::streamsize>(cloud.data.size()));
  }
  out.flush();
  out.close();
  if (!out) {
    throw std::runtime_error("failed to write " + path.string());
  }
}

}  // namespace

std::string merge_pcd_directory(const std::filesystem::path& input_dir,
                                const std::filesystem::path& output_pcd,
                                MergeReport& report) {
  report = MergeReport{};
  try {
    if (!std::filesystem::is_directory(input_dir)) {
      return "input is not a directory: " + input_dir.string();
    }
    const auto parent = output_pcd.parent_path();
    if (!parent.empty() && !std::filesystem::exists(parent)) {
      return "output directory does not exist: " + parent.string();
    }
    const std::vector<PcdInput> files = list_pcd_files(input_dir, output_pcd);
    if (files.empty()) {
      return "no pcd files in " + input_dir.string();
    }

    std::vector<FrameHeader> headers;
    headers.reserve(files.size());
    std::uint64_t total_points = 0;
    for (const auto& file : files) {
      FrameHeader header;
      const std::string error = read_frame_header(file.path, header);
      if (!error.empty()) {
        return error;
      }
      if (!headers.empty() && !same_layout(headers.front().cloud, header.cloud)) {
        return "field mismatch:\n" + files.front().path.string() + " " +
               describe_layout(headers.front().cloud) + "\n" + file.path.string() + " " +
               describe_layout(header.cloud);
      }
      total_points += frame_points(header.cloud);
      headers.push_back(std::move(header));
    }
    if (total_points > std::numeric_limits<std::uint32_t>::max()) {
      return "point cloud is too large";
    }

    const std::uint32_t point_step = headers.front().cloud.point_step;
    pcl::PCLPointCloud2 merged;
    merged.fields = headers.front().cloud.fields;
    merged.height = 1;
    merged.width = static_cast<std::uint32_t>(total_points);
    merged.point_step = point_step;
    merged.row_step = static_cast<std::uint32_t>(
        static_cast<std::uint64_t>(point_step) * total_points);
    merged.is_bigendian = false;
    merged.is_dense = true;
    merged.data.resize(static_cast<std::size_t>(total_points) * point_step);

    std::size_t offset = 0;
    pcl::PCDReader reader;
    for (std::size_t i = 0; i < files.size(); ++i) {
      const std::uint64_t count = frame_points(headers[i].cloud);
      if (count == 0) {
        continue;
      }
      pcl::PCLPointCloud2 frame;
      Eigen::Vector4f origin;
      Eigen::Quaternionf orientation;
      int version = 0;
      try {
        if (reader.read(files[i].path.string(), frame, origin, orientation, version) < 0) {
          return "failed to read " + files[i].path.string();
        }
      } catch (const std::exception& ex) {
        return std::string("failed to read ") + files[i].path.string() + ": " + ex.what();
      }
      const std::uint64_t bytes = count * static_cast<std::uint64_t>(point_step);
      if (frame.data.size() != bytes || !same_layout(headers.front().cloud, frame)) {
        return "point byte size mismatch: " + files[i].path.string();
      }
      std::memcpy(merged.data.data() + offset, frame.data.data(),
                  static_cast<std::size_t>(bytes));
      offset += static_cast<std::size_t>(bytes);
    }

    const std::string temp_path = output_pcd.string() + ".tmp";
    try {
      write_binary_pcd(temp_path, merged, headers.front().origin, headers.front().orientation);
      std::filesystem::rename(temp_path, output_pcd);
    } catch (const std::exception& ex) {
      std::error_code remove_ec;
      std::filesystem::remove(output_pcd.string() + ".tmp", remove_ec);
      return ex.what();
    }

    report.file_count = files.size();
    report.point_count = total_points;
    report.fields = field_names(merged);
    report.missing_frames = missing_frame_numbers(files);
    return {};
  } catch (const std::exception& ex) {
    std::error_code remove_ec;
    std::filesystem::remove(output_pcd.string() + ".tmp", remove_ec);
    return ex.what();
  }
}
