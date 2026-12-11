#include "pcd_merge.hpp"

#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <Eigen/Geometry>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;

static int g_failures = 0;

#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::cerr << __FILE__ << ":" << __LINE__ << " " << #cond << "\n"; \
      ++g_failures;                                                       \
    }                                                                     \
  } while (0)

static fs::path make_temp_dir(const std::string& name) {
  const fs::path dir =
      fs::temp_directory_path() / (name + "." + std::to_string(::getpid()));
  fs::remove_all(dir);
  fs::create_directory(dir);
  return dir;
}

static void touch(const fs::path& path) {
  std::ofstream out(path, std::ios::binary);
  out << "x";
}

static void test_list_order_and_filter() {
  const fs::path root = make_temp_dir("merge_pcd_list");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  fs::create_directory(input / "nested");
  touch(input / "livox_lidar_0002.pcd");
  touch(input / "livox_lidar_0000.pcd");
  touch(input / "livox_lidar_0010.pcd");
  touch(input / "frame_10.pcd");
  touch(input / "frame_2.pcd");
  touch(input / "notes.txt");
  touch(input / "nested" / "livox_lidar_0001.pcd");
  touch(input / "plain.pcd");

  const auto files = list_pcd_files(input, root / "livox_lidar.pcd");
  CHECK(files.size() == 6);
  CHECK(files[0].path.filename() == "livox_lidar_0000.pcd");
  CHECK(files[0].has_number && files[0].number == 0);
  CHECK(files[1].path.filename() == "frame_2.pcd");
  CHECK(files[1].number == 2);
  CHECK(files[2].path.filename() == "livox_lidar_0002.pcd");
  CHECK(files[3].path.filename() == "frame_10.pcd");
  CHECK(files[3].number == 10);
  CHECK(files[4].path.filename() == "livox_lidar_0010.pcd");
  CHECK(files[5].path.filename() == "plain.pcd");
  CHECK(!files[5].has_number);

  const auto missing = missing_frame_numbers(files);
  CHECK(missing.size() == 8);
  CHECK(missing.front() == 1);
  CHECK(missing.back() == 9);
  fs::remove_all(root);
}

static void test_excludes_output_inside_input() {
  const fs::path root = make_temp_dir("merge_pcd_exclude");
  touch(root / "livox_lidar_0000.pcd");
  touch(root / "livox_lidar_0001.pcd");
  touch(root / "again.pcd");
  const auto files = list_pcd_files(root, root / "again.pcd");
  CHECK(files.size() == 2);
  CHECK(files[0].number == 0);
  CHECK(files[1].number == 1);
  fs::remove_all(root);
}

static void write_livox_binary(const fs::path& path,
                               const std::vector<std::uint8_t>& points,
                               const std::string& viewpoint = "0 0 0 1 0 0 0") {
  const int count = static_cast<int>(points.size() / 18);
  std::ofstream out(path, std::ios::binary);
  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\n";
  out << "FIELDS x y z intensity tag line\n";
  out << "SIZE 4 4 4 4 1 1\n";
  out << "TYPE F F F F U U\n";
  out << "COUNT 1 1 1 1 1 1\n";
  out << "WIDTH " << count << "\nHEIGHT 1\n";
  out << "VIEWPOINT " << viewpoint << "\n";
  out << "POINTS " << count << "\nDATA binary\n";
  out.write(reinterpret_cast<const char*>(points.data()),
            static_cast<std::streamsize>(points.size()));
}

static std::vector<std::uint8_t> load_points(const fs::path& path) {
  pcl::PCLPointCloud2 cloud;
  Eigen::Vector4f origin;
  Eigen::Quaternionf orientation;
  int version = 0;
  pcl::PCDReader reader;
  if (reader.read(path.string(), cloud, origin, orientation, version) < 0) {
    return {};
  }
  return cloud.data;
}

static void test_byte_identity_and_viewpoint() {
  const fs::path root = make_temp_dir("merge_pcd_bytes");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  std::vector<std::uint8_t> first(36, 0);
  std::vector<std::uint8_t> second(18, 0);
  for (std::size_t i = 0; i < first.size(); ++i) {
    first[i] = static_cast<std::uint8_t>(i + 1);
  }
  for (std::size_t i = 0; i < second.size(); ++i) {
    second[i] = static_cast<std::uint8_t>(100 + i);
  }
  write_livox_binary(input / "livox_lidar_0000.pcd", first, "1 2 3 1 0 0 0");
  write_livox_binary(input / "livox_lidar_0001.pcd", second, "9 9 9 1 0 0 0");
  write_livox_binary(input / "livox_lidar_0003.pcd", std::vector<std::uint8_t>{},
                     "0 0 0 1 0 0 0");

  MergeReport report;
  const fs::path output = root / "livox_lidar.pcd";
  const std::string error = merge_pcd_directory(input, output, report);
  CHECK(error.empty());
  CHECK(report.file_count == 3);
  CHECK(report.point_count == 3);
  CHECK(report.fields == "x y z intensity tag line");
  CHECK(report.missing_frames.size() == 1);
  CHECK(report.missing_frames[0] == 2);

  pcl::PCLPointCloud2 merged;
  Eigen::Vector4f origin;
  Eigen::Quaternionf orientation;
  int version = 0;
  pcl::PCDReader reader;
  CHECK(reader.read(output.string(), merged, origin, orientation, version) == 0);
  CHECK(merged.width == 3);
  CHECK(merged.height == 1);
  CHECK(merged.point_step == 18);
  CHECK(merged.data.size() == 54);
  if (merged.data.size() == 54) {
    CHECK(std::equal(first.begin(), first.end(), merged.data.begin()));
    CHECK(std::equal(second.begin(), second.end(), merged.data.begin() + 36));
  }
  CHECK(origin[0] == 1.f && origin[1] == 2.f && origin[2] == 3.f);
  CHECK(orientation.w() == 1.f);
  CHECK(!fs::exists(fs::path(output.string() + ".tmp")));
  fs::remove_all(root);
}

static void test_schema_mismatch_keeps_existing_output() {
  const fs::path root = make_temp_dir("merge_pcd_schema");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  write_livox_binary(input / "livox_lidar_0000.pcd", std::vector<std::uint8_t>(18, 1));
  std::ofstream other(input / "livox_lidar_0001.pcd", std::ios::binary);
  other << "# .PCD v0.7 - Point Cloud Data file format\n";
  other << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n";
  other << "WIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA binary\n";
  std::vector<std::uint8_t> xyz(12, 2);
  other.write(reinterpret_cast<const char*>(xyz.data()), 12);
  other.close();

  const fs::path output = root / "out.pcd";
  {
    std::ofstream keep(output, std::ios::binary);
    keep << "KEEP";
  }
  MergeReport report;
  const std::string error = merge_pcd_directory(input, output, report);
  CHECK(!error.empty());
  CHECK(error.find("livox_lidar_0000.pcd") != std::string::npos);
  CHECK(error.find("livox_lidar_0001.pcd") != std::string::npos);
  std::ifstream kept(output, std::ios::binary);
  std::string body((std::istreambuf_iterator<char>(kept)),
                   std::istreambuf_iterator<char>());
  CHECK(body == "KEEP");
  fs::remove_all(root);
}

static void test_missing_parent_is_not_created() {
  const fs::path root = make_temp_dir("merge_pcd_parent");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  write_livox_binary(input / "livox_lidar_0000.pcd", std::vector<std::uint8_t>(18, 3));
  const fs::path output = root / "missing" / "out.pcd";
  MergeReport report;
  const std::string error = merge_pcd_directory(input, output, report);
  CHECK(!error.empty());
  CHECK(!fs::exists(root / "missing"));
  fs::remove_all(root);
}

static void add_livox_fields(pcl::PCLPointCloud2& cloud) {
  const struct {
    const char* name;
    std::uint32_t offset;
    std::uint8_t datatype;
  } fields[] = {
      {"x", 0, pcl::PCLPointField::FLOAT32},
      {"y", 4, pcl::PCLPointField::FLOAT32},
      {"z", 8, pcl::PCLPointField::FLOAT32},
      {"intensity", 12, pcl::PCLPointField::FLOAT32},
      {"tag", 16, pcl::PCLPointField::UINT8},
      {"line", 17, pcl::PCLPointField::UINT8},
  };
  for (const auto& item : fields) {
    pcl::PCLPointField field;
    field.name = item.name;
    field.offset = item.offset;
    field.datatype = item.datatype;
    field.count = 1;
    cloud.fields.push_back(field);
  }
}

static void test_ascii_and_compressed() {
  const fs::path root = make_temp_dir("merge_pcd_formats");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  {
    std::ofstream out(input / "livox_lidar_0000.pcd");
    out << "# .PCD v0.7 - Point Cloud Data file format\n";
    out << "VERSION 0.7\nFIELDS x y z intensity tag line\n";
    out << "SIZE 4 4 4 4 1 1\nTYPE F F F F U U\nCOUNT 1 1 1 1 1 1\n";
    out << "WIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\n";
    out << "DATA ascii\n1 2 3 4 5 6\n";
  }
  {
    pcl::PCLPointCloud2 cloud;
    add_livox_fields(cloud);
    cloud.height = 1;
    cloud.width = 1;
    cloud.point_step = 18;
    cloud.row_step = 18;
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.data.assign(18, 0xAB);
    pcl::PCDWriter writer;
    CHECK(writer.writeBinaryCompressed((input / "livox_lidar_0001.pcd").string(), cloud,
                                       Eigen::Vector4f::Zero(),
                                       Eigen::Quaternionf::Identity()) == 0);
  }
  MergeReport report;
  const fs::path output = root / "livox_lidar.pcd";
  const std::string error = merge_pcd_directory(input, output, report);
  CHECK(error.empty());
  CHECK(report.file_count == 2);
  CHECK(report.point_count == 2);
  pcl::PCLPointCloud2 merged;
  Eigen::Vector4f origin;
  Eigen::Quaternionf orientation;
  int version = 0;
  pcl::PCDReader reader;
  CHECK(reader.read(output.string(), merged, origin, orientation, version) == 0);
  CHECK(merged.data.size() == 36);
  if (merged.data.size() == 36) {
    float x = 0;
    float y = 0;
    float z = 0;
    float intensity = 0;
    std::memcpy(&x, merged.data.data(), 4);
    std::memcpy(&y, merged.data.data() + 4, 4);
    std::memcpy(&z, merged.data.data() + 8, 4);
    std::memcpy(&intensity, merged.data.data() + 12, 4);
    CHECK(x == 1.f && y == 2.f && z == 3.f && intensity == 4.f);
    CHECK(merged.data[16] == 5);
    CHECK(merged.data[17] == 6);
    CHECK(std::all_of(merged.data.begin() + 18, merged.data.end(),
                      [](std::uint8_t value) { return value == 0xAB; }));
  }
  fs::remove_all(root);
}

static int run_cli(const std::string& bin, const fs::path& input, const fs::path& output,
                   const fs::path& stdout_path, const fs::path& stderr_path) {
  const std::string command = bin + " --input " + input.string() + " --output " +
                              output.string() + " > " + stdout_path.string() + " 2> " +
                              stderr_path.string();
  const int rc = std::system(command.c_str());
  if (rc == -1) {
    return -1;
  }
  return WEXITSTATUS(rc);
}

static std::string read_text(const fs::path& path) {
  std::ifstream in(path);
  return std::string((std::istreambuf_iterator<char>(in)),
                     std::istreambuf_iterator<char>());
}

static void test_cli_summary(const std::string& bin) {
  const fs::path root = make_temp_dir("merge_pcd_cli");
  const fs::path input = root / "frames";
  fs::create_directory(input);
  write_livox_binary(input / "livox_lidar_0000.pcd", std::vector<std::uint8_t>(18, 4));
  write_livox_binary(input / "livox_lidar_0002.pcd", std::vector<std::uint8_t>(18, 5));
  const fs::path output = root / "livox_lidar.pcd";
  const int code = run_cli(bin, input, output, root / "out.txt", root / "err.txt");
  CHECK(code == 0);
  CHECK(read_text(root / "out.txt") ==
        "files: 2\npoints: 2\nfields: x y z intensity tag line\n"
        "warning: missing frames: 1\n");
  fs::remove_all(root);
}

static void test_cli_bad_args(const std::string& bin) {
  const fs::path root = make_temp_dir("merge_pcd_args");
  const std::string command =
      bin + " --input > " + (root / "out.txt").string() + " 2> " + (root / "err.txt").string();
  const int rc = std::system(command.c_str());
  CHECK(WEXITSTATUS(rc) == 1);
  CHECK(!read_text(root / "err.txt").empty());
  fs::remove_all(root);
}

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: pcd_merge_tests <path-to-merge_pcd>\n";
    return 1;
  }
  const std::string bin = argv[1];
  test_list_order_and_filter();
  test_excludes_output_inside_input();
  test_byte_identity_and_viewpoint();
  test_schema_mismatch_keeps_existing_output();
  test_missing_parent_is_not_created();
  test_ascii_and_compressed();
  test_cli_summary(bin);
  test_cli_bad_args(bin);
  if (g_failures != 0) {
    std::cerr << g_failures << " checks failed\n";
    return 1;
  }
  return 0;
}
