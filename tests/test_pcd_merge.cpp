#include "pcd_merge.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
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

int main(int argc, char** argv) {
  (void)argc;
  (void)argv;
  test_list_order_and_filter();
  test_excludes_output_inside_input();
  if (g_failures != 0) {
    std::cerr << g_failures << " checks failed\n";
    return 1;
  }
  return 0;
}
