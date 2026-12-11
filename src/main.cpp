#include "pcd_merge.hpp"

#include <iostream>
#include <string>

namespace {

void print_usage() {
  std::cerr << "usage: merge_pcd --input <dir> --output <file.pcd>\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string input;
  std::string output;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--input") {
      if (i + 1 >= argc) {
        print_usage();
        return 1;
      }
      input = argv[++i];
    } else if (arg == "--output") {
      if (i + 1 >= argc) {
        print_usage();
        return 1;
      }
      output = argv[++i];
    } else {
      std::cerr << "unrecognized argument: " << arg << "\n";
      return 1;
    }
  }
  if (input.empty() || output.empty()) {
    print_usage();
    return 1;
  }

  MergeReport report;
  const std::string error = merge_pcd_directory(input, output, report);
  if (!error.empty()) {
    std::cerr << error << "\n";
    return 1;
  }
  std::cout << "files: " << report.file_count << "\n";
  std::cout << "points: " << report.point_count << "\n";
  std::cout << "fields: " << report.fields << "\n";
  if (!report.missing_frames.empty()) {
    std::cout << "warning: missing frames: " << report.missing_frames[0];
    for (std::size_t i = 1; i < report.missing_frames.size(); ++i) {
      std::cout << "," << report.missing_frames[i];
    }
    std::cout << "\n";
  }
  return 0;
}
