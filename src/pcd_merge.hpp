#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

struct PcdInput {
  std::filesystem::path path;
  bool has_number = false;
  long long number = 0;
};

struct MergeReport {
  std::uint64_t file_count = 0;
  std::uint64_t point_count = 0;
  std::string fields;
  std::vector<long long> missing_frames;
};

std::vector<PcdInput> list_pcd_files(const std::filesystem::path& input_dir,
                                     const std::filesystem::path& output_pcd);

std::vector<long long> missing_frame_numbers(const std::vector<PcdInput>& files);

std::string merge_pcd_directory(const std::filesystem::path& input_dir,
                                const std::filesystem::path& output_pcd,
                                MergeReport& report);
