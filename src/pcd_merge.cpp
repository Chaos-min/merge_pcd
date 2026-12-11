#include "pcd_merge.hpp"

#include <algorithm>
#include <cctype>
#include <optional>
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

std::string merge_pcd_directory(const std::filesystem::path&,
                                const std::filesystem::path&,
                                MergeReport& report) {
  report = MergeReport{};
  return "not implemented";
}
