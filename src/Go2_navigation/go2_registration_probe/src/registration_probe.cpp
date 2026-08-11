#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/common/point_tests.h>
#include <pcl/point_types.h>

#include "go2_registration_probe/registration_pipeline.hpp"

namespace {

using go2_registration_probe::RegistrationOptions;

std::string requireValue(int& index, int argc, char** argv) {
  if (++index >= argc) {
    throw std::runtime_error(std::string("missing value for ") + argv[index - 1]);
  }
  return argv[index];
}

double parseFiniteDouble(const std::string& text, const std::string& flag);

Eigen::Matrix4d parseTransform(const std::string& text) {
  Eigen::Matrix4d transform;
  std::stringstream stream(text);
  std::string item;
  for (int index = 0; index < 16; ++index) {
    if (!std::getline(stream, item, ',')) {
      throw std::runtime_error("--initial-pose requires 16 comma-separated row-major values");
    }
    transform(index / 4, index % 4) = parseFiniteDouble(item, "--initial-pose");
  }
  if (std::getline(stream, item, ',')) {
    throw std::runtime_error("--initial-pose has more than 16 values");
  }
  return transform;
}

double parseFiniteDouble(const std::string& text, const std::string& flag) {
  std::size_t parsed = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &parsed);
  } catch (const std::exception&) {
    throw std::runtime_error(flag + " requires a finite numeric value");
  }
  if (parsed != text.size() || !std::isfinite(value)) {
    throw std::runtime_error(flag + " requires a finite numeric value");
  }
  return value;
}

std::size_t parseSize(const std::string& text, const std::string& flag) {
  if (text.empty() || text.front() == '-') {
    throw std::runtime_error(flag + " requires a non-negative integer");
  }
  std::size_t parsed = 0;
  unsigned long long value = 0;
  try {
    value = std::stoull(text, &parsed);
  } catch (const std::exception&) {
    throw std::runtime_error(flag + " requires a non-negative integer");
  }
  if (parsed != text.size() || value > std::numeric_limits<std::size_t>::max()) {
    throw std::runtime_error(flag + " requires a non-negative integer");
  }
  return static_cast<std::size_t>(value);
}

int parseInt(const std::string& text, const std::string& flag) {
  std::size_t parsed = 0;
  long long value = 0;
  try {
    value = std::stoll(text, &parsed);
  } catch (const std::exception&) {
    throw std::runtime_error(flag + " requires an integer");
  }
  if (parsed != text.size() || value < std::numeric_limits<int>::min() ||
      value > std::numeric_limits<int>::max()) {
    throw std::runtime_error(flag + " requires an integer");
  }
  return static_cast<int>(value);
}

go2_registration_probe::PointCloud loadCloud(const std::string& path) {
  pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
  if (pcl::io::loadPCDFile(path, pcl_cloud) != 0) {
    throw std::runtime_error("failed to load PCD: " + path);
  }
  go2_registration_probe::PointCloud cloud;
  cloud.reserve(pcl_cloud.size());
  for (const auto& point : pcl_cloud) {
    if (pcl::isFinite(point)) {
      cloud.emplace_back(point.x, point.y, point.z);
    }
  }
  return cloud;
}

std::string escapeJson(const std::string& value) {
  std::string escaped;
  static constexpr char hex[] = "0123456789abcdef";
  for (const unsigned char character : value) {
    switch (character) {
      case '"': escaped += "\\\""; break;
      case '\\': escaped += "\\\\"; break;
      case '\b': escaped += "\\b"; break;
      case '\f': escaped += "\\f"; break;
      case '\n': escaped += "\\n"; break;
      case '\r': escaped += "\\r"; break;
      case '\t': escaped += "\\t"; break;
      default:
        if (character < 0x20) {
          escaped += "\\u00";
          escaped.push_back(hex[(character >> 4) & 0x0f]);
          escaped.push_back(hex[character & 0x0f]);
        } else {
          escaped.push_back(static_cast<char>(character));
        }
    }
  }
  return escaped;
}

void writeMatrix(std::ostream& output, const Eigen::Matrix4d& transform) {
  output << '[';
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      if (row != 0 || column != 0) {
        output << ',';
      }
      output << transform(row, column);
    }
  }
  output << ']';
}

void writeOptional(std::ostream& output, const std::optional<double>& value) {
  if (value) {
    output << *value;
  } else {
    output << "null";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string source_path;
  std::string target_path;
  Eigen::Matrix4d initial_pose = Eigen::Matrix4d::Identity();
  RegistrationOptions options;
  try {
    for (int index = 1; index < argc; ++index) {
      const std::string flag = argv[index];
      if (flag == "--source") {
        source_path = requireValue(index, argc, argv);
      } else if (flag == "--target") {
        target_path = requireValue(index, argc, argv);
      } else if (flag == "--initial-pose") {
        initial_pose = parseTransform(requireValue(index, argc, argv));
      } else if (flag == "--coarse-voxel-size") {
        options.coarse_voxel_size = parseFiniteDouble(requireValue(index, argc, argv), flag);
      } else if (flag == "--fine-downsampling-resolution") {
        options.fine_downsampling_resolution =
            parseFiniteDouble(requireValue(index, argc, argv), flag);
      } else if (flag == "--max-correspondence-distance") {
        options.max_correspondence_distance =
            parseFiniteDouble(requireValue(index, argc, argv), flag);
      } else if (flag == "--min-coarse-inliers") {
        options.min_coarse_inliers = parseSize(requireValue(index, argc, argv), flag);
      } else if (flag == "--min-coarse-inlier-ratio") {
        options.min_coarse_inlier_ratio =
            parseFiniteDouble(requireValue(index, argc, argv), flag);
      } else if (flag == "--min-fine-inliers") {
        options.min_fine_inliers = parseSize(requireValue(index, argc, argv), flag);
      } else if (flag == "--min-fine-inlier-ratio") {
        options.min_fine_inlier_ratio =
            parseFiniteDouble(requireValue(index, argc, argv), flag);
      } else if (flag == "--num-threads") {
        options.num_threads = parseInt(requireValue(index, argc, argv), flag);
      } else if (flag == "--max-iterations") {
        options.max_iterations = parseInt(requireValue(index, argc, argv), flag);
      } else {
        throw std::runtime_error("unknown argument: " + flag);
      }
    }
    if (source_path.empty() || target_path.empty()) {
      throw std::runtime_error("--source and --target are required");
    }

    const auto result = go2_registration_probe::registerClouds(
        initial_pose, loadCloud(source_path), loadCloud(target_path), options);
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
              << "{\"transform_direction\":\"source_to_target\""
              << ",\"coarse_converged\":" << (result.coarse_converged ? "true" : "false")
              << ",\"fine_converged\":" << (result.fine_converged ? "true" : "false")
              << ",\"coarse_transform\":";
    writeMatrix(std::cout, result.coarse_transform);
    std::cout << ",\"transform\":";
    writeMatrix(std::cout, result.transform);
    std::cout << ",\"coarse_time_ms\":" << result.coarse_time_ms
              << ",\"fine_time_ms\":" << result.fine_time_ms
              << ",\"coarse_fitness\":";
    writeOptional(std::cout, result.coarse_fitness);
    std::cout << ",\"coarse_fitness_definition\":\"unavailable_from_kiss_matcher_api\""
              << ",\"fine_fitness\":";
    writeOptional(std::cout, result.fine_fitness);
    std::cout << ",\"fine_fitness_definition\":\"optimizer_error_per_inlier_not_euclidean_rmse\""
              << ",\"fine_error\":";
    writeOptional(std::cout, result.fine_error);
    std::cout << ",\"coarse_inliers\":" << result.coarse_inliers
              << ",\"coarse_inlier_ratio\":" << result.coarse_inlier_ratio
              << ",\"fine_inliers\":" << result.fine_inliers
              << ",\"fine_inlier_ratio\":" << result.fine_inlier_ratio
              << ",\"fine_iterations\":" << result.fine_iterations
              << ",\"rejection_reason\":\"" << escapeJson(result.rejection_reason) << "\""
              << ",\"thresholds\":{\"coarse_voxel_size\":" << options.coarse_voxel_size
              << ",\"fine_downsampling_resolution\":"
              << options.fine_downsampling_resolution
              << ",\"max_correspondence_distance\":" << options.max_correspondence_distance
              << ",\"min_coarse_inliers\":" << options.min_coarse_inliers
              << ",\"min_coarse_inlier_ratio\":" << options.min_coarse_inlier_ratio
              << ",\"min_fine_inliers\":" << options.min_fine_inliers
              << ",\"min_fine_inlier_ratio\":" << options.min_fine_inlier_ratio
              << ",\"num_threads\":" << options.num_threads
              << ",\"max_iterations\":" << options.max_iterations << "}}\n";
    return result.coarse_converged && result.fine_converged ? EXIT_SUCCESS : 3;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
