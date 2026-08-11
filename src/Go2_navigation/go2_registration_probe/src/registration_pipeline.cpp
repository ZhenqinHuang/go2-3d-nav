#include "go2_registration_probe/registration_pipeline.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <utility>

#include <kiss_matcher/KISSMatcher.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace go2_registration_probe {
namespace {

bool validPoint(const Eigen::Vector3d& point) {
  return point.array().isFinite().all();
}

bool validTransform(const Eigen::Matrix4d& transform) {
  const Eigen::RowVector4d homogeneous_row(0.0, 0.0, 0.0, 1.0);
  if (!transform.array().isFinite().all() ||
      (transform.row(3) - homogeneous_row).norm() >= 1e-9) {
    return false;
  }
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  return (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(rotation.determinant() - 1.0) < 1e-6;
}

bool validPositive(double value) {
  return std::isfinite(value) && value > 0.0;
}

bool validRatio(double value) {
  return std::isfinite(value) && value >= 0.0 && value <= 1.0;
}

bool validRegistrationOptions(const RegistrationOptions& options) {
  return validPositive(options.coarse_voxel_size) &&
         validPositive(options.fine_downsampling_resolution) &&
         validPositive(options.max_correspondence_distance) &&
         options.min_coarse_inliers > 0 && validRatio(options.min_coarse_inlier_ratio) &&
         options.min_fine_inliers > 0 && validRatio(options.min_fine_inlier_ratio) &&
         options.num_threads > 0 && options.max_iterations > 0;
}

PointCloud voxelDownsampleForFine(const PointCloud& input, double leaf_size) {
  constexpr std::int64_t coordinate_offset = 1 << 20;
  constexpr std::int64_t coordinate_min = -coordinate_offset;
  constexpr std::int64_t coordinate_max = coordinate_offset - 1;
  constexpr std::uint64_t coordinate_mask = (1ULL << 21) - 1;

  std::vector<std::pair<std::uint64_t, std::size_t>> keyed_points;
  keyed_points.reserve(input.size());
  const double inverse_leaf_size = 1.0 / leaf_size;
  for (std::size_t index = 0; index < input.size(); ++index) {
    std::int64_t coordinate[3];
    for (int axis = 0; axis < 3; ++axis) {
      const double scaled = std::floor(input[index][axis] * inverse_leaf_size);
      if (scaled < coordinate_min || scaled > coordinate_max) {
        throw std::runtime_error("fine voxel coordinate exceeds the supported 21-bit range");
      }
      coordinate[axis] = static_cast<std::int64_t>(scaled) + coordinate_offset;
    }
    const std::uint64_t key =
        (static_cast<std::uint64_t>(coordinate[0]) & coordinate_mask) |
        ((static_cast<std::uint64_t>(coordinate[1]) & coordinate_mask) << 21) |
        ((static_cast<std::uint64_t>(coordinate[2]) & coordinate_mask) << 42);
    keyed_points.emplace_back(key, index);
  }
  std::sort(keyed_points.begin(), keyed_points.end());

  PointCloud sampled;
  sampled.reserve(keyed_points.size());
  for (std::size_t begin = 0; begin < keyed_points.size();) {
    std::size_t end = begin;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    while (end < keyed_points.size() && keyed_points[end].first == keyed_points[begin].first) {
      sum += input[keyed_points[end].second];
      ++end;
    }
    sampled.push_back(sum / static_cast<double>(end - begin));
    begin = end;
  }
  return sampled;
}

}  // namespace

RegistrationResult registerClouds(const Eigen::Matrix4d& initial_guess,
                                  const PointCloud& source,
                                  const PointCloud& target,
                                  const RegistrationOptions& options) {
  RegistrationResult result;
  if (source.size() < 20 || target.size() < 20) {
    result.rejection_reason = "source and target must each contain at least 20 points";
    return result;
  }
  if (!validTransform(initial_guess) ||
      !std::all_of(source.begin(), source.end(), validPoint) ||
      !std::all_of(target.begin(), target.end(), validPoint)) {
    result.rejection_reason = "input contains a non-finite point or transform";
    return result;
  }
  if (!validRegistrationOptions(options)) {
    result.rejection_reason = "registration options contain an invalid value";
    return result;
  }

  try {
    {
      std::vector<Eigen::Vector3f> guessed_source;
      std::vector<Eigen::Vector3f> target_float;
      guessed_source.reserve(source.size());
      target_float.reserve(target.size());
      for (const auto& point : source) {
        guessed_source.push_back((initial_guess * point.homogeneous()).head<3>().cast<float>());
      }
      for (const auto& point : target) {
        target_float.push_back(point.cast<float>());
      }

      const auto coarse_start = std::chrono::steady_clock::now();
      kiss_matcher::KISSMatcher matcher(static_cast<float>(options.coarse_voxel_size));
      const auto coarse = matcher.estimate(guessed_source, target_float);
      result.coarse_time_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - coarse_start).count();
      result.coarse_inliers = matcher.getNumFinalInliers();
      const auto coarse_candidates = matcher.getInitialCorrespondences().size();
      if (coarse_candidates > 0) {
        result.coarse_inlier_ratio =
            static_cast<double>(result.coarse_inliers) / static_cast<double>(coarse_candidates);
      }
      // KISS-Matcher exposes validity, inliers and stage timing, but no fitness value.
      result.coarse_fitness = std::nullopt;
      Eigen::Matrix4d coarse_adjustment = Eigen::Matrix4d::Identity();
      coarse_adjustment.block<3, 3>(0, 0) = coarse.rotation;
      coarse_adjustment.block<3, 1>(0, 3) = coarse.translation;
      const Eigen::Matrix4d coarse_transform = coarse_adjustment * initial_guess;
      if (!coarse.valid || !std::isfinite(result.coarse_time_ms) ||
          result.coarse_time_ms < 0.0 || coarse_candidates == 0 ||
          result.coarse_inliers > coarse_candidates ||
          !validRatio(result.coarse_inlier_ratio) || !validTransform(coarse_transform)) {
        result.rejection_reason = "invalid KISS-Matcher metrics or transform";
        return result;
      }
      result.coarse_transform = coarse_transform;
      result.coarse_converged =
          result.coarse_inliers >= options.min_coarse_inliers &&
          result.coarse_inlier_ratio >= options.min_coarse_inlier_ratio;
      if (!result.coarse_converged) {
        result.rejection_reason = "KISS-Matcher coarse inlier gate failed";
        return result;
      }
    }
    // KISS coarse allocations are released before fine preprocessing.

    small_gicp::RegistrationSetting setting;
    setting.type = small_gicp::RegistrationSetting::GICP;
    setting.downsampling_resolution = options.fine_downsampling_resolution;
    setting.max_correspondence_distance = options.max_correspondence_distance;
    setting.num_threads = options.num_threads;
    setting.max_iterations = options.max_iterations;
    const auto fine_start = std::chrono::steady_clock::now();
    std::shared_ptr<small_gicp::PointCloud> target_points;
    std::shared_ptr<small_gicp::PointCloud> source_points;
    {
      const auto target_fine = voxelDownsampleForFine(target, options.fine_downsampling_resolution);
      target_points = std::make_shared<small_gicp::PointCloud>(target_fine);
    }
    {
      const auto source_fine = voxelDownsampleForFine(source, options.fine_downsampling_resolution);
      source_points = std::make_shared<small_gicp::PointCloud>(source_fine);
    }
    auto target_tree =
        std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target_points);
    auto source_tree =
        std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(source_points);
    if (options.num_threads == 1) {
      small_gicp::estimate_normals_covariances(*target_points, *target_tree, 10);
      small_gicp::estimate_normals_covariances(*source_points, *source_tree, 10);
    } else {
      small_gicp::estimate_normals_covariances_omp(
          *target_points, *target_tree, 10, options.num_threads);
      small_gicp::estimate_normals_covariances_omp(
          *source_points, *source_tree, 10, options.num_threads);
    }
    source_tree.reset();
    const auto fine_result = small_gicp::align(
        *target_points, *source_points, *target_tree,
        Eigen::Isometry3d(result.coarse_transform), setting);
    result.fine_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - fine_start)
            .count();
    const Eigen::Matrix4d fine_transform = fine_result.T_target_source.matrix();
    const std::size_t fine_inliers = fine_result.num_inliers;
    const std::size_t fine_iterations = fine_result.iterations;
    const double fine_error = fine_result.error;
    const double fine_inlier_ratio = source_points->empty()
                                         ? 0.0
                                         : static_cast<double>(fine_inliers) /
                                               static_cast<double>(source_points->size());
    if (!std::isfinite(result.fine_time_ms) || result.fine_time_ms < 0.0 ||
        !validTransform(fine_transform) || !std::isfinite(fine_error) || fine_error < 0.0 ||
        fine_inliers > source_points->size() ||
        fine_iterations > static_cast<std::size_t>(options.max_iterations) ||
        !validRatio(fine_inlier_ratio)) {
      result.rejection_reason = "invalid small_gicp metrics or transform";
      return result;
    }
    result.transform = fine_transform;
    result.fine_inliers = fine_inliers;
    result.fine_iterations = fine_iterations;
    result.fine_error = fine_error;
    result.fine_inlier_ratio = fine_inlier_ratio;
    if (fine_result.num_inliers > 0) {
      // This is the small_gicp optimizer error per inlier, not Euclidean RMSE.
      result.fine_fitness =
          fine_error / static_cast<double>(fine_inliers);
    }
    result.fine_converged =
        fine_result.converged && result.fine_inliers >= options.min_fine_inliers &&
        result.fine_inlier_ratio >= options.min_fine_inlier_ratio;
    if (!result.fine_converged) {
      result.rejection_reason = fine_result.converged
                                    ? "small_gicp fine inlier gate failed"
                                    : "small_gicp did not converge";
    }
    return result;
  } catch (const std::exception& error) {
    result.rejection_reason = std::string("registration exception: ") + error.what();
    return result;
  }
}

RegistrationResult registerClouds(const Eigen::Matrix4d& initial_guess,
                                  const PointCloud& source,
                                  const PointCloud& target) {
  return registerClouds(initial_guess, source, target, RegistrationOptions{});
}

}  // namespace go2_registration_probe
