#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace go2_registration_probe {

using PointCloud = std::vector<Eigen::Vector3d>;

struct RegistrationOptions {
  double coarse_voxel_size = 0.15;
  double fine_downsampling_resolution = 0.08;
  double max_correspondence_distance = 0.5;
  std::size_t min_coarse_inliers = 3;
  double min_coarse_inlier_ratio = 0.01;
  std::size_t min_fine_inliers = 20;
  double min_fine_inlier_ratio = 0.10;
  int num_threads = 1;
  int max_iterations = 40;
};

struct RegistrationResult {
  // Both transforms are T_target_source: they map source points into target coordinates.
  Eigen::Matrix4d coarse_transform = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  bool coarse_converged = false;
  bool fine_converged = false;
  double coarse_time_ms = 0.0;
  double fine_time_ms = 0.0;
  std::optional<double> coarse_fitness;
  std::optional<double> fine_fitness;
  double coarse_inlier_ratio = 0.0;
  double fine_inlier_ratio = 0.0;
  std::size_t coarse_inliers = 0;
  std::size_t fine_inliers = 0;
  std::size_t fine_iterations = 0;
  std::optional<double> fine_error;
  std::string rejection_reason;
};

RegistrationResult registerClouds(const Eigen::Matrix4d& initial_guess,
                                  const PointCloud& source,
                                  const PointCloud& target,
                                  const RegistrationOptions& options);

RegistrationResult registerClouds(const Eigen::Matrix4d& initial_guess,
                                  const PointCloud& source,
                                  const PointCloud& target);

}  // namespace go2_registration_probe
