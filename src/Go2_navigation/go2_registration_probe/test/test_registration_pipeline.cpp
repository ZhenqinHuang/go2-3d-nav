#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "go2_registration_probe/registration_pipeline.hpp"

namespace {

go2_registration_probe::PointCloud makeAsymmetricCloud() {
  go2_registration_probe::PointCloud cloud;
  std::uint32_t state = 0x12345678U;
  const auto uniform = [&state]() {
    state = 1664525U * state + 1013904223U;
    return static_cast<double>(state >> 8U) / 16777216.0;
  };
  for (int index = 0; index < 700; ++index) {
    const double x = 5.5 * uniform();
    const double y = 3.7 * uniform();
    cloud.emplace_back(x, y, 0.015 * std::sin(0.7 * x + 1.3 * y));
  }
  for (int index = 0; index < 500; ++index) {
    const double y = 3.7 * uniform();
    const double z = 2.4 * uniform();
    cloud.emplace_back(0.012 * std::sin(1.9 * y), y, z);
  }
  for (int index = 0; index < 450; ++index) {
    const double x = 5.5 * uniform();
    const double z = 2.4 * uniform();
    cloud.emplace_back(x, 3.7 + 0.01 * std::cos(1.7 * x), z);
  }
  for (int index = 0; index < 350; ++index) {
    const double u = uniform();
    const double v = uniform();
    const double x = 1.1 + 2.0 * u;
    const double y = 0.5 + 1.2 * v;
    cloud.emplace_back(x, y, 0.25 + 0.45 * u + 0.18 * v);
  }
  return cloud;
}

}  // namespace

TEST(RegistrationPipeline, RecoversKnownTransform) {
  const auto target = makeAsymmetricCloud();
  Eigen::Matrix4d expected = Eigen::Matrix4d::Identity();
  expected.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  expected(0, 3) = 1.0;
  expected(1, 3) = 0.0;
  expected(2, 3) = 0.0;

  go2_registration_probe::PointCloud source;
  source.reserve(target.size());
  const Eigen::Matrix4d inverse = expected.inverse();
  for (const auto& point : target) {
    source.push_back((inverse * point.homogeneous()).head<3>());
  }

  for (int run = 0; run < 3; ++run) {
    const auto result = go2_registration_probe::registerClouds(
        Eigen::Matrix4d::Identity(), source, target);
    EXPECT_TRUE(result.coarse_converged);
    EXPECT_TRUE(result.fine_converged);

    const double translation_error =
        (result.transform.block<3, 1>(0, 3) - expected.block<3, 1>(0, 3)).norm();
    const double estimated_yaw =
        std::atan2(result.transform(1, 0), result.transform(0, 0));
    const double yaw_error_deg = std::abs(estimated_yaw - M_PI / 6.0) * 180.0 / M_PI;
    EXPECT_LT(translation_error, 0.05);
    EXPECT_LT(yaw_error_deg, 1.0);
    EXPECT_GT(result.coarse_time_ms, 0.0);
    EXPECT_GT(result.fine_time_ms, 0.0);
    EXPECT_TRUE(result.rejection_reason.empty());
  }
}

TEST(RegistrationPipeline, RejectsInvalidNumericOptions) {
  const auto cloud = makeAsymmetricCloud();
  go2_registration_probe::RegistrationOptions options;

  const auto expect_rejected = [&](const go2_registration_probe::RegistrationOptions& invalid) {
    const auto result = go2_registration_probe::registerClouds(
        Eigen::Matrix4d::Identity(), cloud, cloud, invalid);
    EXPECT_FALSE(result.coarse_converged);
    EXPECT_FALSE(result.fine_converged);
    EXPECT_FALSE(result.rejection_reason.empty());
  };

  options.coarse_voxel_size = -0.1;
  expect_rejected(options);
  options = {};
  options.fine_downsampling_resolution = std::numeric_limits<double>::quiet_NaN();
  expect_rejected(options);
  options = {};
  options.max_correspondence_distance = std::numeric_limits<double>::infinity();
  expect_rejected(options);
  options = {};
  options.min_coarse_inlier_ratio = -0.01;
  expect_rejected(options);
  options = {};
  options.min_coarse_inlier_ratio = std::numeric_limits<double>::quiet_NaN();
  expect_rejected(options);
  options = {};
  options.min_fine_inlier_ratio = 1.01;
  expect_rejected(options);
  options = {};
  options.min_fine_inlier_ratio = std::numeric_limits<double>::infinity();
  expect_rejected(options);
  options = {};
  options.min_coarse_inliers = 0;
  expect_rejected(options);
  options = {};
  options.min_fine_inliers = 0;
  expect_rejected(options);
  options = {};
  options.num_threads = 0;
  expect_rejected(options);
  options = {};
  options.max_iterations = -1;
  expect_rejected(options);
}

TEST(RegistrationPipeline, RejectsNonFiniteAndNonRigidInitialTransforms) {
  const auto cloud = makeAsymmetricCloud();
  const auto expect_rejected = [&](Eigen::Matrix4d initial) {
    const auto result = go2_registration_probe::registerClouds(initial, cloud, cloud);
    EXPECT_FALSE(result.coarse_converged);
    EXPECT_FALSE(result.fine_converged);
    EXPECT_FALSE(result.rejection_reason.empty());
  };

  Eigen::Matrix4d initial = Eigen::Matrix4d::Identity();
  initial(0, 3) = std::numeric_limits<double>::quiet_NaN();
  expect_rejected(initial);
  initial = Eigen::Matrix4d::Identity();
  initial(3, 0) = 0.1;
  expect_rejected(initial);
  initial = Eigen::Matrix4d::Identity();
  initial(0, 0) = 2.0;
  expect_rejected(initial);
  initial = Eigen::Matrix4d::Identity();
  initial(0, 0) = -1.0;
  expect_rejected(initial);
}
