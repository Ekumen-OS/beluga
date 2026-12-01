// Copyright 2024 Ekumen, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <execution>
#include <memory>
#include <vector>

#include <Eigen/Core>

#include <beluga/motion/differential_drive_model.hpp>
#include <beluga/sensor/likelihood_field_model.hpp>
#include <beluga/utility/time_stamped.hpp>

#include "beluga_ros/amcl.hpp"
#include "beluga_ros/laser_scan.hpp"
#include "beluga_ros/messages.hpp"
#include "beluga_ros/sparse_point_cloud.hpp"

namespace {

auto make_dummy_occupancy_grid() {
  constexpr std::size_t kWidth = 100;
  constexpr std::size_t kHeight = 200;

  auto message = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  message->info.resolution = 0.1F;
  message->info.width = kWidth;
  message->info.height = kHeight;
  message->info.origin.position.x = 1;
  message->info.origin.position.y = 2;
  message->info.origin.position.z = 0;
  message->data = std::vector<std::int8_t>(kWidth * kHeight);

  return beluga_ros::OccupancyGrid{message};
}

auto make_dummy_laser_scan() {
  auto message = std::make_shared<sensor_msgs::msg::LaserScan>();
  message->ranges = std::vector<float>{1., 2., 3.};
  message->range_min = 10.F;
  message->range_max = 100.F;
  return beluga_ros::LaserScan(message);
}

auto make_dummy_point_cloud() {
  auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
  message->width = 1;
  message->height = 1;
  message->is_dense = true;
  message->is_bigendian = false;

  sensor_msgs::PointCloud2Modifier modifier(*message);
  modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1);

  sensor_msgs::PointCloud2Iterator<double> iter_x(*message, "x");  // NOLINT(misc-const-correctness)
  sensor_msgs::PointCloud2Iterator<double> iter_y(*message, "y");  // NOLINT(misc-const-correctness)
  sensor_msgs::PointCloud2Iterator<double> iter_z(*message, "z");  // NOLINT(misc-const-correctness)
  *iter_x = 1.0;
  *iter_y = 0.0;
  *iter_z = 0.0;

  return beluga_ros::SparsePointCloud3f{message};
}

auto make_amcl() {
  auto map = make_dummy_occupancy_grid();
  auto params = beluga_ros::AmclParams{};
  params.max_particles = 50UL;
  return beluga_ros::Amcl{
      map,                                                                     //
      beluga::DifferentialDriveModel{beluga::DifferentialDriveModelParam{}},   //
      beluga::LikelihoodFieldModel{beluga::LikelihoodFieldModelParam{}, map},  //
      params,                                                                  //
      std::execution::seq,
  };
}

TEST(TestAmcl, InitializeWithNoParticles) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
}

TEST(TestAmcl, InitializeFromMap) {
  auto amcl = make_amcl();
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
}

TEST(TestAmcl, InitializeFromPose) {
  auto amcl = make_amcl();
  amcl.initialize(Sophus::SE2d{}, Eigen::Vector3d::Ones().asDiagonal());
  ASSERT_EQ(amcl.particles().size(), 50UL);
}

TEST(TestAmcl, UpdateWithNoParticles) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_FALSE(estimate.has_value());
}

TEST(TestAmcl, UpdateWithParticles) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
}

TEST(TestAmcl, UpdateWithParticlesAndPointCloud) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_point_cloud());
  ASSERT_TRUE(estimate.has_value());
}

TEST(TestAmcl, UpdateWithParticlesWithMotion) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
  estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{Sophus::SE2d{0.0, {1.0, 0.0}}}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
}

TEST(TestAmcl, UpdateWithParticlesNoMotion) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
  estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_FALSE(estimate.has_value());
}

TEST(TestAmcl, UpdateWithParticlesForced) {
  auto amcl = make_amcl();
  ASSERT_EQ(amcl.particles().size(), 0);
  amcl.initialize_from_map();
  ASSERT_EQ(amcl.particles().size(), 50UL);
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
  amcl.force_update();
  estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, make_dummy_laser_scan());
  ASSERT_TRUE(estimate.has_value());
}

TEST(TestAmcl, RandomProbabilityEstimatorReset) {
  constexpr std::size_t kWidth = 10;
  constexpr std::size_t kHeight = 10;

  auto message = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  message->info.resolution = 1.0F;
  message->info.width = kWidth;
  message->info.height = kHeight;
  message->info.origin.position.x = 0.0;
  message->info.origin.position.y = 0.0;
  message->info.origin.position.z = 0.0;
  message->data = std::vector<std::int8_t>(kWidth * kHeight, 0);
  message->data[5 * kWidth + 5] = 100;  // Add an obstacle at (5, 5)

  auto map = beluga_ros::OccupancyGrid{message};

  auto params = beluga_ros::AmclParams{};
  params.max_particles = 50UL;
  params.alpha_slow = 0.001;
  params.alpha_fast = 0.1;
  params.resample_interval = 1;

  auto amcl = beluga_ros::Amcl{
      map,
      beluga::DifferentialDriveModel{beluga::DifferentialDriveModelParam{}},
      beluga::LikelihoodFieldModel{beluga::LikelihoodFieldModelParam{}, map},
      params,
      std::execution::seq,
  };

  // Cluster particles near (4, 5) pointing towards the obstacle at (5, 5)
  amcl.initialize(Sophus::SE2d{0.0, {4.0, 5.0}}, (Eigen::Vector3d::Ones() * 0.01).asDiagonal());

  auto good_scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  good_scan_msg->ranges = std::vector<float>{1.0F};  // Exact distance to the obstacle
  good_scan_msg->range_min = 0.0F;
  good_scan_msg->range_max = 100.F;
  amcl.force_update();
  amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, beluga_ros::LaserScan(good_scan_msg));

  auto bad_scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();
  bad_scan_msg->ranges = std::vector<float>{99.0F};  // Complete miss
  bad_scan_msg->range_min = 0.0F;
  bad_scan_msg->range_max = 100.F;
  amcl.force_update();
  auto estimate = amcl.update(beluga::TimeStamped<Sophus::SE2d>{}, beluga_ros::LaserScan(bad_scan_msg));
  ASSERT_TRUE(estimate.has_value());
}

}  // namespace
