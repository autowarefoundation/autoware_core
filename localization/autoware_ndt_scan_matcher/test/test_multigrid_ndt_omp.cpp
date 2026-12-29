// Copyright 2026 Autoware Foundation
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

// The gradient and the hessian of the NDT score must be its derivatives w.r.t. the pose.

#include <Eigen/Geometry>

#include <autoware/ndt_scan_matcher/ndt_omp/multigrid_ndt_omp.h>
#include <gtest/gtest.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <memory>
#include <random>

namespace
{

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

struct Derivatives
{
  double score;
  Vector6d gradient;
  Matrix6d hessian;
};

class Ndt : public pclomp::MultiGridNormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>
{
public:
  // p: x, y, z, roll, pitch, yaw
  Derivatives derivatives(const PointCloud::Ptr & scan, Vector6d p)
  {
    const Eigen::Affine3d pose = Eigen::Translation3d(p.head<3>()) *
                                 Eigen::AngleAxisd(p[3], Eigen::Vector3d::UnitX()) *
                                 Eigen::AngleAxisd(p[4], Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(p[5], Eigen::Vector3d::UnitZ());
    PointCloud scan_in_map;
    for (const auto & point : *scan) {
      const Eigen::Vector3d x = pose * point.getVector3fMap().cast<double>();
      scan_in_map.emplace_back(
        static_cast<float>(x[0]), static_cast<float>(x[1]), static_cast<float>(x[2]));
    }
    Derivatives result{};
    result.score = computeDerivatives(result.gradient, result.hessian, scan_in_map, p, scan);
    return result;
  }
};

PointCloud::Ptr make_cluster(const Eigen::Vector3f & center, const float half_width, const int size)
{
  std::mt19937 engine(0);  // NOLINT(cert-msc32-c, cert-msc51-cpp)
  std::uniform_real_distribution<float> offset(-half_width, half_width);
  auto cloud = std::make_shared<PointCloud>();
  for (int i = 0; i < size; ++i) {
    cloud->emplace_back(
      center[0] + offset(engine), center[1] + 0.5F * offset(engine),
      center[2] + 0.7F * offset(engine));
  }
  return cloud;
}

}  // namespace

TEST(MultigridNdtOmp, DerivativesAgreeWithFiniteDifferences)
{
  pclomp::NdtParams params{};
  params.trans_epsilon = 0.01;
  params.step_size = 0.1;
  params.resolution = 2.0F;
  params.max_iterations = 1;
  params.num_threads = 1;

  // Two voxels, on both sides of x = 2. Every scan point stays within the search radius of both, so
  // the score is a smooth function of the pose.
  Ndt ndt;
  ndt.set_params(params);
  auto map = make_cluster({1.4F, 1.0F, 1.0F}, 0.5F, 100);
  *map += *make_cluster({2.6F, 1.1F, 0.9F}, 0.4F, 100);
  ndt.add_target(map, "a");
  ndt.create_voxel_kdtree();
  const auto scan = make_cluster({1.8F, 0.9F, 1.2F}, 0.4F, 50);
  PointCloud output;
  ndt.align(output, Eigen::Matrix4f::Identity(), scan);  // sets the constants of the score

  Vector6d p;
  p << 0.1, 0.05, -0.1, 0.05, -0.07, 0.1;
  const Derivatives actual = ndt.derivatives(scan, p);
  ASSERT_GT(actual.score, 0.0);

  constexpr double step = 1e-3;
  Vector6d gradient;
  Matrix6d hessian;
  for (int i = 0; i < 6; ++i) {
    const Derivatives plus = ndt.derivatives(scan, p + step * Vector6d::Unit(i));
    const Derivatives minus = ndt.derivatives(scan, p - step * Vector6d::Unit(i));
    gradient[i] = (plus.score - minus.score) / (2 * step);
    hessian.col(i) = (plus.gradient - minus.gradient) / (2 * step);
  }
  EXPECT_LT((actual.gradient - gradient).norm(), 1e-3 * gradient.norm());
  EXPECT_LT((actual.hessian - hessian).norm(), 1e-3 * hessian.norm());
}
