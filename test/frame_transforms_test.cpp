#include <cassert>
#include <cmath>
#include <iostream>

#include "utils/frame_transforms.h"

namespace {

constexpr double kTolerance = 1e-9;

void expectNear(double actual, double expected) {
  assert(std::fabs(actual - expected) < kTolerance);
}

void testBodyToStateDerivation() {
  const tf2::Transform body_to_lidar =
      fast_livo::frame_transforms::makeTransform(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.25, 0.0, 0.20));
  const tf2::Transform state_to_lidar = fast_livo::frame_transforms::makeTransform(
      Eigen::Matrix3d::Identity(), Eigen::Vector3d(-0.011, -0.02329, 0.04412));

  const tf2::Transform body_to_state = fast_livo::frame_transforms::deriveBodyToState(body_to_lidar, state_to_lidar);
  expectNear(body_to_state.getOrigin().x(), 0.261);
  expectNear(body_to_state.getOrigin().y(), 0.02329);
  expectNear(body_to_state.getOrigin().z(), 0.15588);

  const tf2::Transform reconstructed_body_to_lidar = body_to_state * state_to_lidar;
  assert(fast_livo::frame_transforms::translationVector(reconstructed_body_to_lidar)
             .isApprox(Eigen::Vector3d(0.25, 0.0, 0.20), kTolerance));
}

void testBodyToStateDerivationWithRotation() {
  const Eigen::Matrix3d body_to_lidar_rotation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d state_to_lidar_rotation = Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const tf2::Transform body_to_lidar =
      fast_livo::frame_transforms::makeTransform(body_to_lidar_rotation, Eigen::Vector3d(0.25, -0.08, 0.20));
  const tf2::Transform state_to_lidar =
      fast_livo::frame_transforms::makeTransform(state_to_lidar_rotation, Eigen::Vector3d(-0.011, -0.02329, 0.04412));

  const tf2::Transform body_to_state = fast_livo::frame_transforms::deriveBodyToState(body_to_lidar, state_to_lidar);
  const tf2::Transform reconstructed_body_to_lidar = body_to_state * state_to_lidar;
  assert(fast_livo::frame_transforms::rotationMatrix(reconstructed_body_to_lidar)
             .isApprox(body_to_lidar_rotation, kTolerance));
  assert(fast_livo::frame_transforms::translationVector(reconstructed_body_to_lidar)
             .isApprox(Eigen::Vector3d(0.25, -0.08, 0.20), kTolerance));
}

void testPoseCovarianceLeverArm() {
  Eigen::Matrix<double, 6, 6> state_covariance = Eigen::Matrix<double, 6, 6>::Zero();
  state_covariance.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  const tf2::Transform state_to_output =
      fast_livo::frame_transforms::makeTransform(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0));

  const auto output_covariance = fast_livo::frame_transforms::transformPoseCovariance(
      state_covariance, Eigen::Matrix3d::Identity(), state_to_output);
  expectNear(output_covariance(0, 0), 4.0);
  expectNear(output_covariance(1, 1), 8.0);
  expectNear(output_covariance(2, 2), 8.0);
  expectNear(output_covariance(3, 3), 1.0);
  expectNear(output_covariance(4, 4), 2.0);
  expectNear(output_covariance(5, 5), 3.0);
  assert(output_covariance.isApprox(output_covariance.transpose(), kTolerance));
}

void testRigidBodyTwistLeverArm() {
  const tf2::Transform state_to_output =
      fast_livo::frame_transforms::makeTransform(Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0));
  const auto output_twist = fast_livo::frame_transforms::transformRigidBodyTwist(
      Eigen::Vector3d(3.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 2.0), Eigen::Matrix3d::Identity(), state_to_output);

  assert(output_twist.linear.isApprox(Eigen::Vector3d(3.0, 2.0, 0.0), kTolerance));
  assert(output_twist.angular.isApprox(Eigen::Vector3d(0.0, 0.0, 2.0), kTolerance));
}

}  // namespace

int main() {
  testBodyToStateDerivation();
  testBodyToStateDerivationWithRotation();
  testPoseCovarianceLeverArm();
  testRigidBodyTwistLeverArm();
  std::cout << "frame_transforms_test passed" << std::endl;
  return 0;
}
