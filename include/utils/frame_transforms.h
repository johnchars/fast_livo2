#ifndef FAST_LIVO_FRAME_TRANSFORMS_H
#define FAST_LIVO_FRAME_TRANSFORMS_H

#include <tf2/LinearMath/Transform.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace fast_livo::frame_transforms {

inline Eigen::Matrix3d rotationMatrix(const tf2::Transform& transform) {
  Eigen::Matrix3d rotation;
  const tf2::Matrix3x3& basis = transform.getBasis();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      rotation(row, col) = basis[row][col];
    }
  }
  return rotation;
}

inline Eigen::Vector3d translationVector(const tf2::Transform& transform) {
  const tf2::Vector3& origin = transform.getOrigin();
  return {origin.x(), origin.y(), origin.z()};
}

inline tf2::Transform makeTransform(const Eigen::Matrix3d& rotation, const Eigen::Vector3d& translation) {
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  return tf2::Transform(tf2::Quaternion(quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w()),
                        tf2::Vector3(translation.x(), translation.y(), translation.z()));
}

// extrinsic_R/T converts LiDAR coordinates into the estimator's IMU-state frame:
// p_state = R_state_lidar * p_lidar + t_state_lidar.
inline tf2::Transform deriveBodyToState(const tf2::Transform& body_to_lidar, const tf2::Transform& state_to_lidar) {
  return body_to_lidar * state_to_lidar.inverse();
}

inline Eigen::Matrix3d skew(const Eigen::Vector3d& vector) {
  Eigen::Matrix3d result;
  result << 0.0, -vector.z(), vector.y(), vector.z(), 0.0, -vector.x(), -vector.y(), vector.x(), 0.0;
  return result;
}

// Input covariance order is [state-local rotation, world position]. Output order
// follows nav_msgs/Odometry: [world position, output-local rotation].
inline Eigen::Matrix<double, 6, 6> transformPoseCovariance(const Eigen::Matrix<double, 6, 6>& state_covariance,
                                                           const Eigen::Matrix3d& world_to_state_rotation,
                                                           const tf2::Transform& state_to_output) {
  const Eigen::Matrix3d state_to_output_rotation = rotationMatrix(state_to_output);
  const Eigen::Vector3d state_to_output_translation = translationVector(state_to_output);

  Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Zero();
  jacobian.block<3, 3>(0, 0) = -world_to_state_rotation * skew(state_to_output_translation);
  jacobian.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
  jacobian.block<3, 3>(3, 0) = state_to_output_rotation.transpose();
  return jacobian * state_covariance * jacobian.transpose();
}

struct RigidBodyTwist {
  Eigen::Vector3d linear;
  Eigen::Vector3d angular;
};

// Transforms the velocity of the IMU-state origin to a rigid output frame,
// including the lever-arm velocity omega x r.
inline RigidBodyTwist transformRigidBodyTwist(const Eigen::Vector3d& state_linear_velocity_world,
                                              const Eigen::Vector3d& angular_velocity_state,
                                              const Eigen::Matrix3d& world_to_state_rotation,
                                              const tf2::Transform& state_to_output) {
  const Eigen::Matrix3d state_to_output_rotation = rotationMatrix(state_to_output);
  const Eigen::Vector3d state_to_output_translation = translationVector(state_to_output);
  const Eigen::Matrix3d world_to_output_rotation = world_to_state_rotation * state_to_output_rotation;
  const Eigen::Vector3d output_linear_velocity_world =
      state_linear_velocity_world + world_to_state_rotation * angular_velocity_state.cross(state_to_output_translation);

  return {world_to_output_rotation.transpose() * output_linear_velocity_world,
          state_to_output_rotation.transpose() * angular_velocity_state};
}

}  // namespace fast_livo::frame_transforms

#endif
