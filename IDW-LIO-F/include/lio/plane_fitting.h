#ifndef IDW_PLANE_FITTING_H
#define IDW_PLANE_FITTING_H

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>

namespace IDW_LIO_F {

// Fit a free-offset plane using the smallest covariance eigenvector.
// Retain the original four/five-neighbour and 0.1 m support-distance checks.
template<class Point>
bool calcPlanePCA(int count, const std::array<Point, 5>& points,
                  std::array<double, 4>& plane) {
  if (count < 4 || count > 5) return false;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (int j = 0; j < count; ++j) {
    if (!points[j].allFinite()) return false;
    center += points[j].template cast<double>();
  }
  center /= count;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (int j = 0; j < count; ++j) {
    const Eigen::Vector3d delta = points[j].template cast<double>() - center;
    covariance.noalias() += delta * delta.transpose();
  }
  covariance /= count;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
      !solver.eigenvectors().allFinite()) return false;
  // Only clamp roundoff; a materially negative eigenvalue is a numerical failure.
  if (solver.eigenvalues()[0] < -1e-12 * std::max(1.0, covariance.norm()))
    return false;
  const Eigen::Vector3d values = solver.eigenvalues().cwiseMax(0.0);
  if (values[2] <= 1e-18) return false;
  Eigen::Vector3d normal = solver.eigenvectors().col(0);
  double offset = -normal.dot(center);
  // Match the legacy positive-offset convention; use a deterministic sign at d=0.
  if (offset < 0.0) { normal = -normal; offset = -offset; }
  if (std::abs(offset) < 1e-12) {
    Eigen::Index axis;
    normal.cwiseAbs().maxCoeff(&axis);
    if (normal[axis] < 0.0) { normal = -normal; offset = -offset; }
  }
  plane = {{normal[0], normal[1], normal[2], offset}};
  for (int j = 0; j < count; ++j) {
    if (std::abs(normal.dot(points[j].template cast<double>()) + offset) >
        0.1) return false;
  }
  return true;
}

} // namespace IDW_LIO_F
#endif
