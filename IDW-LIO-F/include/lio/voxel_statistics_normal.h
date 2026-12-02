#ifndef IDW_LIO_F_VOXEL_STATISTICS_NORMAL_H
#define IDW_LIO_F_VOXEL_STATISTICS_NORMAL_H

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace IDW_LIO_F {

struct VoxelStatisticsNormalOptions {
  bool enable = false;
  int min_points = 10;
};

// Shared fixed query/insertion gate, in metres; not a runtime parameter.
inline constexpr double kVoxelPointPlaneDistance = 0.1;

inline bool validVoxelStatisticsNormalOptions(
    const VoxelStatisticsNormalOptions& options) {
  return options.min_points >= 3;
}

// Spatial scatter of accepted raw map points, independent of the representative
// point's capped averaging. This is not the uncertainty of that representative.
class VoxelStatisticsNormalAccumulator {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool addPoint(const Eigen::Vector3d& point,
                const VoxelStatisticsNormalOptions& options) {
    if (!options.enable || !point.allFinite() ||
        count_ == std::numeric_limits<std::uint64_t>::max()) return false;
    // Keep the last refreshed plane fixed throughout a batch. Updating its
    // center for each sample would make this gate depend on point ordering.
    if (valid_ && std::abs(normal_.dot(point - plane_center_)) >
                      kVoxelPointPlaneDistance) return false;

    const std::uint64_t next_count = count_ + 1;
    const Eigen::Vector3d delta = point - mean_;
    const Eigen::Vector3d next_mean = mean_ + delta / static_cast<double>(next_count);
    const Eigen::Matrix3d next_m2 = m2_ + delta * (point - next_mean).transpose();
    if (!next_mean.allFinite() || !next_m2.allFinite()) return false;
    count_ = next_count;
    mean_ = next_mean;
    m2_ = next_m2;
    dirty_ = true;
    return true;
  }

  // Called once per touched subvoxel after insertion, never by read queries.
  void refresh(const VoxelStatisticsNormalOptions& options) {
    if (!options.enable) {
      valid_ = false;
      return;
    }
    if (!dirty_) return;
    dirty_ = false;
    valid_ = false;
    if (count_ < static_cast<std::uint64_t>(options.min_points)) {
      return;
    }

    const Eigen::Matrix3d cov = covariance();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
        !solver.eigenvectors().allFinite()) {
      return;
    }
    const auto& raw_values = solver.eigenvalues();
    if (raw_values[0] < -1e-12 * std::max(1.0, cov.norm())) {
      return;
    }
    normal_ = solver.eigenvectors().col(0);
    Eigen::Index axis;
    normal_.cwiseAbs().maxCoeff(&axis);
    if (normal_[axis] < 0.0) normal_ = -normal_;
    plane_center_ = mean_;
    valid_ = true;
  }

  bool getNormal(const Eigen::Vector3d& point,
                 const Eigen::Vector3d& fitted_normal,
                 const VoxelStatisticsNormalOptions& options,
                 Eigen::Vector3d& output) const {
    if (!options.enable || !valid_ || !point.allFinite() || !fitted_normal.allFinite())
      return false;
    const double norm = fitted_normal.stableNorm();
    if (!std::isfinite(norm) || norm <= 1e-12) return false;
    if (std::abs(normal_.dot(point - plane_center_)) > kVoxelPointPlaneDistance) return false;
    const double dot = normal_.dot(fitted_normal / norm);
    output = dot < 0.0 ? -normal_ : normal_;
    return true;
  }

  std::uint64_t sampleCount() const { return count_; }
  const Eigen::Vector3d& mean() const { return mean_; }
  Eigen::Matrix3d covariance() const {
    if (count_ == 0) return Eigen::Matrix3d::Zero();
    return (m2_ + m2_.transpose()) / (2.0 * static_cast<double>(count_));
  }
  bool valid() const { return valid_; }

private:
  std::uint64_t count_ = 0;
  Eigen::Vector3d mean_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d m2_ = Eigen::Matrix3d::Zero();
  Eigen::Vector3d plane_center_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d normal_ = Eigen::Vector3d::Zero();
  bool valid_ = false;
  bool dirty_ = false;
};

} // namespace IDW_LIO_F

#endif
