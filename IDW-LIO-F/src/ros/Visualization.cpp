#include "ros/ROSWrapper.h"

#include <Eigen/Eigenvalues>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <algorithm>
#include <cmath>

namespace IDW_LIO_F {
namespace {
geometry_msgs::Point pointMsg(const Eigen::Vector3d& p) {
  geometry_msgs::Point out;
  out.x = p.x(); out.y = p.y(); out.z = p.z();
  return out;
}

std_msgs::ColorRGBA color(float r, float g, float b, float a = 1.0f) {
  std_msgs::ColorRGBA c;
  c.r = r; c.g = g; c.b = b; c.a = a;
  return c;
}

std_msgs::ColorRGBA weightColor(double weight, double threshold) {
  return weight >= threshold ? color(1, 0, 0) : color(0, 0, 1);
}

std_msgs::ColorRGBA finalWeightColor(double weight, double minimum, double maximum) {
  // Fixed logarithmic bounds keep equal weights the same color across frames.
  // Unit weight is green, lower weights fade to blue, higher weights to red.
  if (weight <= 0.0) return color(0, 0, 1);
  if (weight <= 1.0) {
    const float t = std::clamp(std::log(weight) / std::log(minimum), 0.0, 1.0);
    return color(0, 1 - t, t);
  }
  const float t = std::clamp(std::log(weight) / std::log(maximum), 0.0, 1.0);
  return color(t, 1 - t, 0);
}

visualization_msgs::Marker markerMsg(const ros::Time& stamp, const std::string& ns, int type) {
  visualization_msgs::Marker m;
  m.header.frame_id = "world";
  m.header.stamp = stamp;
  m.ns = ns;
  m.id = 0;
  m.type = type;
  m.action = visualization_msgs::Marker::ADD;
  m.pose.orientation.w = 1.0;
  return m;
}
}  // namespace

void ROSWrapper::initVisualization() {
  ros::NodeHandle params(nh_, "/lio/visualization");
  params.param("observations", show_observations_, true);
  params.param("covariance", show_covariance_, true);
  params.param("point_weights", show_point_weights_, true);
  auto positive = [&](const char* name, double& value, double fallback) {
    params.param(name, value, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      ROS_WARN_STREAM("Invalid visualization/" << name << "; using " << fallback);
      value = fallback;
    }
  };
  positive("normal_length", normal_length_, 0.3);
  positive("normal_width", normal_width_, 0.01);
  positive("covariance_sigma", covariance_sigma_, 3.0);
  positive("covariance_scale", covariance_scale_, 100.0);
  positive("high_weight_threshold", high_weight_threshold_, 1.0);
  positive("weight_color_min", weight_color_min_, 0.1);
  positive("weight_color_max", weight_color_max_, 10.0);
  if (weight_color_min_ >= 1.0) {
    ROS_WARN("visualization/weight_color_min must be below 1; using 0.1");
    weight_color_min_ = 0.1;
  }
  if (weight_color_max_ <= 1.0) {
    ROS_WARN("visualization/weight_color_max must be above 1; using 10.0");
    weight_color_max_ = 10.0;
  }
  pubCovMarker = nh_.advertise<visualization_msgs::Marker>("/error_ellipsoid", 1);
  pub_covariance_xy_ = nh_.advertise<visualization_msgs::Marker>("/lio/posterior_covariance_xy", 1);
  pub_observation_points_ = nh_.advertise<sensor_msgs::PointCloud2>("/lio/observation_points", 1);
  if (g_voxel_statistics_normal_options.enable) {
    pub_normals_ = nh_.advertise<visualization_msgs::Marker>("/lio/point_normals", 1);
  }
  pub_point_weights_ = nh_.advertise<sensor_msgs::PointCloud2>("/lio/point_weights", 1);
}

void ROSWrapper::pub_point_weights(const IDW_LIO_F_BASIC::VV3& points_body,
    const IDW_LIO_F_BASIC::SE3& pose, const uint8_t* valid, const double* final_weights,
    size_t capacity, const ros::Time& stamp) {
  if (!show_point_weights_ || pub_point_weights_.getNumSubscribers() == 0) return;
  sensor_msgs::PointCloud2 msg;
  msg.header.frame_id = "world";
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  using Field = sensor_msgs::PointField;
  modifier.setPointCloud2Fields(8,
      "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32,
      "intensity", 1, Field::FLOAT32, "weight", 1, Field::FLOAT64,
      "rgb", 1, Field::FLOAT32, "point_index", 1, Field::UINT32,
      "valid", 1, Field::UINT8);
  // Pad each record to keep its exact double weight aligned on every point.
  msg.point_step = 40;
  const size_t count = valid && final_weights ?
      std::min(points_body.size(), capacity) : 0;
  modifier.resize(count);
  if (count == 0) {
    pub_point_weights_.publish(msg);
    return;
  }
  sensor_msgs::PointCloud2Iterator<float> xyz(msg, "x"), intensity(msg, "intensity");
  sensor_msgs::PointCloud2Iterator<double> weight(msg, "weight");
  sensor_msgs::PointCloud2Iterator<uint8_t> red(msg, "r"), green(msg, "g"), blue(msg, "b"), used(msg, "valid");
  sensor_msgs::PointCloud2Iterator<uint32_t> index(msg, "point_index");
  size_t written = 0;
  for (size_t i = 0; i < count; ++i) {
    const Eigen::Vector3d p = (pose * points_body[i]).cast<double>();
    if (!p.allFinite()) continue;
    const double candidate = final_weights[i];
    const bool active = valid[i] && std::isfinite(candidate) && candidate >= 0.0;
    const double final_weight = active ? candidate : 0.0;
    const auto c = active ? finalWeightColor(final_weight, weight_color_min_, weight_color_max_)
                          : color(0.45f, 0.45f, 0.45f);
    xyz[0] = p.x(); xyz[1] = p.y(); xyz[2] = p.z();
    *weight = final_weight;  // Actual final multiplier used in H and the residual RHS.
    *intensity = static_cast<float>(final_weight);
    *red = static_cast<uint8_t>(255 * c.r);
    *green = static_cast<uint8_t>(255 * c.g);
    *blue = static_cast<uint8_t>(255 * c.b);
    *index = static_cast<uint32_t>(i);
    *used = active;
    ++xyz; ++intensity; ++weight; ++red; ++green; ++blue; ++index; ++used;
    ++written;
  }
  modifier.resize(written);
  pub_point_weights_.publish(msg);
}

void ROSWrapper::pub_observation_diagnostics(const IDW_LIO_F_BASIC::VV3& points_body,
    const IDW_LIO_F_BASIC::SE3& pose, const std::vector<std::array<double, 4>>& planes,
    const uint8_t* valid, const double* weights, size_t capacity,
    const std::vector<uint8_t>& high_pitch, const ros::Time& stamp,
    const std::vector<std::array<double, 3>>& statistics_normals) {
  const bool want_cloud = show_observations_ && pub_observation_points_.getNumSubscribers() > 0;
  const bool want_normals = pub_normals_ && pub_normals_.getNumSubscribers() > 0;
  if (!want_cloud && !want_normals) return;

  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  const size_t count = std::min({points_body.size(), planes.size(), capacity});
  if (want_cloud) cloud.reserve(count);
  auto normals = markerMsg(stamp, "observation_normals", visualization_msgs::Marker::LINE_LIST);
  normals.scale.x = normal_width_;
  normals.color.a = 1.0;
  if (want_normals) {
    normals.points.reserve(count * 6);
    normals.colors.reserve(count * 6);
  }
  for (size_t i = 0; (want_cloud || want_normals) && i < count; ++i) {
    const Eigen::Vector3d p = (pose * points_body[i]).cast<double>();
    if (!p.allFinite()) continue;
    Eigen::Vector3d n(planes[i][0], planes[i][1], planes[i][2]);
    const bool has_normal = valid[i] && n.allFinite() && n.norm() > 1e-9;
    auto c = color(0.45f, 0.45f, 0.45f);
    if (has_normal) {
      // Plane coefficients are already in world coordinates. Do not rotate twice.
      n.normalize();
      const double pitch = std::asin(std::clamp(std::abs(n.z()), 0.0, 1.0)) * 180.0 / M_PI;
      const bool high = i < high_pitch.size() ? high_pitch[i] != 0 :
          (pitch > g_pitch_exclude_min && pitch < 180.0 - g_pitch_exclude_min);
      if (high) c = color(144.0f / 255.0f, 238.0f / 255.0f, 144.0f / 255.0f);
      else if (std::isfinite(weights[i]))
        c = weightColor(weights[i], high_weight_threshold_);
    }
    if (want_cloud) {
      pcl::PointXYZRGB pt;
      pt.x = p.x(); pt.y = p.y(); pt.z = p.z();
      pt.r = static_cast<uint8_t>(255 * c.r);
      pt.g = static_cast<uint8_t>(255 * c.g);
      pt.b = static_cast<uint8_t>(255 * c.b);
      cloud.push_back(pt);
    }
    if (want_normals && has_normal) {
      // Use the exact direction selected during observation, including its
      // fitted fallback. Do not query the map again after this frame updated it.
      if (i < statistics_normals.size()) {
        const auto& direction = statistics_normals[i];
        const Eigen::Vector3d candidate(direction[0], direction[1], direction[2]);
        const double length = candidate.stableNorm();
        if (candidate.allFinite() && std::isfinite(length) && length > 1e-9)
          n = candidate / length;
      }
      // Three batched segments per arrow, avoiding thousands of Marker objects.
      const Eigen::Vector3d tip = p + normal_length_ * n;
      const Eigen::Vector3d base = tip - 0.22 * normal_length_ * n;
      const Eigen::Vector3d side = 0.10 * normal_length_ * n.unitOrthogonal();
      for (const auto& endpoint : {p, tip, tip, Eigen::Vector3d(base + side),
                                   tip, Eigen::Vector3d(base - side)}) {
        normals.points.push_back(pointMsg(endpoint));
        normals.colors.push_back(c);
      }
    }
  }
  if (want_cloud) {
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header = normals.header;
    pub_observation_points_.publish(msg);
  }
  if (want_normals) {
    // Delete an empty frame so that stale normals cannot remain visible.
    if (normals.points.empty()) normals.action = visualization_msgs::Marker::DELETE;
    pub_normals_.publish(normals);
  }
}

void ROSWrapper::publishCovariance(const Eigen::Matrix3d& pos_cov,
    const Eigen::Vector3d& pos, const ros::Time& stamp) {
  if (!show_covariance_ || (pubCovMarker.getNumSubscribers() == 0 &&
                            pub_covariance_xy_.getNumSubscribers() == 0)) return;
  // Position errors in ESKF are additive in world coordinates; use posterior P[3:6,3:6].
  auto ellipsoid = markerMsg(stamp, "", visualization_msgs::Marker::SPHERE);
  auto ellipse = markerMsg(stamp, "posterior_xy", visualization_msgs::Marker::LINE_STRIP);
  auto clear = [&]() {
    ellipsoid.action = ellipse.action = visualization_msgs::Marker::DELETE;
    pubCovMarker.publish(ellipsoid);
    pub_covariance_xy_.publish(ellipse);
  };
  if (!pos_cov.allFinite() || !pos.allFinite()) { clear(); return; }
  const Eigen::Matrix3d covariance = 0.5 * (pos_cov + pos_cov.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success || solver.eigenvalues().minCoeff() < -1e-9) {
    ROS_WARN_THROTTLE(5.0, "Invalid posterior position covariance; clearing visualization");
    clear();
    return;
  }
  Eigen::Matrix3d axes = solver.eigenvectors();
  // An eigenbasis can be a reflection; quaternions require a proper rotation.
  if (axes.determinant() < 0.0) axes.col(2) *= -1.0;
  const Eigen::Quaterniond q(axes);
  ellipsoid.pose.position = pointMsg(pos);
  ellipsoid.pose.orientation.x = q.x(); ellipsoid.pose.orientation.y = q.y();
  ellipsoid.pose.orientation.z = q.z(); ellipsoid.pose.orientation.w = q.w();
  const double factor = covariance_sigma_ * covariance_scale_;
  const Eigen::Vector3d diameters = 2.0 * factor * solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
  ellipsoid.scale.x = diameters.x(); ellipsoid.scale.y = diameters.y(); ellipsoid.scale.z = diameters.z();
  ellipsoid.color = color(1.0f, 0.15f, 0.1f, 0.2f);
  if (diameters.maxCoeff() == 0.0) ellipsoid.action = visualization_msgs::Marker::DELETE;
  pubCovMarker.publish(ellipsoid);

  // XY marginal covariance: its contour is the projection of the 3D ellipsoid.
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(covariance.topLeftCorner<2, 2>());
  if (xy_solver.info() != Eigen::Success) {
    ellipse.action = visualization_msgs::Marker::DELETE;
  } else {
    const Eigen::Vector2d radii = factor * xy_solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
    ellipse.pose.position = pointMsg(pos);
    ellipse.scale.x = 0.025;
    ellipse.color = color(1.0f, 0.4f, 0.0f);
    for (int i = 0; i <= 96; ++i) {
      const double angle = 2.0 * M_PI * (i % 96) / 96.0;
      const Eigen::Vector2d p = xy_solver.eigenvectors() *
          Eigen::Vector2d(radii.x() * std::cos(angle), radii.y() * std::sin(angle));
      ellipse.points.push_back(pointMsg(Eigen::Vector3d(p.x(), p.y(), 0)));
    }
    if (radii.maxCoeff() == 0.0) ellipse.action = visualization_msgs::Marker::DELETE;
  }
  pub_covariance_xy_.publish(ellipse);
}
}  // namespace IDW_LIO_F
