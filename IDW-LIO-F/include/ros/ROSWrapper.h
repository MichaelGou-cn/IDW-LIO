

#ifndef ROSWRAPPER_HPP_
#define ROSWRAPPER_HPP_

#include <map>
#include <fstream>
#include <cstdint>
#include <tuple>
#include <deque>
#include <vector>
#include <execution>

 #include <pcl/point_types.h>
 #include <pcl/point_cloud.h>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <ros/subscribe_options.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>

#include "basic/alias.h"
#include "basic/logs.h"
#include "basic/Manifold.h"
#include "livox_ros_driver/CustomMsg.h"
#include "common/ds.h"

#include "lio/params.h"
#include "lio/ESKF.h"


// #define SIM_GAZEBO


namespace IDW_LIO_F{

void LoadParamFromRos(ros::NodeHandle& nh);

std::tuple<float, float, float> getColorFromVelocity(float velocity, float max_velocity);

void livox2pcl(const livox_ros_driver::CustomMsg::ConstPtr& msg, IDW_LIO_F_BASIC::CloudPtr& point_cloud);

class ROSWrapper{
public:
  ROSWrapper();
  ~ROSWrapper(){};
  using Ptr = std::shared_ptr<ROSWrapper>;
  bool sync_measure(MeasureGroup&);
  void spinOnce(){
    self_queue_.callAvailable();
  }

  void setESKF(ESKF::Ptr& eskf) {
    eskf_ = eskf;
  }

  void clear(){
    lidar_buffer_.clear();
    imu_buffer_.clear();
    lidar_pushed_ = false;
    last_timestamp_imu_ = -1.0;
    last_timestamp_lidar_ = -1.0;
  }

  void pub_odom(const NavState&);
  void pub_cloud_world(const IDW_LIO_F_BASIC::CloudPtr& pc, double time);
  void pub_cloud2planner(const IDW_LIO_F_BASIC::CloudPtr& pc, double time);
  void pub_cloud_body_pose(const IDW_LIO_F_BASIC::CloudPtr& pc, 
                           const NavState& state);
  void pub_cloud_world_pose(const IDW_LIO_F_BASIC::CloudPtr& pc, 
                            const NavState& state);
  void pub_cloud_body_pose( const IDW_LIO_F_BASIC::VV3& pc_body,
                            const NavState& state);

  void publishCovariance(const Eigen::Matrix3d& covariance, const Eigen::Vector3d& position, const ros::Time& stamp);
  void pub_observation_diagnostics(const IDW_LIO_F_BASIC::VV3& points_body, const IDW_LIO_F_BASIC::SE3& pose,
      const std::vector<std::array<double, 4>>& planes, const uint8_t* valid,
      const double* weights, size_t capacity, const std::vector<uint8_t>& high_pitch,
      const ros::Time& stamp,
      const std::vector<std::array<double, 3>>& statistics_normals = {});
  void pub_point_weights(const IDW_LIO_F_BASIC::VV3& points_body, const IDW_LIO_F_BASIC::SE3& pose,
      const uint8_t* valid, const double* final_weights, size_t capacity,
      const ros::Time& stamp);

private:
  // Destroy the queue after every publisher, subscriber and node handle using it.
  ros::CallbackQueue self_queue_;
  void initVisualization();
  std::ofstream trajectory_stream_;
  ros::Publisher pubCovMarker, pub_covariance_xy_, pub_observation_points_, pub_normals_;
  ros::Publisher pub_point_weights_;
  bool show_observations_ = true, show_covariance_ = true;
  bool show_point_weights_ = true;
  double normal_length_ = 0.3, normal_width_ = 0.01, high_weight_threshold_ = 1.0;
  double weight_color_min_ = 0.1, weight_color_max_ = 10.0;
  double covariance_sigma_ = 3.0, covariance_scale_ = 100.0;
  void imuHandler(const sensor_msgs::Imu::ConstPtr&);
  void livoxHandler(const livox_ros_driver::CustomMsg::ConstPtr&);
  void stdMsgHandler(const sensor_msgs::PointCloud2::ConstPtr&);


  ros::NodeHandle nh_;
  ros::Subscriber subLidar_;
  ros::Subscriber subIMU_;
  std::deque<IMUData>   imu_buffer_;
  std::deque<LidarData> lidar_buffer_;
  bool lidar_pushed_ = false;
  double last_timestamp_imu_ = -1.0;
  double last_timestamp_lidar_ = -1.0;

  ESKF::Ptr eskf_ = nullptr;

  /// output
  ros::Publisher pub_odom_;        // imu frame -> lidar frequency
  ros::Publisher pub_path_;        // robo path
  ros::Publisher pub_path_robot_;

  nav_msgs::Path path_;
  sensor_msgs::PointCloud2 msg_path_point_;
  geometry_msgs::PoseStamped msg2uav_;
  IDW_LIO_F_BASIC::V3 last_path_point_ = IDW_LIO_F_BASIC::V3(0, 0, -100);
  tf::TransformBroadcaster br_;
};

} // namespace END.

#endif
