#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

class TrajectoryRecorder {
public:
  TrajectoryRecorder() : private_nh_("~") {
    private_nh_.param<std::string>("input_topic", input_topic_, std::string());
    private_nh_.param<std::string>("output_file", output_file_, std::string());

    if (input_topic_.empty()) {
      throw std::invalid_argument("trajectory input_topic must not be empty");
    }
    if (output_file_.empty()) {
      throw std::invalid_argument("trajectory output_file must not be empty");
    }

    const std::filesystem::path output_path(output_file_);
    if (output_path.filename().empty()) {
      throw std::invalid_argument("trajectory output_file must include a filename");
    }

    std::error_code error;
    if (output_path.has_parent_path())
      std::filesystem::create_directories(output_path.parent_path(), error);
    if (error) {
      throw std::runtime_error("failed to create trajectory directory: " +
                               error.message());
    }

    stream_.open(output_file_, std::ios::out | std::ios::trunc);
    if (!stream_.is_open()) {
      throw std::runtime_error("failed to open trajectory file: " + output_file_);
    }
    stream_ << std::fixed << std::setprecision(9);

    subscriber_ = nh_.subscribe(input_topic_, 1000,
                                &TrajectoryRecorder::odometryHandler, this);
    ROS_INFO_STREAM("Recording " << input_topic_ << " to " << output_file_);
  }

private:
  void odometryHandler(const nav_msgs::Odometry::ConstPtr& odometry) {
    const auto& position = odometry->pose.pose.position;
    const auto& orientation = odometry->pose.pose.orientation;
    stream_ << odometry->header.stamp.toSec() << ' '
            << position.x << ' ' << position.y << ' ' << position.z << ' '
            << orientation.x << ' ' << orientation.y << ' ' << orientation.z << ' '
            << orientation.w << '\n';
    stream_.flush();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber subscriber_;
  std::string input_topic_;
  std::string output_file_;
  std::ofstream stream_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "trajectory_recorder");
  try {
    TrajectoryRecorder recorder;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("Trajectory recorder failed: %s", error.what());
    return 1;
  }
  return 0;
}
