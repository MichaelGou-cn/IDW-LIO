#include <ros/ros.h>
#include "lio/idw_lio_f.h"
#include "ros/ROSWrapper.h"

int main(int argc, char** argv) {
  ros::init(argc, argv, "idw_lio_f");
  try {
    ros::NodeHandle nh;
    IDW_LIO_F::LoadParamFromRos(nh);
    auto wrapper = std::make_shared<IDW_LIO_F::ROSWrapper>();
    auto lio = std::make_shared<IDW_LIO_F::IdwLioF>();
    lio->setROSWrapper(wrapper);
    lio->init();
    ros::Rate rate(500);
    while (ros::ok() && IDW_LIO_F::g_flag_run) {
      wrapper->spinOnce(); lio->process(); rate.sleep();
    }
    lio->saveMap();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}
