
#ifndef IDW_LIO_F_DS_COMMON_H
#define IDW_LIO_F_DS_COMMON_H

#include <queue>
#include <deque>
#include <string>

#include "basic/alias.h"
#include "basic/Manifold.h"


namespace IDW_LIO_F{

enum LID_TYPE
{
  LIVOX = 1,
  HESAI16 = 2,
  VELO16 = 3,
  VELO32 = 4,
  VEL_NCLT = 5,
  LS16 = 6,
  OUSTER = 7
};

static const std::array<std::string, 8> LID_TYPE_NAMES = {
  "INVALID",
  "LIVOX",
  "HESAI16",
  "VELO16",
  "VELO32",
  "VEL_NCLT",
  "LS16",
  "OUSTER"
};


struct SysState {
  SysState() = default;

  explicit SysState(double time, const IDW_LIO_F_BASIC::SO3& R = IDW_LIO_F_BASIC::SO3(), const IDW_LIO_F_BASIC::V3& t = IDW_LIO_F_BASIC::V3::Zero(), const IDW_LIO_F_BASIC::V3& v = IDW_LIO_F_BASIC::V3::Zero(),
                    const IDW_LIO_F_BASIC::V3& bg = IDW_LIO_F_BASIC::V3::Zero(), const IDW_LIO_F_BASIC::V3& ba = IDW_LIO_F_BASIC::V3::Zero())
      : timestamp(time), R(R), p(t), v(v), bg(bg), ba(ba) {}

  SysState(double time, const IDW_LIO_F_BASIC::SE3& pose, const IDW_LIO_F_BASIC::V3& vel = IDW_LIO_F_BASIC::V3::Zero())
      : timestamp(time), R(pose.R()), p(pose.t()), v(vel) {}

  IDW_LIO_F_BASIC::SE3 GetSE3() const { return IDW_LIO_F_BASIC::SE3(R, p); }

  friend std::ostream& operator<<(std::ostream& os, const SysState& s) {
    os  << "p: " << s.p.transpose() << ", v: " << s.v.transpose()
        << ", q: " << s.R.coeffs().transpose() << ", bg: " << s.bg.transpose()
        << ", ba: " << s.ba.transpose();
    return os;
  }

  double timestamp = 0;
  IDW_LIO_F_BASIC::SO3 R;
  IDW_LIO_F_BASIC::V3  p = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  v = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  bg = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  ba = IDW_LIO_F_BASIC::V3::Zero();
};


struct NavState
{
  NavState() = default;
  explicit NavState(double time, const IDW_LIO_F_BASIC::SO3& R = IDW_LIO_F_BASIC::SO3(), const IDW_LIO_F_BASIC::V3& t = IDW_LIO_F_BASIC::V3::Zero(), const IDW_LIO_F_BASIC::V3& v = IDW_LIO_F_BASIC::V3::Zero())
      : timestamp(time), R(R), p(t), v(v){}
  
  IDW_LIO_F_BASIC::SE3 GetSE3() const { return IDW_LIO_F_BASIC::SE3(R, p); }
  double timestamp = 0;
  IDW_LIO_F_BASIC::SO3 R = IDW_LIO_F_BASIC::Eye3;
  IDW_LIO_F_BASIC::V3  p = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  v = IDW_LIO_F_BASIC::V3::Zero();
};


struct DynamicState
{
  DynamicState() = default;
  explicit DynamicState(
    double __time, 
    const IDW_LIO_F_BASIC::M3& __R, 
    const IDW_LIO_F_BASIC::V3& __p, 
    const IDW_LIO_F_BASIC::V3& __v,
    const IDW_LIO_F_BASIC::V3& __w,
    const IDW_LIO_F_BASIC::V3& __a)
  : time(__time), R(__R), p(__p), v(__v), w(__w), a(__a)
  {}

  double time = 0;
  IDW_LIO_F_BASIC::M3  R = IDW_LIO_F_BASIC::M3::Identity();
  IDW_LIO_F_BASIC::V3  p = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  v = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  w = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3  a = IDW_LIO_F_BASIC::V3::Zero();
};


struct Pose_t
{
  Pose_t() = default;
  explicit Pose_t(double time, const IDW_LIO_F_BASIC::SO3& R = IDW_LIO_F_BASIC::SO3(), const IDW_LIO_F_BASIC::V3& t = IDW_LIO_F_BASIC::V3::Zero())
      : timestamp(time), R(R), p(t) {}
  
  IDW_LIO_F_BASIC::SE3 GetSE3() const { return IDW_LIO_F_BASIC::SE3(R, p); }
  double timestamp = 0;
  IDW_LIO_F_BASIC::SO3 R = IDW_LIO_F_BASIC::Eye3;
  IDW_LIO_F_BASIC::V3  p = IDW_LIO_F_BASIC::V3::Zero();
};


struct IMUData{
  IDW_LIO_F_BASIC::Quat orientation = IDW_LIO_F_BASIC::Quat(0, 0, 0, 0);
  bool orientation_available = false;
  double secs = 0.0;
  IDW_LIO_F_BASIC::V3 acc = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 gyr = IDW_LIO_F_BASIC::V3::Zero();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};


struct LidarData
{
  double start_time = 0.0;
  double end_time = 0.0;
  pcl::PointCloud<IDW_LIO_F::PointXTZIT>::Ptr pc{nullptr};
};


struct MeasureGroup {
  LidarData lidar;
  std::deque<IMUData> imu;
};


}

#endif
