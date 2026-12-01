#ifndef ESKF_HPP_
#define ESKF_HPP_

#include "basic/alias.h"
#include "basic/Manifold.h"
#include "common/ds.h"
#include "params.h"


namespace IDW_LIO_F{

class ESKF {
public:
  using Ptr   = std::shared_ptr<ESKF>;
                                                  //         0 3 6 9 12 15
  using STATE = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 18, 1>;     //Flatten: R p v bg ba g. 
  using STATE_DOF = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 17, 1>; //Flatten: R p v bg ba g_2.
  using NOISE = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 12, 12>;
  using COV   = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 18, 18>;
  using F_X   = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 18, 18>;
  using F_W   = Eigen::Matrix<IDW_LIO_F_BASIC::scalar, 18, 12>;


  struct Options {
    Options(){}
    int num_iterations_ = 3;
    double quit_eps_ = 1e-6;

    double gyro_var_ = 1e-5;
    double acce_var_ = 1e-2;
    double bias_gyro_var_ = 1e-6;
    double bias_acce_var_ = 1e-4;
  };


  struct KFState{
    bool need_converge = true;
    IDW_LIO_F_BASIC::SE3  pose;
    // Marginal covariance of [right-local rotation, world translation] in
    // the observation's current tangent frame. Each IEKF iteration uses the
    // propagated prior, transported into that frame, rather than a posterior.
    IDW_LIO_F_BASIC::M6 pose_prior_covariance = IDW_LIO_F_BASIC::M6::Identity();
    IDW_LIO_F_BASIC::V3 gravity_world = IDW_LIO_F_BASIC::V3(0, 0, -9.8);
  };


  ESKF(Options option = Options()) : options_(option) { BuildNoise(option); }

  ESKF(Options options, const IDW_LIO_F_BASIC::V3& init_bg, const IDW_LIO_F_BASIC::V3& init_ba, const IDW_LIO_F_BASIC::V3& gravity = IDW_LIO_F_BASIC::V3(0, 0, -9.8))
      : options_(options) {
    BuildNoise(options);
    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
  }

  void SetInitialConditions(Options options, const IDW_LIO_F_BASIC::V3& init_bg, const IDW_LIO_F_BASIC::V3& init_ba, const float imu_scale = 1.0,
                            const IDW_LIO_F_BASIC::V3& gravity = IDW_LIO_F_BASIC::V3(0, 0, -9.8));

  bool Predict(const IMUData& imu);

  using ObsFunc = std::function<void(const KFState& kf_state, IDW_LIO_F_BASIC::M6& HT_Vinv_H, IDW_LIO_F_BASIC::V6& HT_Vinv_r)>;
  bool UpdateObserve(ObsFunc obs);

  double GetTime() const { return current_time_; }

  SysState GetSysState() const { return SysState(current_time_, R_, p_, v_, bg_, ba_); }

  NavState GetNavState() const { return NavState(current_time_, R_, p_, v_); }

  DynamicState GetDynamicState() const { return DynamicState(current_time_, R_.R_, p_, v_, body_omega_, global_acc_); }

  KFState GetKFState() const {
    return KFState{need_converge_, GetSE3(), P_.template block<6, 6>(0, 0), g_};
  }

  Pose_t   GetPoseT() const { return Pose_t(current_time_, R_, p_); }

  COV GetCov() const { return P_; }

  IDW_LIO_F_BASIC::SE3 GetSE3() const { return IDW_LIO_F_BASIC::SE3(R_, p_); }

  void SetObsTime(const double obs_time) { current_obs_time_ = obs_time; }
  void SetLastObsTime(const double obs_time) { last_obs_time_ = obs_time; }

  void SetX(const SysState& x);

  void SetCov(const COV& cov){ P_ = cov; }

  IDW_LIO_F_BASIC::V3 GetGravity() const { return g_; }

  bool init_ = false;
  bool Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot);

private:
  void BuildNoise(const Options& options);
  void Update();
  
  bool  need_converge_  = true;
  float imu_scale_ = 1.0;
  IMUData last_imu_;
  double current_time_ = 0.0;
  double last_imu_time_ = -1.0;
  double last_obs_time_ = 0.0;
  double current_obs_time_ = 0.0;

  // nominal state
  IDW_LIO_F_BASIC::SO3 R_;
  IDW_LIO_F_BASIC::V3 p_ = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 v_ = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 bg_ = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 ba_ = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 g_{0, 0, - (IDW_LIO_F_BASIC::scalar)g_gravity_norm};
  IDW_LIO_F_BASIC::V3 global_acc_  = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 body_omega_  = IDW_LIO_F_BASIC::V3::Zero();

  STATE dx_ = STATE::Zero();

  COV P_ = COV::Identity();

  NOISE Q_ = NOISE::Zero();

  Options options_;

  double  forward_time_ = -1;
  IMUData forward_last_imu_;
  IDW_LIO_F_BASIC::SO3 fw_R_;
  IDW_LIO_F_BASIC::V3 fw_p_ = IDW_LIO_F_BASIC::V3::Zero();
  IDW_LIO_F_BASIC::V3 fw_v_ = IDW_LIO_F_BASIC::V3::Zero();
};


}


#endif
