
#include "lio/idw_lio_f.h"
#include "lio/plane_fitting.h"

#include <sys/resource.h>
#include "common/parallel.h"
#include <filesystem>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>


using namespace IDW_LIO_F_BASIC;

namespace IDW_LIO_F{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool fit_plane_coeff(const int count, const std::array<V3, 5>& points,
                            std::array<double, 4>& plane)
{
  return g_plane_fit_method == "pca"
      ? calcPlanePCA(count, points, plane)
      : calc_plane_coeff(count, points, plane);
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void IdwLioF::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{
      g_ivox_resolution, g_ivox_capacity, voxelMapStatisticsOptions()}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());

  if(g_save_map){
    point_map_.reset(new PointCloudType());
  }
  
  points_world_v3_.reserve(21000);
  abcd_vec_.reserve(20000);
  effect_knn_idxs_.reserve(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  state_fn_ = &IdwLioF::stateWaitKFInit;
  LOG(INFO) << GREEN << " ---> [IdwLioF]: initialized." << RESET;
}


void IdwLioF::stateWaitKFInit()
{
  if (kf_init()) {
    state_fn_ = &IdwLioF::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [IdwLioF]: KF init done" << RESET;
  }
}

void IdwLioF::stateWaitMapInit()
{
  if (map_init()) {
    kf_->init_ = true;
    state_fn_ = &IdwLioF::stateProcess;
    LOG(INFO) << GREEN << " ---> [IdwLioF]: Map init done" << RESET;
  }
}

void IdwLioF::process(){
  if(!data_wrapper_->sync_measure(measures_)){
    return;
  }
  (this->*state_fn_)();
}


bool IdwLioF::kf_init(){
  if (g_enable_ahrs_initalization) return kf_init_ahrs();
  static int imu_cout = 0;
  static V3 mean_gyro = V3::Zero();
  static V3 mean_acce = V3::Zero();

  for(auto& imu: measures_.imu){
    imu_cout ++;
    mean_gyro += (imu.gyr - mean_gyro) / imu_cout;
    mean_acce += (imu.acc - mean_acce) / imu_cout;
  }

  /// 100 Hz for 1 second.
  if(imu_cout < 50){
    return false;
  }

  V3 gravity = - mean_acce * g_gravity_norm / mean_acce.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix(); 

  // init_rot represents the IMU orientation after gravity alignment (level orientation).
  // Perform LiDAR leveling correction, then transform the orientation into the robot frame.
  M3 rot = g_lidar_robo_yaw * R_yaw_inv * init_rot;  

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  float imu_scale = g_gravity_norm / mean_acce.norm();
  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  state.p = g_odom_robo.t_;        // By default, the robot frame is used as the reference origin.
  state.timestamp = measures_.imu.back().secs;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool IdwLioF::kf_init_ahrs(){
  if (measures_.imu.empty()) {
    return false;
  }

  const auto& imu = measures_.imu.back();
  const auto& q = imu.orientation;
  const scalar norm = q.norm();
  if ((g_jt128_imu && !imu.orientation_available) ||
      !q.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-6f) {
    ROS_WARN_THROTTLE(5.0, "AHRS initialization requires a valid IMU orientation; "
                          "waiting for valid data. Set /lio/enable_ahrs_initalization "
                          "to false to use the original static initialization.");
    return false;
  }

  // Match iG-LIO: explicit AHRS mode uses the quaternion even when the
  // publisher marks the orientation channel unavailable in its covariance.
  if (!imu.orientation_available) {
    ROS_WARN_ONCE("AHRS initialization: orientation_covariance[0] is -1, "
                  "but the quaternion is valid. Using it because "
                  "enable_ahrs_initalization is true; verify the publisher's "
                  "orientation output and frame convention.");
  }

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  // Like iG-LIO, use the full AHRS attitude (including yaw), zero biases,
  // and acceleration in m/s^2 without estimating a scale from static data.
  kf_->SetInitialConditions(options, V3::Zero(), V3::Zero(), 1.0f,
                            V3(0, 0, -g_gravity_norm));
  SysState state;
  state.R = SO3(q.normalized().toRotationMatrix());
  state.p = g_odom_robo.t_;
  state.timestamp = imu.secs;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();
  LOG(INFO) << GREEN << " ---> [IdwLioF]: AHRS initialization done" << RESET;
  return true;
}

bool IdwLioF::map_init(){
  frame_num_++;

  std::size_t ptsize = measures_.lidar.pc->size();
  points_world_v3_.resize(ptsize);

  const SE3 transform = sys_init_pose_ * g_lidar_imu;

  parallelFor(
    tbb::blocked_range<size_t>(0, ptsize),
    [&](const tbb::blocked_range<size_t>& r) {
      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
        auto& point_pcl = measures_.lidar.pc->points[idx];
        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
        points_world_v3_[idx] = transform * point_body;
      }
    }
  );

  ivox_->insert(points_world_v3_);
  kf_->SetLastObsTime(measures_.lidar.end_time);

  if(frame_num_ > 3){
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void IdwLioF::stateProcess(){
  frame_num_++;
  Propagation_Undistort();
  DownSample();
  Observe();
  UpdateMap();
  Output();
  caceData();
}


void IdwLioF::caceData(){
  if(!g_save_map) return;
  auto state = kf_->GetNavState();
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  if(g_if_filter){
    pcl::transformPointCloud(*ds_undistort_, *world_pc_, transformation);
  }else{
    pcl::transformPointCloud(*scan_undistort_full_, *world_pc_, transformation);
  }

  static int scan_wait_num = 0;
  if(!world_pc_->empty()){
    *point_map_ += *world_pc_;
    scan_wait_num++;
  }

  if(g_pcd_save_interval < 0) {
    scan_wait_num = 0;
    return;
  }

  static bool rm_PCD_dir = false;
  if(!rm_PCD_dir){
    rm_PCD_dir = true;
    std::string cmd = "rm -rf " + g_save_map_dir + "/PCD";
    [[maybe_unused]] int res;
    res = system(cmd.c_str());
    cmd = "mkdir -p " + g_save_map_dir + "/PCD";
    res = system(cmd.c_str());
  }

  if (point_map_->size() > 0 && scan_wait_num >= g_pcd_save_interval) {
    pcd_index_++;
    std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                               std::string(".pcd"));
    LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
    pcl::io::savePCDFileBinary(map_name, *point_map_);
    point_map_->clear();
    scan_wait_num = 0;
  }
}


void IdwLioF::ProcessCaceMap(){
  namespace fs = std::filesystem;

  std::string pcd_folder = g_save_map_dir + "/PCD";
  std::string output_map_name = g_save_map_dir + "/" + g_map_name;

  LOG(INFO) << YELLOW << " ---> Merging PCD fragments in: " << pcd_folder << RESET;

  PointCloudType::Ptr merged_map(new PointCloudType());

  int count = 0;
  for (const auto& entry : fs::directory_iterator(pcd_folder)) {
    if (entry.path().extension() == ".pcd" &&
      entry.path().filename().string().find("scans_") != std::string::npos) {
      PointCloudType::Ptr tmp_cloud(new PointCloudType());
      if (pcl::io::loadPCDFile<PointType>(entry.path().string(), *tmp_cloud) == 0) {
        *merged_map += *tmp_cloud;
        count++;
        // LOG(INFO) << GREEN << " ---> Merged: " << entry.path().filename().string() 
        //           << "   size: " << tmp_cloud->size() << RESET;
      } else {
        LOG(WARNING) << RED << " ---> Failed to load: " << entry.path().string() << RESET;
      }
    }
  }

  LOG(INFO) << YELLOW << " ---> Total merged fragments: " << count << RESET;

  PointCloudType filtered_map;

  if(g_if_filter){
    LOG(INFO) << YELLOW << " ---> Downsampling merged map before final save..." << RESET;
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    
    voxel_filter.setInputCloud(merged_map);
    voxel_filter.filter(filtered_map);
  }else{
    LOG(INFO) << YELLOW << " ---> Not Downsampling merged map before final save..." << RESET;
    filtered_map = *merged_map;
  }
  
  if (filtered_map.size() > 0) {
    filtered_map.width = filtered_map.size();
    filtered_map.height = 1;
    filtered_map.is_dense = false;
  }

  pcl::io::savePCDFileBinary(output_map_name, filtered_map);

  LOG(INFO) << GREEN << " ---> Final map saved to: " << output_map_name << RESET;
  LOG(INFO) << GREEN << " ---> Final map size: " << filtered_map.size() << RESET;
}


void IdwLioF::saveMap(){
  if(!g_save_map) return;
  if(g_pcd_save_interval > 0){
    LOG(INFO) << YELLOW << " ---> Saving last cace ... " << RESET;
    if (point_map_->size() > 0) {
      pcd_index_++;
      std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                                 std::string(".pcd"));
      LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
      pcl::io::savePCDFileBinary(map_name, *point_map_);
      point_map_->clear();
    }
    LOG(INFO) << GREEN << " ---> Save last cace success. " << RESET;
    LOG(INFO) << YELLOW << " ---> Process cace map ... " << RESET;
    ProcessCaceMap();
    return;
  }

  LOG(INFO) << YELLOW << " ---> Saving map..... " << RESET;
  if(!point_map_->empty()){
    std::string map_name = g_save_map_dir + "/" + g_map_name;
    LOG(INFO) << YELLOW << " ---> Save map to: " << map_name << RESET;
    pcl::VoxelGrid<PointType> voxel_fliter;
    PointCloudType latst_map;
    voxel_fliter.setInputCloud(point_map_);
    voxel_fliter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    voxel_fliter.filter(latst_map);
    if(latst_map.size() > 0){
      latst_map.width = latst_map.size();
      latst_map.height = 1;
      latst_map.is_dense = false;
    }
    pcl::io::savePCDFileBinary(map_name, latst_map);
    LOG(INFO) << GREEN << " ---> Save map success. File: " << map_name << RESET;
    LOG(INFO) << GREEN << " ---> Map size: " << latst_map.size() << RESET;
  }
}


void IdwLioF::Propagation_Undistort(){
  propagate_states_.clear();
  propagate_states_.emplace_back(kf_->GetDynamicState());
  kf_->SetObsTime(measures_.lidar.end_time);
  for (auto &imu : measures_.imu) {
    kf_->Predict(imu);
    propagate_states_.emplace_back(kf_->GetDynamicState());
  }

  static const M3 TLI_R = g_lidar_imu.R_;
  static const V3 TLI_t = g_lidar_imu.t_;
  const SE3 T_end = kf_->GetSE3();
  const M3  R_inv = T_end.R_.transpose();
  const V3  T_end_t = T_end.t_;
  const double start_time = measures_.lidar.start_time;
  auto& raw_pc = measures_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  parallelFor(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    M3 R_h, R_t; V3 p_h, v_h, acc_t, w_t;
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {  
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      double query_time = start_time + pt.offset_time;
      if (query_time > propagate_states_.back().time) {
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = TLI_R * raw + TLI_t;
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      auto match_iter = propagate_states_.begin();
      for (auto iter = propagate_states_.begin(); iter != propagate_states_.end(); ++iter) {
        auto next_iter = std::next(iter);
        if (iter->time < query_time && next_iter->time >= query_time) {
          match_iter = iter;
          break;
        }
      }
      auto match_iter_n = std::next(match_iter);
      double dt = match_iter_n->time - match_iter->time;
      double tau = query_time - match_iter->time;
      double s   = tau / dt;
      R_h = match_iter->R;
      R_t = match_iter_n->R;
      p_h = match_iter->p;
      v_h = match_iter->v;
      acc_t = match_iter_n->a;
      w_t = match_iter_n->w;
      M3 R_i = Quat(R_h).slerp(s, Quat(R_t)).toRotationMatrix();
      V3 p_i = p_h + v_h * tau + 0.5 * acc_t * tau * tau;
      V3 t_ei = p_i - T_end_t;
      V3 raw(pt.x, pt.y, pt.z);
      V3 eigen_point = R_inv * (R_i * (TLI_R * raw + TLI_t) + t_ei);
      pt_full.x = eigen_point[0];
      pt_full.y = eigen_point[1];
      pt_full.z = eigen_point[2];
    }
  });
}


void IdwLioF::DownSample(){
  voxel_grid_fliter_.setInputCloud(scan_undistort_full_);
  voxel_grid_fliter_.filter(ds_undistort_);
}


struct ThreadACC{
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void IdwLioF::prepareObservationBuffers(std::size_t count) {
  abcd_vec_.resize(count);
  effect_knn_idxs_.resize(count);
  effect_mask_.assign(count, 0);
  effect_knn_mask_.assign(count, 0);
  point_raw_weights_.assign(count, 0.0);
  point_idw_weights_.assign(count, 0.0);
  observation_errors_.resize(count);
  observation_jacobians_.resize(count);
  observation_high_pitch_.assign(count, 0);
  if (g_voxel_statistics_normal_options.enable) {
    statistics_normals_.resize(count);
    statistics_normal_from_voxel_.assign(count, 0);
  } else {
    statistics_normals_.clear();
    statistics_normal_from_voxel_.clear();
  }

}

void IdwLioF::prepareStatisticsNormal(std::size_t index, const V3& point_world) {
  if (!g_voxel_statistics_normal_options.enable) return;
  const auto& plane = abcd_vec_[index];
  const V3d fitted_normal(plane[0], plane[1], plane[2]);
  V3d normal = fitted_normal;
  statistics_normal_from_voxel_[index] = ivox_->queryMapStatisticsNormal(point_world, fitted_normal, normal);
  statistics_normals_[index] = {{normal.x(), normal.y(), normal.z()}};
}

void IdwLioF::Observe() {
  const size_t ptsize = ds_undistort_->size();
  prepareObservationBuffers(ptsize);
  if (ptsize == 0) return;

  static std::vector<float> _lengths;
  static std::vector<float> _bin_floats;
  points_body_v3_.resize(ptsize);
  _lengths.resize(ptsize);
  _bin_floats.resize(ptsize);

  auto& is_high_pitch = observation_high_pitch_;

  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    _lengths[i] = points_body_v3_[i].norm();
  }

  ivox_->reset_max_group();

  kf_->UpdateObserve([&, this](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    const SE3 pose = kf_state.pose;
    const bool need_converge = kf_state.need_converge;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();


    if (!need_converge) {
      std::fill(is_high_pitch.begin(), is_high_pitch.end(), 0);
      if (g_enable_tbb) {
        parallelFor(
          tbb::blocked_range<size_t>(0, effect_knn_num_),
          [&](const tbb::blocked_range<size_t>& r) {
            KNNHeapType top_K;
            for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
              int idx = effect_knn_idxs_[r_s];
              V3& point_body = points_body_v3_[idx];
              V3 point_world = pose * point_body;

              top_K.reset();
              ivox_->getTopK(point_world, top_K);

              if (top_K.count < 4) {
                effect_mask_[idx] = false;
                effect_knn_mask_[idx] = false;
                continue;
              }
              effect_knn_mask_[idx] = true;

              effect_mask_[idx] = fit_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);


              if (effect_mask_[idx]) {
                scalar error;
                effect_mask_[idx] = compute_error(abcd_vec_[idx], point_world, _lengths[idx], error);
                if (effect_mask_[idx] && g_voxel_statistics_normal_options.enable)
                  prepareStatisticsNormal(idx, point_world);
              }
            }
        });
      } else {
        KNNHeapType top_K;
        for (size_t r_s = 0; r_s < effect_knn_num_; ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          top_K.reset();
          ivox_->getTopK(point_world, top_K);

          if (top_K.count < 4) {
            effect_mask_[idx] = false;
            effect_knn_mask_[idx] = false;
            continue;
          }
          effect_knn_mask_[idx] = true;

          effect_mask_[idx] = fit_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);

          if (effect_mask_[idx]) {
            scalar error;
            effect_mask_[idx] = compute_error(abcd_vec_[idx], point_world, _lengths[idx], error);
            if (effect_mask_[idx] && g_voxel_statistics_normal_options.enable)
              prepareStatisticsNormal(idx, point_world);
          }
        }
      }

      // ------------------------------------------------------
      // Histogram statistics and weight computation
      // ------------------------------------------------------

      const int hist_num_bins = std::max(1, std::min(360,
          static_cast<int>(std::round(360.0 / (2.0 * g_adaptive_sigma)))));
      constexpr int kMaxBins = 360;

      struct LocalHistogram {
        std::array<int, kMaxBins> bins;
        LocalHistogram() { bins.fill(0); }
      };

      tbb::enumerable_thread_specific<LocalHistogram> tls_hist;

      // Compute the normal-vector distribution density

      if (g_enable_tbb) {
        parallelFor(
          tbb::blocked_range<size_t>(0, effect_knn_num_),
          [&](const tbb::blocked_range<size_t>& r) {
            auto& local_bins = tls_hist.local().bins;
            for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
              int idx = effect_knn_idxs_[r_s];
              if (!effect_mask_[idx]) {
                _bin_floats[idx] = -1.0f;
                continue;
              }

              const double* statistics_normal = g_voxel_statistics_normal_options.enable
                  ? statistics_normals_[idx].data() : abcd_vec_[idx].data();
              const double nx = statistics_normal[0];
              const double ny = statistics_normal[1];
              const double nz = statistics_normal[2]; // Extract normal Z for pitch filtering

              // Check whether the point belongs to a high-elevation direction (Pitch Filter)
              const double abs_nz = g_voxel_statistics_normal_options.enable && statistics_normal_from_voxel_[idx]
                  ? std::min(1.0, std::abs(nz)) : std::abs(nz);
              double pitch_deg = std::asin(abs_nz) * 180.0 / M_PI;
              if (pitch_deg > g_pitch_exclude_min &&
                  pitch_deg < 180.0 - static_cast<double>(g_pitch_exclude_min)) {
                  is_high_pitch[idx] = true;
                  _bin_floats[idx] = -1.0f;
                  continue;
              }

              // Bin the positive normal direction
              double angle_rad_pos = std::atan2(ny, nx);
              if (angle_rad_pos < 0.0) angle_rad_pos += 2.0 * M_PI;

              const double bin_float_pos = angle_rad_pos * static_cast<double>(hist_num_bins) / (2.0 * M_PI);
              _bin_floats[idx] = static_cast<float>(static_cast<int>(bin_float_pos) % hist_num_bins);

              const int bin_pos = static_cast<int>(bin_float_pos) % hist_num_bins;
              local_bins[bin_pos] += g_soft_vote_scale;

              // Bin the negative normal direction (180 degrees apart)
              double angle_rad_neg = angle_rad_pos + M_PI;
              if (angle_rad_neg >= 2.0 * M_PI) angle_rad_neg -= 2.0 * M_PI;

              const double bin_float_neg = angle_rad_neg * static_cast<double>(hist_num_bins) / (2.0 * M_PI);

              const int bin_neg = static_cast<int>(bin_float_neg) % hist_num_bins;
              local_bins[bin_neg] += g_soft_vote_scale;
            }
        });
      } else {
        // Serial version
        auto& local_bins = tls_hist.local().bins;
        for (size_t r_s = 0; r_s < effect_knn_num_; ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          if (!effect_mask_[idx]) {
            _bin_floats[idx] = -1.0f;
            continue;
          }

          const double* statistics_normal = g_voxel_statistics_normal_options.enable
              ? statistics_normals_[idx].data() : abcd_vec_[idx].data();
          const double nx = statistics_normal[0];
          const double ny = statistics_normal[1];
          const double nz = statistics_normal[2];

          const double abs_nz = g_voxel_statistics_normal_options.enable && statistics_normal_from_voxel_[idx]
              ? std::min(1.0, std::abs(nz)) : std::abs(nz);
          double pitch_deg = std::asin(abs_nz) * 180.0 / M_PI;
          if (pitch_deg > g_pitch_exclude_min &&
              pitch_deg < 180.0 - static_cast<double>(g_pitch_exclude_min)) {
              is_high_pitch[idx] = true;
              _bin_floats[idx] = -1.0f;
              continue;
          }

          double angle_rad_pos = std::atan2(ny, nx);
          if (angle_rad_pos < 0.0) angle_rad_pos += 2.0 * M_PI;

          const double bin_float_pos = angle_rad_pos * static_cast<double>(hist_num_bins) / (2.0 * M_PI);
          _bin_floats[idx] = static_cast<float>(static_cast<int>(bin_float_pos) % hist_num_bins);

          const int bin_pos = static_cast<int>(bin_float_pos) % hist_num_bins;
          local_bins[bin_pos] += g_soft_vote_scale;

          double angle_rad_neg = angle_rad_pos + M_PI;
          if (angle_rad_neg >= 2.0 * M_PI) angle_rad_neg -= 2.0 * M_PI;

          const double bin_float_neg = angle_rad_neg * static_cast<double>(hist_num_bins) / (2.0 * M_PI);

          const int bin_neg = static_cast<int>(bin_float_neg) % hist_num_bins;
          local_bins[bin_neg] += g_soft_vote_scale;
        }
      }

      std::array<int, kMaxBins> angle_histogram{};
      angle_histogram.fill(0);
      for (const auto& local_hist : tls_hist) {
        for (int i = 0; i < hist_num_bins; ++i) {
          angle_histogram[i] += local_hist.bins[i];
        }
      }



      int valid_points_count = 0;
      for (size_t i = 0; i < effect_knn_num_; ++i) {
        if (effect_mask_[effect_knn_idxs_[i]]) valid_points_count++;
      }

      // Build the bin weight LUT
      std::vector<float> bin_weight_lut(hist_num_bins, 0.0f);

      for (int i = 0; i < hist_num_bins; ++i) {
        int raw_count = angle_histogram[i];

        const float bin_density = static_cast<float>(raw_count) / static_cast<float>(g_soft_vote_scale);

        // Guard against division by zero producing inf
        if (bin_density > 1e-6f) {
          bin_weight_lut[i] = std::pow(1.0f / bin_density, 1);
        } else {
          bin_weight_lut[i] = 0.0f;  // Empty bins get zero weight
        }
      }

      // Compute weights for normal points
      double sum_normal_weights = 0.0;
      int count_normal_points = 0;

      for (size_t i = 0; i < effect_knn_num_; ++i) {
        int idx = effect_knn_idxs_[i];
        if (!effect_mask_[idx]) {
          point_raw_weights_[idx] = 0.0;
          continue;
        }

        // Skip high-elevation points; they are handled later
        if (is_high_pitch[idx]) {
          continue;
        }

        // Use _bin_floats
        const double bin_float = static_cast<double>(_bin_floats[idx]);
        if (bin_float < 0) {
          continue;
        }

        const int idx_l_base = static_cast<int>(bin_float);
        const int idx_l = idx_l_base % hist_num_bins;
        float w = bin_weight_lut[idx_l];

        // Validate the weight
        if (std::isnan(w) || std::isinf(w) || w < 0) {
          w = 0.0f;
        }

        point_raw_weights_[idx] = w;

        sum_normal_weights += w;
        count_normal_points++;
      }

      // Collect normal-point weights for median computation
      std::vector<float> normal_weights;
      normal_weights.reserve(count_normal_points);

      for (size_t i = 0; i < effect_knn_num_; ++i) {
        int idx = effect_knn_idxs_[i];
        if (!effect_mask_[idx]) continue;
        if (is_high_pitch[idx]) continue;
        // Exclude points with _bin_floats < 0; their weights were not set properly
        if (_bin_floats[idx] < 0) continue;
        normal_weights.push_back(point_raw_weights_[idx]);
      }

      // Arithmetic mean over the same valid, non-high-pitch points.
      const double mean_weight = count_normal_points > 0
          ? sum_normal_weights / static_cast<double>(count_normal_points)
          : 0.0;

      // Compute the median for comparison or an alternative fallback.
      float median_weight = 0.0f;
      if (!normal_weights.empty()) {
        size_t n = normal_weights.size();
        std::nth_element(normal_weights.begin(), normal_weights.begin() + n / 2, normal_weights.end());
        if (n % 2 == 0) {
          float w1 = normal_weights[n / 2 - 1];
          float w2 = normal_weights[n / 2];
          std::nth_element(normal_weights.begin(), normal_weights.begin() + n / 2 - 1, normal_weights.end());
          w1 = normal_weights[n / 2 - 1];
          median_weight = (w1 + w2) * 0.5f;
        } else {
          median_weight = normal_weights[n / 2];
        }
      }

      // Select mean_weight or median_weight here. Fall back to a uniform base
      // when there are no usable ordinary weights.
      const double selected_weight = mean_weight;
      const double fallback_weight = std::isfinite(selected_weight) && selected_weight > 0.0
          ? selected_weight : 1.0;
      // Assign fallback_weight to high-elevation and _bin_floats<0 points, then normalize globally
      double sum_weights = 0.0;
      for (size_t i = 0; i < effect_knn_num_; ++i) {
          int idx = effect_knn_idxs_[i];
          if (!effect_mask_[idx]) continue;

          // Check both is_high_pitch and _bin_floats < 0
          if (is_high_pitch[idx] || _bin_floats[idx] < 0) {
              point_raw_weights_[idx] = fallback_weight;
          }
          sum_weights += point_raw_weights_[idx]; // Accumulate all weights
      }

      // Global weight normalization
      if (valid_points_count > 0 && (!std::isfinite(sum_weights) || sum_weights <= 0)) {
        for (size_t i = 0; i < effect_knn_num_; ++i) {
          const int idx = effect_knn_idxs_[i];
          if (effect_mask_[idx]) point_raw_weights_[idx] = 1.0;
        }
        sum_weights = valid_points_count;
      }
      double global_scale_factor = 1.0;
      if (sum_weights > 0) {
        global_scale_factor = static_cast<double>(valid_points_count) / sum_weights;
      }
      for (size_t i = 0; i < effect_knn_num_; ++i) {
        int idx = effect_knn_idxs_[i];
        if (effect_mask_[idx]) {
          point_raw_weights_[idx] *= global_scale_factor;//
        }
      }

    }

    // Freeze the normalized IDW weights in late iterations.
    if (!need_converge) point_idw_weights_ = point_raw_weights_;
    point_raw_weights_ = point_idw_weights_;

    // Finalize the valid observations and their Jacobians.
    parallelFor(tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& range) {
        for (size_t k = range.begin(); k < range.end(); ++k) {
          const int idx = effect_knn_idxs_[k];
          if (!effect_mask_[idx]) continue;
          scalar error;
          effect_mask_[idx] = compute_error(abcd_vec_[idx], pose * points_body_v3_[idx], _lengths[idx], error);
          if (!effect_mask_[idx]) { point_raw_weights_[idx] = 0; continue; }
          const auto& plane = abcd_vec_[idx];
          const V3d normal(plane[0], plane[1], plane[2]);
          auto& j = observation_jacobians_[idx];
          j.head<3>() = points_body_v3_[idx].cast<double>().cross(R_transpose * normal);
          j.tail<3>() = normal;
          observation_errors_[idx] = error;
        }
      });
    std::vector<int> active;
    active.reserve(effect_knn_num_);
    for (size_t k = 0; k < effect_knn_num_; ++k) {
      const int idx = effect_knn_idxs_[k];
      if (!effect_mask_[idx]) continue;
      active.push_back(idx);
    }
    tbb::enumerable_thread_specific<ThreadACC> tls_acc;
    parallelFor(tbb::blocked_range<size_t>(0, active.size()),
      [&](const tbb::blocked_range<size_t>& range) {
        auto& acc = tls_acc.local();
        for (size_t k = range.begin(); k < range.end(); ++k) {
          const int idx = active[k];
          const auto& j = observation_jacobians_[idx];
          const double precision = 1000.0 * point_raw_weights_[idx];
          acc.HTVH.noalias() += precision * j * j.transpose();
          acc.HTVr.noalias() -= precision * j * observation_errors_[idx];
        }
      });

    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
    }
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    if(need_converge) return;

    int _effect_knn_num = 0;
    for(size_t i = 0; i < effect_knn_num_; ++i){
      int idx = effect_knn_idxs_[i];
      if(!effect_knn_mask_[idx]) continue;
      effect_knn_idxs_[_effect_knn_num] = idx;
      _effect_knn_num++;
    }

    effect_knn_num_ = _effect_knn_num;

  });

  frame_num_++;
}



void IdwLioF::UpdateMap() {
  const bool has_observations = std::any_of(effect_mask_.begin(), effect_mask_.end(), [](uint8_t valid) { return valid != 0; });
  if (!has_observations) return;
  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void IdwLioF::Output(){
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);  

  // Observe has completed every IEKF iteration. Publish the very same final
  // weights used by the last normal equations, before map output can be throttled.
  data_wrapper_->pub_point_weights(points_body_v3_, kf_->GetSE3(), effect_mask_.data(),
      point_raw_weights_.data(), effect_mask_.size(),
      ros::Time().fromSec(kf_->GetTime()));

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }

  if (data_wrapper_) {
    const auto pose = kf_->GetSE3();
    const ros::Time stamp = ros::Time().fromSec(kf_->GetTime());
    data_wrapper_->publishCovariance(kf_->GetCov().block<3, 3>(3, 3).cast<double>(),
                                     pose.t_.cast<double>(), stamp);
    data_wrapper_->pub_observation_diagnostics(points_body_v3_, pose, abcd_vec_,
        effect_mask_.data(), point_raw_weights_.data(), effect_mask_.size(),
        observation_high_pitch_, stamp, statistics_normals_);
  }
}

} // namespace END.
