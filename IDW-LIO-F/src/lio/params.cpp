

#include "lio/params.h"

using namespace std;
using namespace IDW_LIO_F_BASIC;

namespace IDW_LIO_F{

  VoxelStatisticsNormalOptions voxelMapStatisticsOptions() {
    return g_voxel_statistics_normal_options;
  }

  std::atomic<bool> g_flag_run = true; 
  bool g_flg_map_init = true;

  bool   g_save_map;
  bool   g_if_filter; 
  string g_save_map_dir;
  string g_map_name;
  float  g_map_ds_size;
  int    g_pcd_save_interval;
  
  string g_imu_topic;
  string g_lidar_topic;

  int    g_lidar_type;
  float  g_blind2;
  float  g_maxrange2;
  int    g_filter_rate;
  bool   g_enable_downsample;
  float  g_voxel_fliter_size;

  int    g_imu_type;
  double g_gravity_norm = 9.7946;
  double g_imu_na;
  double g_imu_ng;
  double g_imu_nba;
  double g_imu_nbg;

  SE3 g_lidar_imu;
  SE3 g_odom_robo = SE3();
  M3  g_lidar_robo_yaw = M3::Identity();

  /// hash_map
  std::size_t g_ivox_capacity = 100000;
  float       g_ivox_resolution = 0.5;

  /// kf
  int g_kf_type = 1;                // 1: ESKF, 2: InESKF
  int g_kf_max_iterations = 4;
  bool g_kf_align_gravity = true;
  double g_kf_quit_eps;

  /// output
  bool g_2_robot    = false;
  bool g_2_plan_env_world = false; 
  bool g_2_plan_env_body  = false;
  bool g_2_ml_map = false;
  bool g_visual_map = true;
  bool g_visual_dense = false;
  int  g_pub_step;

  /// for planner
  bool g_planner_enable;

  ResidualType g_residual_type = PROB;


  bool g_enable_ahrs_initalization = false;
  bool g_transform_imu_input = false;
  bool g_jt128_imu = false;
  bool g_enable_tbb = true;
  int g_soft_vote_scale = 10000;
  double g_adaptive_sigma = 180.0;
  VoxelStatisticsNormalOptions g_voxel_statistics_normal_options;
  std::string g_plane_fit_method = "pca";
  int g_pitch_exclude_min = 45;
  bool g_save_tum = true;
  std::string g_trajectory_file;
  std::string g_output_directory;
}
