

#ifndef IDW_LIO_F_H_
#define IDW_LIO_F_H_

#include <queue>
#include <cstdint>
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "params.h"
#include "ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"
#include "ros/ROSWrapper.h"

namespace IDW_LIO_F{

class IdwLioF{
public:
  IdwLioF(){};
  ~IdwLioF() = default;

  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  virtual void init();
  void process();
  void saveMap();

protected:
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  virtual bool kf_init();
  bool kf_init_ahrs();
  virtual bool map_init();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  void prepareObservationBuffers(std::size_t count);
  void prepareStatisticsNormal(std::size_t index, const IDW_LIO_F_BASIC::V3& point_world);
  virtual void UpdateMap();
  virtual void Output();
  void caceData();
  void ProcessCaceMap();

  using StateFn = void (IdwLioF::*)();
  using OctVoxMapType = OctVoxMap<IDW_LIO_F_BASIC::V3, IDW_LIO_F_BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, IDW_LIO_F_BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<IDW_LIO_F_BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  IDW_LIO_F_BASIC::CloudPtr scan_undistort_full_;
  IDW_LIO_F_BASIC::CloudPtr ds_undistort_;
  IDW_LIO_F_BASIC::CloudPtr point_map_, world_pc_, ds_world_;
  int frame_num_ = 0;
  IDW_LIO_F_BASIC::SE3 sys_init_pose_;
  IDW_LIO_F_BASIC::SE3 last_pose_;

  std::size_t effect_knn_num_ = 0;
  IDW_LIO_F_BASIC::VV3 points_world_v3_, points_body_v3_;
  std::vector<uint8_t> effect_mask_, effect_knn_mask_, observation_high_pitch_;
  std::vector<double> point_raw_weights_;
  std::vector<double> point_idw_weights_, observation_errors_;
  std::vector<IDW_LIO_F_BASIC::V6d> observation_jacobians_;
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<IDW_LIO_F_BASIC::M6, IDW_LIO_F_BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  // Optional map statistics used only for IDW normal distribution.
  std::vector<std::array<double, 3>> statistics_normals_;
  std::vector<uint8_t> statistics_normal_from_voxel_;
  int pcd_index_ = -1;

};

} // namespace END.

#endif


