#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/dataset.h>  // gtsam
#include <std_srvs/Empty.h>
#include <GeographicLib/Geocentric.hpp>
#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/Geoid.hpp>
#include <csignal>
#include <omp.h>

#include "dataSaver.h"
#include "idw_lio_o/cloud_info.h"
#include "idw_lio_o/save_map.h"
#include "utility.h"

using namespace gtsam;

using symbol_shorthand::B;  // Bias  (ax,ay,az,gx,gy,gz)
using symbol_shorthand::G;  // GPS pose
using symbol_shorthand::V;  // Vel   (xdot,ydot,zdot)
using symbol_shorthand::X;  // Pose3 (x,y,z,r,p,y)

/*
 * A point cloud type that has 6D pose info ([x,y,z,roll,pitch,yaw] intensity is
 * time stamp)
 */
struct PointXYZIRPYT {
    PCL_ADD_POINT4D

    PCL_ADD_INTENSITY;  // preferred way of adding a XYZ+padding
    float roll;
    float pitch;
    float yaw;
    double time;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW  // make sure our new allocators are aligned
} EIGEN_ALIGN16;  // enforce SSE padding for correct memory alignment

POINT_CLOUD_REGISTER_POINT_STRUCT(
        PointXYZIRPYT,
        (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
                float, roll, roll)(float, pitch, pitch)(float, yaw, yaw)(double, time,
                                                                         time))

typedef PointXYZIRPYT PointTypePose;

class mapOptimization : public ParamServer {
public:
    NonlinearFactorGraph gtSAMgraph;
    Values initialEstimate;
    Values optimizedEstimate;
    ISAM2 *isam;
    Values isamCurrentEstimate;
    Eigen::MatrixXd poseCovariance;

    ros::Publisher pubLaserCloudSurround;
    ros::Publisher pubLaserOdometryGlobal;
    ros::Publisher pubLaserOdometryIncremental;
    ros::Publisher pubKeyPoses;
    ros::Publisher pubPath;
    ros::Publisher pubGPSOdometry;

    ros::Publisher pubHistoryKeyFrames;
    ros::Publisher pubIcpKeyFrames;
    ros::Publisher pubRecentKeyFrames;
    ros::Publisher pubRecentKeyFrame;
    ros::Publisher pubCloudRegisteredRaw;
    ros::Publisher pubCloudRaw;
    ros::Publisher pubLoopConstraintEdge;
    ros::Publisher pubGpsConstraintEdge;

    ros::Publisher pubSLAMInfo;

    ros::Subscriber subCloud;
    ros::Subscriber subGPS;
    ros::Subscriber subLoop;

    ros::ServiceServer srvSaveMap;

    std::deque<nav_msgs::Odometry> gpsQueue;
    idw_lio_o::cloud_info cloudInfo;

    vector<pcl::PointCloud<PointType>::Ptr> cornerCloudKeyFrames;
    vector<pcl::PointCloud<PointType>::Ptr> surfCloudKeyFrames;
    vector<pcl::PointCloud<PointType>::Ptr> laserCloudRawKeyFrames;

    std::vector<Eigen::Matrix4d> keyframePosestrans;
    std::vector<nav_msgs::Odometry> keyframeRawOdom;
    std::vector<double> keyframeTimes;
    //    std::queue<nav_msgs::Odometry::ConstPtr> odometryBuf;
    std::vector<sensor_msgs::PointCloud2> keyframeCloudDeskewed;
    std::vector<double> keyframeDistances;
    std::vector<gtsam::GPSFactor> keyframeGPSfactor;

    pcl::PointCloud<PointType>::Ptr cloudKeyPoses3D;
    pcl::PointCloud<PointType>::Ptr cloudKeyGPSPoses3D;
    pcl::PointCloud<PointTypePose>::Ptr cloudKeyPoses6D;
    pcl::PointCloud<PointType>::Ptr copy_cloudKeyPoses3D;
    pcl::PointCloud<PointType>::Ptr copy_cloudKeyPoses2D;
    pcl::PointCloud<PointTypePose>::Ptr copy_cloudKeyPoses6D;

    pcl::PointCloud<PointType>::Ptr
            laserCloudCornerLast;  // corner feature set from odoOptimization
    pcl::PointCloud<PointType>::Ptr
            laserCloudSurfLast;  // surf feature set from odoOptimization
    pcl::PointCloud<PointType>::Ptr
            laserCloudCornerLastDS;  // downsampled corner feature set from
    // odoOptimization
    pcl::PointCloud<PointType>::Ptr
            laserCloudSurfLastDS;  // downsampled surf feature set from
    // odoOptimization

    pcl::PointCloud<PointType>::Ptr laserCloudRaw;    // giseop
    pcl::PointCloud<PointType>::Ptr laserCloudRawDS;  // giseop

    pcl::PointCloud<PointType>::Ptr laserCloudOri;
    pcl::PointCloud<PointType>::Ptr coeffSel;

    std::vector<PointType>
            laserCloudOriCornerVec;  // corner point holder for parallel computation
    std::vector<PointType> coeffSelCornerVec;
    std::vector<bool> laserCloudOriCornerFlag;
    std::vector<PointType>
            laserCloudOriSurfVec;  // surf point holder for parallel computation
    std::vector<PointType> coeffSelSurfVec;
    std::vector<bool> laserCloudOriSurfFlag;

    map<int, pair<pcl::PointCloud<PointType>, pcl::PointCloud<PointType>>>
            laserCloudMapContainer;
    pcl::PointCloud<PointType>::Ptr laserCloudCornerFromMap;
    pcl::PointCloud<PointType>::Ptr laserCloudSurfFromMap;
    pcl::PointCloud<PointType>::Ptr laserCloudCornerFromMapDS;
    pcl::PointCloud<PointType>::Ptr laserCloudSurfFromMapDS;

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeCornerFromMap;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurfFromMap;

    pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurroundingKeyPoses;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeHistoryKeyPoses;

    pcl::VoxelGrid<PointType> downSizeFilterCorner;
    pcl::VoxelGrid<PointType> downSizeFilterSurf;
    pcl::VoxelGrid<PointType> downSizeFilterICP;
    pcl::VoxelGrid<PointType>
            downSizeFilterSurroundingKeyPoses;        // for surrounding key poses of
    // scan-to-map optimization
    pcl::VoxelGrid<PointType> downSizeFilterRaw;

    std::unique_ptr<DataSaver> dataSaverPtr;

    bool flg_exit = false;
    int lastLoopIndex = -1;

    ros::Time timeLaserInfoStamp;
    double timeLaserInfoCur;
    // double timeStampInitial;

    float transformTobeMapped[6];

    std::mutex mtx;
    std::mutex mtxLoopInfo;
    std::mutex mtxGpsInfo;
    std::mutex mtxGraph;

    // Eigen::Affine3f transGPS;
    // Eigen::Vector3d transLLA;
    Eigen::Vector3d originLLA;
    // bool gpsAvialble = false;
    bool systemInitialized = false;
    bool gpsTransfromInit = false;
    GeographicLib::LocalCartesian geo_converter;

    bool isDegenerate = false;
    cv::Mat matP;

    int laserCloudCornerFromMapDSNum = 0;
    int laserCloudSurfFromMapDSNum = 0;
    int laserCloudCornerLastDSNum = 0;
    int laserCloudSurfLastDSNum = 0;

    bool aLoopIsClosed = false;
    map<int, int> loopIndexContainer;  // from new to old
    map<int, int> gpsIndexContainer;   // from new to old
    vector<pair<int, int>> loopIndexQueue;
    vector<gtsam::Pose3> loopPoseQueue;
    vector<gtsam::noiseModel::Diagonal::shared_ptr> loopNoiseQueue;
    deque<std_msgs::Float64MultiArray> loopInfoVec;
    nav_msgs::Path globalPath;
    // nav_msgs::Path globalGpsPath;
    Eigen::Affine3f transPointAssociateToMap;
    Eigen::Affine3f incrementalOdometryAffineFront;
    Eigen::Affine3f incrementalOdometryAffineBack;

    // Normal density weighting variables
    std::vector<Eigen::Vector4f> surfPlaneCoeffs;    // Plane coefficients [nx, ny, nz, d] for each surf point
    std::vector<float> surfPointWeights;             // Weight for each surf point
    std::vector<bool> surfIsHighPitch;               // Flag for high pitch points

    //  GpsTools gpsTools;
    //  Eigen::Vector3d optimized_lla;
    //  std::vector<Eigen::Vector3d> lla_vector;

    //  string savePCDDirectory;
    //  string scene_name;

    mapOptimization() {
        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.1;
        parameters.relinearizeSkip = 1;
        isam = new ISAM2(parameters);

        if (useGPS) {
            pubGPSOdometry = nh.advertise<sensor_msgs::NavSatFix>("lio_sam_6axis/mapping/odometry_gps", 1);
        }

        pubKeyPoses = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/trajectory", 1);
        pubLaserCloudSurround = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/map_global", 1);
        pubLaserOdometryGlobal =
                nh.advertise<nav_msgs::Odometry>("lio_sam_6axis/mapping/odometry", 1);
        pubLaserOdometryIncremental = nh.advertise<nav_msgs::Odometry>(
                "lio_sam_6axis/mapping/odometry_incremental", 1);
        pubPath = nh.advertise<nav_msgs::Path>("/path", 1);

        subCloud = nh.subscribe<idw_lio_o::cloud_info>(
                "lio_sam_6axis/feature/cloud_info", 1,
                &mapOptimization::laserCloudInfoHandler, this,
                ros::TransportHints().tcpNoDelay());

        subGPS = nh.subscribe<nav_msgs::Odometry>(
                "gps_odom", 200, &mapOptimization::gpsHandler, this,
                ros::TransportHints().tcpNoDelay());

        subLoop = nh.subscribe<std_msgs::Float64MultiArray>(
                "lio_loop/loop_closure_detection", 1, &mapOptimization::loopInfoHandler,
                this, ros::TransportHints().tcpNoDelay());
        srvSaveMap = nh.advertiseService("lio_sam_6axis/save_map",
                                         &mapOptimization::saveMapService, this);

        pubHistoryKeyFrames = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/icp_loop_closure_history_cloud", 1);
        pubIcpKeyFrames = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/icp_loop_closure_corrected_cloud", 1);
        pubLoopConstraintEdge = nh.advertise<visualization_msgs::MarkerArray>(
                "/lio_sam_6axis/mapping/loop_closure_constraints", 1);
        pubGpsConstraintEdge = nh.advertise<visualization_msgs::MarkerArray>(
                "/lio_sam_6axis/mapping/gps_constraints", 1);

        pubRecentKeyFrames = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/map_local", 1);
        pubRecentKeyFrame = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/cloud_registered", 1);
        pubCloudRegisteredRaw = nh.advertise<sensor_msgs::PointCloud2>(
                "lio_sam_6axis/mapping/cloud_registered_raw", 1);
        pubCloudRaw = nh.advertise<sensor_msgs::PointCloud2>("cloud_deskewed", 1);

        pubSLAMInfo = nh.advertise<idw_lio_o::cloud_info>(
                "lio_sam_6axis/mapping/slam_info", 1);

        downSizeFilterCorner.setLeafSize(
                mappingCornerLeafSize, mappingCornerLeafSize, mappingCornerLeafSize);
        downSizeFilterSurf.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize,
                                       mappingSurfLeafSize);
        downSizeFilterICP.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize,
                                      mappingSurfLeafSize);
        downSizeFilterSurroundingKeyPoses.setLeafSize(
                surroundingKeyframeDensity, surroundingKeyframeDensity,
                surroundingKeyframeDensity);  // for surrounding key poses of
        // scan-to-map optimization

        const float rawMapFilterSize = 0.5;  // giseop
        downSizeFilterRaw.setLeafSize(rawMapFilterSize, rawMapFilterSize,
                                      rawMapFilterSize);  // giseop

        // set log dir
        dataSaverPtr = std::make_unique<DataSaver>(saveDirectory, sequence);
        dataSaverPtr->setMapDir(savePCDDirectory);
        // use imu frame when saving map
        dataSaverPtr->setExtrinc(true, t_body_sensor, q_body_sensor);
        dataSaverPtr->setConfigDir(configDirectory);

        allocateMemory();
        std::cout << savePCDDirectory << std::endl;
        std::cout << sequence << std::endl;
    }

    void allocateMemory() {
        cloudKeyPoses3D.reset(new pcl::PointCloud<PointType>());
        cloudKeyGPSPoses3D.reset(new pcl::PointCloud<PointType>());
        cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());
        copy_cloudKeyPoses3D.reset(new pcl::PointCloud<PointType>());
        copy_cloudKeyPoses2D.reset(new pcl::PointCloud<PointType>());
        copy_cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());

        kdtreeSurroundingKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());
        kdtreeHistoryKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());

        laserCloudCornerLast.reset(
                new pcl::PointCloud<PointType>());  // corner feature set from
        // odoOptimization
        laserCloudSurfLast.reset(
                new pcl::PointCloud<PointType>());  // surf feature set from
        // odoOptimization
        laserCloudCornerLastDS.reset(
                new pcl::PointCloud<PointType>());  // downsampled corner featuer set
        // from odoOptimization
        laserCloudSurfLastDS.reset(
                new pcl::PointCloud<PointType>());  // downsampled surf featuer set from
        // odoOptimization

        laserCloudRaw.reset(new pcl::PointCloud<PointType>());    // giseop
        laserCloudRawDS.reset(new pcl::PointCloud<PointType>());  // giseop

        laserCloudOri.reset(new pcl::PointCloud<PointType>());
        coeffSel.reset(new pcl::PointCloud<PointType>());

        laserCloudOriCornerVec.resize(N_SCAN * Horizon_SCAN);
        coeffSelCornerVec.resize(N_SCAN * Horizon_SCAN);
        laserCloudOriCornerFlag.resize(N_SCAN * Horizon_SCAN);
        laserCloudOriSurfVec.resize(N_SCAN * Horizon_SCAN);
        coeffSelSurfVec.resize(N_SCAN * Horizon_SCAN);
        laserCloudOriSurfFlag.resize(N_SCAN * Horizon_SCAN);

        std::fill(laserCloudOriCornerFlag.begin(), laserCloudOriCornerFlag.end(),
                  false);
        std::fill(laserCloudOriSurfFlag.begin(), laserCloudOriSurfFlag.end(),
                  false);

        // Normal density weighting variables
        surfPlaneCoeffs.resize(N_SCAN * Horizon_SCAN);
        surfPointWeights.resize(N_SCAN * Horizon_SCAN);
        surfIsHighPitch.resize(N_SCAN * Horizon_SCAN);
        std::fill(surfPointWeights.begin(), surfPointWeights.end(), 1.0f);
        std::fill(surfIsHighPitch.begin(), surfIsHighPitch.end(), false);

        laserCloudCornerFromMap.reset(new pcl::PointCloud<PointType>());
        laserCloudSurfFromMap.reset(new pcl::PointCloud<PointType>());
        laserCloudCornerFromMapDS.reset(new pcl::PointCloud<PointType>());
        laserCloudSurfFromMapDS.reset(new pcl::PointCloud<PointType>());

        kdtreeCornerFromMap.reset(new pcl::KdTreeFLANN<PointType>());
        kdtreeSurfFromMap.reset(new pcl::KdTreeFLANN<PointType>());

        for (int i = 0; i < 6; ++i) {
            transformTobeMapped[i] = 0;
        }

        matP = cv::Mat(6, 6, CV_32F, cv::Scalar::all(0));
    }

    void laserCloudInfoHandler(const idw_lio_o::cloud_infoConstPtr &msgIn) {
        // extract time stamp
        timeLaserInfoStamp = msgIn->header.stamp;
        timeLaserInfoCur = msgIn->header.stamp.toSec();

        // extract info and feature cloud
        cloudInfo = *msgIn;
        pcl::fromROSMsg(msgIn->cloud_corner, *laserCloudCornerLast);
        pcl::fromROSMsg(msgIn->cloud_surface, *laserCloudSurfLast);
        pcl::fromROSMsg(msgIn->cloud_deskewed, *laserCloudRaw);  // deskewed data

        std::lock_guard<std::mutex> lock(mtx);

        static double timeLastProcessing = -1;
        if (timeLaserInfoCur - timeLastProcessing >= mappingProcessInterval) {
            timeLastProcessing = timeLaserInfoCur;

            updateInitialGuess();

            if (systemInitialized) {
                extractSurroundingKeyFrames();

                downsampleCurrentScan();

                scan2MapOptimization();

                saveKeyFramesAndFactor();

                correctPoses();

                publishOdometry();

                publishFrames();
            }
        }
    }

    void gpsHandler(const nav_msgs::Odometry::ConstPtr &gpsMsg) {
        if (useGPS) {
            mtxGpsInfo.lock();
            gpsQueue.push_back(*gpsMsg);
            mtxGpsInfo.unlock();
        }
    }

    void pointAssociateToMap(PointType const *const pi, PointType *const po) {
        po->x = transPointAssociateToMap(0, 0) * pi->x +
                transPointAssociateToMap(0, 1) * pi->y +
                transPointAssociateToMap(0, 2) * pi->z +
                transPointAssociateToMap(0, 3);
        po->y = transPointAssociateToMap(1, 0) * pi->x +
                transPointAssociateToMap(1, 1) * pi->y +
                transPointAssociateToMap(1, 2) * pi->z +
                transPointAssociateToMap(1, 3);
        po->z = transPointAssociateToMap(2, 0) * pi->x +
                transPointAssociateToMap(2, 1) * pi->y +
                transPointAssociateToMap(2, 2) * pi->z +
                transPointAssociateToMap(2, 3);
        po->intensity = pi->intensity;
    }

    pcl::PointCloud<PointType>::Ptr transformPointCloud(
            pcl::PointCloud<PointType>::Ptr cloudIn, PointTypePose *transformIn) {
        pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

        int cloudSize = cloudIn->size();
        cloudOut->resize(cloudSize);

        Eigen::Affine3f transCur = pcl::getTransformation(
                transformIn->x, transformIn->y, transformIn->z, transformIn->roll,
                transformIn->pitch, transformIn->yaw);

#pragma omp parallel for num_threads(numberOfCores)
        for (int i = 0; i < cloudSize; ++i) {
            const auto &pointFrom = cloudIn->points[i];
            cloudOut->points[i].x = transCur(0, 0) * pointFrom.x +
                                    transCur(0, 1) * pointFrom.y +
                                    transCur(0, 2) * pointFrom.z + transCur(0, 3);
            cloudOut->points[i].y = transCur(1, 0) * pointFrom.x +
                                    transCur(1, 1) * pointFrom.y +
                                    transCur(1, 2) * pointFrom.z + transCur(1, 3);
            cloudOut->points[i].z = transCur(2, 0) * pointFrom.x +
                                    transCur(2, 1) * pointFrom.y +
                                    transCur(2, 2) * pointFrom.z + transCur(2, 3);
            cloudOut->points[i].intensity = pointFrom.intensity;
        }
        return cloudOut;
    }

    gtsam::Pose3 pclPointTogtsamPose3(PointTypePose thisPoint) {
        return gtsam::Pose3(
                gtsam::Rot3::RzRyRx(double(thisPoint.roll), double(thisPoint.pitch),
                                    double(thisPoint.yaw)),
                gtsam::Point3(double(thisPoint.x), double(thisPoint.y),
                              double(thisPoint.z)));
    }

    gtsam::Pose3 trans2gtsamPose(float transformIn[]) {
        return gtsam::Pose3(
                gtsam::Rot3::RzRyRx(transformIn[0], transformIn[1], transformIn[2]),
                gtsam::Point3(transformIn[3], transformIn[4], transformIn[5]));
    }

    Eigen::Affine3f pclPointToAffine3f(PointTypePose thisPoint) {
        return pcl::getTransformation(thisPoint.x, thisPoint.y, thisPoint.z,
                                      thisPoint.roll, thisPoint.pitch,
                                      thisPoint.yaw);
    }

    Eigen::Affine3f trans2Affine3f(float transformIn[]) {
        return pcl::getTransformation(transformIn[3], transformIn[4],
                                      transformIn[5], transformIn[0],
                                      transformIn[1], transformIn[2]);
    }

    PointTypePose trans2PointTypePose(float transformIn[]) {
        PointTypePose thisPose6D;
        thisPose6D.x = transformIn[3];
        thisPose6D.y = transformIn[4];
        thisPose6D.z = transformIn[5];
        thisPose6D.roll = transformIn[0];
        thisPose6D.pitch = transformIn[1];
        thisPose6D.yaw = transformIn[2];
        return thisPose6D;
    }

    bool syncGPS(std::deque<nav_msgs::Odometry> &gpsBuf,
                 nav_msgs::Odometry &aligedGps, double timestamp,
                 double eps_cam) {
        bool hasGPS = false;
        while (!gpsQueue.empty()) {
            mtxGpsInfo.lock();
            if (gpsQueue.front().header.stamp.toSec() < timestamp - eps_cam) {
                // message too old
                gpsQueue.pop_front();
                mtxGpsInfo.unlock();
            } else if (gpsQueue.front().header.stamp.toSec() > timestamp + eps_cam) {
                // message too new
                mtxGpsInfo.unlock();
                break;
            } else {
                hasGPS = true;
                aligedGps = gpsQueue.front();
                gpsQueue.pop_front();
//                if (debugGps)
//                    ROS_INFO("GPS time offset %f ",
//                             aligedGps.header.stamp.toSec() - timestamp);
                mtxGpsInfo.unlock();
            }
        }

        if (hasGPS)
            return true;
        else
            return false;
    }

    bool saveMapService(std_srvs::Empty::Request &req,
                        std_srvs::Empty::Response &res) {
        if (cloudKeyPoses6D->size() < 1) {
            ROS_INFO("NO ENCOUGH POSE!");
            return false;
        }

        Eigen::Vector3d optimized_lla;
        if (useGPS) {
            Eigen::Vector3d first_point(cloudKeyPoses6D->at(0).x,
                                        cloudKeyPoses6D->at(0).y,
                                        cloudKeyPoses6D->at(0).z);
            // we save optimized origin gps point
            geo_converter.Reverse(first_point[0], first_point[1], first_point[2], optimized_lla[0], optimized_lla[1],
                                  optimized_lla[2]);

            std::cout << std::setprecision(9)
                      << "origin LLA: " << originLLA.transpose() << std::endl;
            std::cout << std::setprecision(9)
                      << "optimized LLA: " << optimized_lla.transpose() << std::endl;
            dataSaverPtr->saveOriginGPS(optimized_lla);
        }
        geo_converter.Reset(optimized_lla[0], optimized_lla[1], optimized_lla[2]);

        vector<pcl::PointCloud<PointType>::Ptr> keyframePc;
        std::vector<Eigen::Vector3d> lla_vec;
        std::vector<geometry_msgs::TransformStamped> transform_vec;
        // pcl::PointCloud<PointType>::Ptr temp_ptr(new pcl::PointCloud<PointType>);
        std::vector<nav_msgs::Odometry> keyframePosesOdom;

        for (int i = 0; i < cloudKeyPoses6D->size(); ++i) {
            mtx.lock();
            PointTypePose p = cloudKeyPoses6D->at(i);
            mtx.unlock();

            // keyframeTimes.push_back(p.time);
            //            Eigen::Translation3d tf_trans(p.x, p.y, p.z);
            //            Eigen::AngleAxisd rot_x(p.roll, Eigen::Vector3d::UnitX());
            //            Eigen::AngleAxisd rot_y(p.pitch, Eigen::Vector3d::UnitY());
            //            Eigen::AngleAxisd rot_z(p.yaw, Eigen::Vector3d::UnitZ());
            //            Eigen::Matrix4d trans = (tf_trans * rot_z * rot_y *
            //            rot_x).matrix(); keyframePosestrans.push_back(trans);

            nav_msgs::Odometry laserOdometryROS;
            laserOdometryROS.header.stamp = ros::Time().fromSec(p.time);
            laserOdometryROS.header.frame_id = odometryFrame;
            laserOdometryROS.child_frame_id = lidarFrame;
            laserOdometryROS.pose.pose.position.x = p.x;
            laserOdometryROS.pose.pose.position.y = p.y;
            laserOdometryROS.pose.pose.position.z = p.z;
            laserOdometryROS.pose.pose.orientation =
                    tf::createQuaternionMsgFromRollPitchYaw(p.roll, p.pitch, p.yaw);
            keyframePosesOdom.push_back(laserOdometryROS);

            //            temp_ptr->clear();
            //            *temp_ptr += *surfCloudKeyFrames.at(i);
            //            *temp_ptr += *cornerCloudKeyFrames.at(i);
            //            keyframePc.push_back(temp_ptr);

            geometry_msgs::TransformStamped transform_msg;
            transform_msg.header.stamp = ros::Time().fromSec(p.time);
            transform_msg.header.frame_id = odometryFrame;
            transform_msg.child_frame_id = lidarFrame;
            transform_msg.transform.translation.x = p.x;
            transform_msg.transform.translation.y = p.y;
            transform_msg.transform.translation.z = p.z;
            transform_msg.transform.rotation =
                    tf::createQuaternionMsgFromRollPitchYaw(p.roll, p.pitch, p.yaw);
            transform_vec.push_back(transform_msg);

            if (useGPS) {
                // we save optimized origin gps point, maybe the altitude value need to
                // be fixes
                Eigen::Vector3d first_point(p.x, p.y, p.z);
                Eigen::Vector3d lla_point;
                geo_converter.Reverse(first_point[0], first_point[1], first_point[2], lla_point[0], lla_point[1],
                                      lla_point[2]);
                lla_vec.push_back(lla_point);
            }
        }

        dataSaverPtr->saveTimes(keyframeTimes);
        dataSaverPtr->saveOptimizedVerticesTUM(isamCurrentEstimate);
        //dataSaverPtr->saveOptimizedVerticesKITTI(isamCurrentEstimate);
        dataSaverPtr->saveOdometryVerticesTUM(keyframeRawOdom);
        // dataSaverPtr->saveResultBag(keyframePosesOdom, keyframeCloudDeskewed, transform_vec);
        if (useGPS) dataSaverPtr->saveKMLTrajectory(lla_vec);

        /** always remember do not call this service if your databag do not play over!!!!!!!!*/
        mtxGraph.lock();
        dataSaverPtr->saveGraphGtsam(gtSAMgraph, isam, isamCurrentEstimate);
        mtxGraph.unlock();

        std::cout << "Times, isam, raw_odom, pose_odom, pose3D, pose6D: "
                  << keyframeTimes.size() << " " << isamCurrentEstimate.size()
                  << ", " << keyframeRawOdom.size() << " "
                  << keyframePosesOdom.size() << " " << cloudKeyPoses3D->size()
                  << " " << cloudKeyPoses6D->size() << std::endl;
        std::cout << "key_cloud, surf, corner, raw_frame size: "
                  << keyframePc.size() << " " << surfCloudKeyFrames.size() << " "
                  << cornerCloudKeyFrames.size() << " "
                  << laserCloudRawKeyFrames.size() << std::endl;

        pcl::PointCloud<PointType>::Ptr globalCornerCloud(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalCornerCloudDS(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalSurfCloud(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalSurfCloudDS(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalRawCloud(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalRawCloudDS(
                new pcl::PointCloud<PointType>());

        pcl::PointCloud<PointType>::Ptr globalMapCloud(
                new pcl::PointCloud<PointType>());
        for (int i = 0; i < (int) cloudKeyPoses3D->size(); i++) {
            *globalCornerCloud += *transformPointCloud(cornerCloudKeyFrames[i],
                                                       &cloudKeyPoses6D->points[i]);
            *globalSurfCloud += *transformPointCloud(surfCloudKeyFrames[i],
                                                     &cloudKeyPoses6D->points[i]);
            /** if you want to save the origin deskewed point cloud, but not only feature map*/
//            *globalRawCloud += *transformPointCloud(laserCloudRawKeyFrames[i],
//                                                    &cloudKeyPoses6D->points[i]);
            cout << "\r" << std::flush << "Processing feature cloud " << i << " of "
                 << cloudKeyPoses6D->size() << " ..." << std::endl;
        }

        downSizeFilterCorner.setInputCloud(globalCornerCloud);
        downSizeFilterCorner.setLeafSize(globalMapLeafSize, globalMapLeafSize, globalMapLeafSize);
        downSizeFilterCorner.filter(*globalCornerCloudDS);

        downSizeFilterSurf.setInputCloud(globalSurfCloud);
        downSizeFilterSurf.setLeafSize(globalMapLeafSize, globalMapLeafSize, globalMapLeafSize);
        downSizeFilterSurf.filter(*globalSurfCloudDS);

        // save global point cloud map
        *globalMapCloud += *globalCornerCloudDS;
        *globalMapCloud += *globalSurfCloudDS;
        // *globalMapCloud += *globalRawCloud;

//        downSizeFilterSurf.setInputCloud(globalRawCloud);
//        downSizeFilterSurf.setLeafSize(globalMapLeafSize, globalMapLeafSize,
//                                       globalMapLeafSize);
//        downSizeFilterSurf.filter(*globalRawCloudDS);

        /** if you need to downsample the final map, 0.5m is ok*/
        downSizeFilterSurf.setInputCloud(globalMapCloud);
        downSizeFilterSurf.setLeafSize(globalMapLeafSize, globalMapLeafSize, globalMapLeafSize);
        downSizeFilterSurf.filter(*globalMapCloud);


        std::cout << "global map size: " << globalMapCloud->size() << " " << globalRawCloudDS->size() << std::endl;
        dataSaverPtr->savePointCloudMap(*globalMapCloud);
//         dataSaverPtr->savePointCloudMap(keyframePosesOdom,
//         laserCloudRawKeyFrames);

        cout << "****************************************************" << endl;
        cout << "Saving map to pcd files completed: " << endl;

        return true;
    }

    void visualizeGlobalMapThread() {
        ros::Rate rate(0.2);
        while (ros::ok()) {
            rate.sleep();
            publishGlobalMap();
        }
    }

    void publishGlobalMap() {
        if (pubLaserCloudSurround.getNumSubscribers() == 0) return;

        if (cloudKeyPoses3D->points.empty() == true) return;

        pcl::KdTreeFLANN<PointType>::Ptr kdtreeGlobalMap(
                new pcl::KdTreeFLANN<PointType>());;
        pcl::PointCloud<PointType>::Ptr globalMapKeyPoses(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalMapKeyPosesDS(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalMapKeyFrames(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr globalMapKeyFramesDS(
                new pcl::PointCloud<PointType>());

        // kd-tree to find near key frames to visualize
        std::vector<int> pointSearchIndGlobalMap;
        std::vector<float> pointSearchSqDisGlobalMap;
        // search near key frames to visualize
        mtx.lock();
        kdtreeGlobalMap->setInputCloud(cloudKeyPoses3D);
        kdtreeGlobalMap->radiusSearch(
                cloudKeyPoses3D->back(), globalMapVisualizationSearchRadius,
                pointSearchIndGlobalMap, pointSearchSqDisGlobalMap, 0);
        mtx.unlock();

        for (int i = 0; i < (int) pointSearchIndGlobalMap.size(); ++i)
            globalMapKeyPoses->push_back(
                    cloudKeyPoses3D->points[pointSearchIndGlobalMap[i]]);
        // downsample near selected key frames
        pcl::VoxelGrid<PointType>
                downSizeFilterGlobalMapKeyPoses;  // for global map visualization
        downSizeFilterGlobalMapKeyPoses.setLeafSize(
                globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity,
                globalMapVisualizationPoseDensity);  // for global map visualization
        downSizeFilterGlobalMapKeyPoses.setInputCloud(globalMapKeyPoses);
        downSizeFilterGlobalMapKeyPoses.filter(*globalMapKeyPosesDS);
        for (auto &pt : globalMapKeyPosesDS->points) {
            kdtreeGlobalMap->nearestKSearch(pt, 1, pointSearchIndGlobalMap,
                                            pointSearchSqDisGlobalMap);
            pt.intensity =
                    cloudKeyPoses3D->points[pointSearchIndGlobalMap[0]].intensity;
        }

        // extract visualized and downsampled key frames
        for (int i = 0; i < (int) globalMapKeyPosesDS->size(); ++i) {
            if (pointDistance(globalMapKeyPosesDS->points[i],
                              cloudKeyPoses3D->back()) >
                globalMapVisualizationSearchRadius)
                continue;
            int thisKeyInd = (int) globalMapKeyPosesDS->points[i].intensity;
            *globalMapKeyFrames +=
                    *transformPointCloud(cornerCloudKeyFrames[thisKeyInd],
                                         &cloudKeyPoses6D->points[thisKeyInd]);
            *globalMapKeyFrames += *transformPointCloud(
                    surfCloudKeyFrames[thisKeyInd], &cloudKeyPoses6D->points[thisKeyInd]);
        }
        // downsample visualized points
        pcl::VoxelGrid<PointType>
                downSizeFilterGlobalMapKeyFrames;  // for global map visualization
        downSizeFilterGlobalMapKeyFrames.setLeafSize(
                globalMapVisualizationLeafSize, globalMapVisualizationLeafSize,
                globalMapVisualizationLeafSize);  // for global map visualization
        downSizeFilterGlobalMapKeyFrames.setInputCloud(globalMapKeyFrames);
        downSizeFilterGlobalMapKeyFrames.filter(*globalMapKeyFramesDS);
        publishCloud(pubLaserCloudSurround, globalMapKeyFramesDS,
                     timeLaserInfoStamp, odometryFrame);
    }

    void loopClosureThread() {
        if (loopClosureEnableFlag == false) return;

        ros::Rate rate(loopClosureFrequency);
        while (ros::ok()) {
            ros::spinOnce();

            performLoopClosure();
            visualizeLoopClosure();

            if (useGPS) visualGPSConstraint();

            rate.sleep();
        }
    }

    void loopInfoHandler(const std_msgs::Float64MultiArray::ConstPtr &loopMsg) {
        std::lock_guard<std::mutex> lock(mtxLoopInfo);
        if (loopMsg->data.size() != 2) return;

        loopInfoVec.push_back(*loopMsg);

        while (loopInfoVec.size() > 5) loopInfoVec.pop_front();
    }

    void performLoopClosure() {
        if (cloudKeyPoses3D->points.empty() == true) return;

        mtx.lock();
        *copy_cloudKeyPoses3D = *cloudKeyPoses3D;
        *copy_cloudKeyPoses2D = *cloudKeyPoses3D;
        *copy_cloudKeyPoses6D = *cloudKeyPoses6D;
        mtx.unlock();

        // find keys
        int loopKeyCur;
        int loopKeyPre;
        if (detectLoopClosureExternal(&loopKeyCur, &loopKeyPre) == false)
            if (detectLoopClosureDistance(&loopKeyCur, &loopKeyPre) == false) return;

        // extract cloud
        pcl::PointCloud<PointType>::Ptr cureKeyframeCloud(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr prevKeyframeCloud(
                new pcl::PointCloud<PointType>());
        {
            loopFindNearKeyframes(cureKeyframeCloud, loopKeyCur, 0);
            loopFindNearKeyframes(prevKeyframeCloud, loopKeyPre,
                                  historyKeyframeSearchNum);
            if (cureKeyframeCloud->size() < 300 || prevKeyframeCloud->size() < 1000)
                return;
            if (pubHistoryKeyFrames.getNumSubscribers() != 0)
                publishCloud(pubHistoryKeyFrames, prevKeyframeCloud, timeLaserInfoStamp,
                             odometryFrame);
        }

        // ICP Settings
        static pcl::IterativeClosestPoint<PointType, PointType> icp;
        icp.setMaxCorrespondenceDistance(historyKeyframeSearchRadius * 2);
        icp.setMaximumIterations(100);
        icp.setTransformationEpsilon(1e-6);
        icp.setEuclideanFitnessEpsilon(1e-6);
        icp.setRANSACIterations(0);

        // Align clouds
        icp.setInputSource(cureKeyframeCloud);
        icp.setInputTarget(prevKeyframeCloud);
        pcl::PointCloud<PointType>::Ptr unused_result(
                new pcl::PointCloud<PointType>());
        icp.align(*unused_result);

        if (icp.hasConverged() == false ||
            icp.getFitnessScore() > historyKeyframeFitnessScore)
            return;

        // publish corrected cloud
        if (pubIcpKeyFrames.getNumSubscribers() != 0) {
            pcl::PointCloud<PointType>::Ptr closed_cloud(
                    new pcl::PointCloud<PointType>());
            pcl::transformPointCloud(*cureKeyframeCloud, *closed_cloud,
                                     icp.getFinalTransformation());
            publishCloud(pubIcpKeyFrames, closed_cloud, timeLaserInfoStamp,
                         odometryFrame);
        }

        // Get pose transformation
        float x, y, z, roll, pitch, yaw;
        Eigen::Affine3f correctionLidarFrame;
        correctionLidarFrame = icp.getFinalTransformation();
        // transform from world origin to wrong pose
        Eigen::Affine3f tWrong =
                pclPointToAffine3f(copy_cloudKeyPoses6D->points[loopKeyCur]);
        // transform from world origin to corrected pose
        Eigen::Affine3f tCorrect =
                correctionLidarFrame *
                tWrong;  // pre-multiplying -> successive rotation about a fixed frame
        pcl::getTranslationAndEulerAngles(tCorrect, x, y, z, roll, pitch, yaw);
        gtsam::Pose3 poseFrom =
                Pose3(Rot3::RzRyRx(roll, pitch, yaw), Point3(x, y, z));
        gtsam::Pose3 poseTo =
                pclPointTogtsamPose3(copy_cloudKeyPoses6D->points[loopKeyPre]);
        gtsam::Vector Vector6(6);
        float noiseScore = icp.getFitnessScore();
        Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore,
                noiseScore;
        noiseModel::Diagonal::shared_ptr constraintNoise =
                noiseModel::Diagonal::Variances(Vector6);

        // Add pose constraint
        mtx.lock();
        loopIndexQueue.push_back(make_pair(loopKeyCur, loopKeyPre));
        loopPoseQueue.push_back(poseFrom.between(poseTo));
        loopNoiseQueue.push_back(constraintNoise);
        mtx.unlock();

        // add loop constriant
        loopIndexContainer[loopKeyCur] = loopKeyPre;
        lastLoopIndex = loopKeyCur;
    }

    bool detectLoopClosureDistance(int *latestID, int *closestID) {
        int loopKeyCur = copy_cloudKeyPoses3D->size() - 1;
        int loopKeyPre = -1;

        // check loop constraint added before
        auto it = loopIndexContainer.find(loopKeyCur);
        if (it != loopIndexContainer.end()) return false;

        // tricks
        // Two consecutive loop edges represent the closed loop of the same scene.
        // Adding all of them to the pose graph has little meaning and may reduce
        // the accuracy.
        if (abs(lastLoopIndex - loopKeyCur) < 5 && lastLoopIndex != -1)
            return false;

        // tricks
        // sometimes we need to find the corressponding loop pairs
        // but we do not need to care about the z values of these poses.
        // Pls note that this is not work for stair case
        for (int i = 0; i < copy_cloudKeyPoses2D->size(); ++i) {
            copy_cloudKeyPoses2D->at(i).z = 0;
        }

        // find the closest history key frame
        std::vector<int> pointSearchIndLoop;
        std::vector<float> pointSearchSqDisLoop;
        kdtreeHistoryKeyPoses->setInputCloud(copy_cloudKeyPoses2D);
        kdtreeHistoryKeyPoses->radiusSearch(
                copy_cloudKeyPoses2D->back(), historyKeyframeSearchRadius,
                pointSearchIndLoop, pointSearchSqDisLoop, 0);

        for (int i = 0; i < (int) pointSearchIndLoop.size(); ++i) {
            int id = pointSearchIndLoop[i];
            if (abs(copy_cloudKeyPoses6D->points[id].time - timeLaserInfoCur) >
                historyKeyframeSearchTimeDiff) {
                loopKeyPre = id;
                break;
            }
        }

        if (loopKeyPre == -1 || loopKeyCur == loopKeyPre) return false;

        // we also need to care about the accumulated distance between keyframe;
        // LOOPs that are too close together have no meaning and may reduce
        // accuracy. For example, the lidar starts to move after being stationary
        // for 30s in a certain place. At this time, the IMU should be trusted more
        // than the lidar.
        if (keyframeDistances.size() >= loopKeyCur) {
            double distance = 0.0;
            for (int j = loopKeyPre; j < loopKeyCur; ++j) {
                distance += keyframeDistances.at(j);
            }
            if (distance < 12) {
                std::cout << "CLOSE FRAME MUST FILTER OUT " << distance << std::endl;
                return false;
            }
        }

        *latestID = loopKeyCur;
        *closestID = loopKeyPre;

        return true;
    }

    bool detectLoopClosureExternal(int *latestID, int *closestID) {
        // this function is not used yet, please ignore it
        int loopKeyCur = -1;
        int loopKeyPre = -1;

        std::lock_guard<std::mutex> lock(mtxLoopInfo);
        if (loopInfoVec.empty()) return false;

        double loopTimeCur = loopInfoVec.front().data[0];
        double loopTimePre = loopInfoVec.front().data[1];
        loopInfoVec.pop_front();

        if (abs(loopTimeCur - loopTimePre) < historyKeyframeSearchTimeDiff)
            return false;

        int cloudSize = copy_cloudKeyPoses6D->size();
        if (cloudSize < 2) return false;

        // latest key
        loopKeyCur = cloudSize - 1;
        for (int i = cloudSize - 1; i >= 0; --i) {
            if (copy_cloudKeyPoses6D->points[i].time >= loopTimeCur)
                loopKeyCur = round(copy_cloudKeyPoses6D->points[i].intensity);
            else
                break;
        }

        // previous key
        loopKeyPre = 0;
        for (int i = 0; i < cloudSize; ++i) {
            if (copy_cloudKeyPoses6D->points[i].time <= loopTimePre)
                loopKeyPre = round(copy_cloudKeyPoses6D->points[i].intensity);
            else
                break;
        }

        if (loopKeyCur == loopKeyPre) return false;

        auto it = loopIndexContainer.find(loopKeyCur);
        if (it != loopIndexContainer.end()) return false;

        *latestID = loopKeyCur;
        *closestID = loopKeyPre;

        ROS_INFO("VISUAL LOOP INDEX: %d, %d", loopKeyCur, loopKeyPre);

        return true;
    }

    void loopFindNearKeyframes(pcl::PointCloud<PointType>::Ptr &nearKeyframes,
                               const int &key, const int &searchNum) {
        // extract near keyframes
        nearKeyframes->clear();
        int cloudSize = copy_cloudKeyPoses6D->size();
        for (int i = -searchNum; i <= searchNum; ++i) {
            int keyNear = key + i;
            if (keyNear < 0 || keyNear >= cloudSize) continue;
            *nearKeyframes +=
                    *transformPointCloud(cornerCloudKeyFrames[keyNear],
                                         &copy_cloudKeyPoses6D->points[keyNear]);
            *nearKeyframes += *transformPointCloud(
                    surfCloudKeyFrames[keyNear], &copy_cloudKeyPoses6D->points[keyNear]);
        }

        if (nearKeyframes->empty()) return;

        // downsample near keyframes
        pcl::PointCloud<PointType>::Ptr cloud_temp(
                new pcl::PointCloud<PointType>());
        downSizeFilterICP.setInputCloud(nearKeyframes);
        downSizeFilterICP.filter(*cloud_temp);
        *nearKeyframes = *cloud_temp;
    }

    void visualizeLoopClosure() {
        if (loopIndexContainer.empty()) return;

        visualization_msgs::MarkerArray markerArray;
        // loop nodes
        visualization_msgs::Marker markerNode;
        markerNode.header.frame_id = odometryFrame;
        markerNode.header.stamp = timeLaserInfoStamp;
        markerNode.action = visualization_msgs::Marker::ADD;
        markerNode.type = visualization_msgs::Marker::SPHERE_LIST;
        markerNode.ns = "loop_nodes";
        markerNode.id = 0;
        markerNode.pose.orientation.w = 1;
        markerNode.scale.x = 0.15;
        markerNode.scale.y = 0.15;
        markerNode.scale.z = 0.15;
        markerNode.color.r = 0;
        markerNode.color.g = 0.8;
        markerNode.color.b = 1;
        markerNode.color.a = 1;
        // loop edges
        visualization_msgs::Marker markerEdge;
        markerEdge.header.frame_id = odometryFrame;
        markerEdge.header.stamp = timeLaserInfoStamp;
        markerEdge.action = visualization_msgs::Marker::ADD;
        markerEdge.type = visualization_msgs::Marker::LINE_LIST;
        markerEdge.ns = "loop_edges";
        markerEdge.id = 1;
        markerEdge.pose.orientation.w = 1;
        markerEdge.scale.x = 0.1;
        markerEdge.color.r = 0.9;
        markerEdge.color.g = 0.9;
        markerEdge.color.b = 0;
        markerEdge.color.a = 1;

        for (auto it = loopIndexContainer.begin(); it != loopIndexContainer.end();
             ++it) {
            int key_cur = it->first;
            int key_pre = it->second;
            geometry_msgs::Point p;
            p.x = copy_cloudKeyPoses6D->points[key_cur].x;
            p.y = copy_cloudKeyPoses6D->points[key_cur].y;
            p.z = copy_cloudKeyPoses6D->points[key_cur].z;
            markerNode.points.push_back(p);
            markerEdge.points.push_back(p);
            p.x = copy_cloudKeyPoses6D->points[key_pre].x;
            p.y = copy_cloudKeyPoses6D->points[key_pre].y;
            p.z = copy_cloudKeyPoses6D->points[key_pre].z;
            markerNode.points.push_back(p);
            markerEdge.points.push_back(p);
        }

        markerArray.markers.push_back(markerNode);
        markerArray.markers.push_back(markerEdge);
        pubLoopConstraintEdge.publish(markerArray);
    }

    void visualGPSConstraint() {
        if (gpsIndexContainer.empty()) return;

        visualization_msgs::MarkerArray markerArray;
        // gps nodes
        visualization_msgs::Marker markerNode;
        markerNode.header.frame_id = odometryFrame;
        markerNode.header.stamp = timeLaserInfoStamp;
        markerNode.action = visualization_msgs::Marker::ADD;
        markerNode.type = visualization_msgs::Marker::SPHERE_LIST;
        markerNode.ns = "gps_nodes";
        markerNode.id = 0;
        markerNode.pose.orientation.w = 1;
        markerNode.scale.x = 0.3;
        markerNode.scale.y = 0.3;
        markerNode.scale.z = 0.3;
        markerNode.color.r = 0.8;
        markerNode.color.g = 0;
        markerNode.color.b = 1;
        markerNode.color.a = 1;

        // loop edges
        visualization_msgs::Marker markerEdge;
        markerEdge.header.frame_id = odometryFrame;
        markerEdge.header.stamp = timeLaserInfoStamp;
        markerEdge.action = visualization_msgs::Marker::ADD;
        markerEdge.type = visualization_msgs::Marker::LINE_LIST;
        markerEdge.ns = "gps_edges";
        markerEdge.id = 1;
        markerEdge.pose.orientation.w = 1;
        markerEdge.scale.x = 0.2;
        markerEdge.color.r = 0.9;
        markerEdge.color.g = 0;
        markerEdge.color.b = 0.1;
        markerEdge.color.a = 1;

        for (auto it = gpsIndexContainer.begin(); it != gpsIndexContainer.end();
             ++it) {
            int key_cur = it->first;
            int key_pre = it->second;

            geometry_msgs::Point p;
            p.x = copy_cloudKeyPoses6D->points[key_cur].x;
            p.y = copy_cloudKeyPoses6D->points[key_cur].y;
            p.z = copy_cloudKeyPoses6D->points[key_cur].z;
            markerNode.points.push_back(p);
            markerEdge.points.push_back(p);

            p.x = cloudKeyGPSPoses3D->points[key_pre].x;
            p.y = cloudKeyGPSPoses3D->points[key_pre].y;
            p.z = cloudKeyGPSPoses3D->points[key_pre].z;
            markerNode.points.push_back(p);
            markerEdge.points.push_back(p);
        }

        markerArray.markers.push_back(markerNode);
        markerArray.markers.push_back(markerEdge);
        pubGpsConstraintEdge.publish(markerArray);
    }

    void updateInitialGuess() {
        // save current transformation before any processing
        incrementalOdometryAffineFront = trans2Affine3f(transformTobeMapped);
        static Eigen::Affine3f lastImuTransformation;

        // initialization the first frame
        if (cloudKeyPoses3D->points.empty()) {
            systemInitialized = false;
            if (useGPS) {
                ROS_INFO("GPS use to init pose");
                /** when you align gnss and lidar timestamp, make sure (1.0/gpsFrequence) is small encougn
                 *  no need to care about the real gnss frquency. time alignment fail will cause
                 *  "[ERROR] [1689196991.604771416]: sysyem need to be initialized"
                 * */
                nav_msgs::Odometry alignedGPS;
                if (syncGPS(gpsQueue, alignedGPS, timeLaserInfoCur, 1.0 / gpsFrequence)) {
                    /** we store the origin wgs84 coordinate points in covariance[1]-[3] */
                    originLLA.setIdentity();
                    originLLA = Eigen::Vector3d(alignedGPS.pose.covariance[1],
                                                alignedGPS.pose.covariance[2],
                                                alignedGPS.pose.covariance[3]);
                    /** set your map origin points */
                    geo_converter.Reset(originLLA[0], originLLA[1], originLLA[2]);
                    // WGS84->ENU, must be (0,0,0)
                    Eigen::Vector3d enu;
                    geo_converter.Forward(originLLA[0], originLLA[1], originLLA[2], enu[0], enu[1], enu[2]);

                    if (debugGps) {
                        double roll, pitch, yaw;
                        tf::Matrix3x3(tf::Quaternion(alignedGPS.pose.pose.orientation.x,
                                                     alignedGPS.pose.pose.orientation.y,
                                                     alignedGPS.pose.pose.orientation.z,
                                                     alignedGPS.pose.pose.orientation.w))
                                .getRPY(roll, pitch, yaw);
                        std::cout << "initial gps yaw: " << yaw << std::endl;
                        std::cout << "GPS Position: " << enu.transpose() << std::endl;
                        std::cout << "GPS LLA: " << originLLA.transpose() << std::endl;
                    }

                    /** add the first factor, we need this origin GPS point for prior map based localization,
                     * but we need to optimize its value by pose graph if the origin gps RTK status is not fixed.*/
                    PointType gnssPoint;
                    gnssPoint.x = enu[0],
                    gnssPoint.y = enu[1],
                    gnssPoint.z = enu[2];
                    float noise_x = alignedGPS.pose.covariance[0];
                    float noise_y = alignedGPS.pose.covariance[7];
                    float noise_z = alignedGPS.pose.covariance[14];

                    /** if we get reliable origin point, we adjust the weight of this gps factor to fix the map origin */
                    //if (!updateOrigin) {
                    noise_x *= 1e-4;
                    noise_y *= 1e-4;
                    noise_z *= 1e-4;
                    // }
                    gtsam::Vector Vector3(3);
                    Vector3 << noise_x, noise_y, noise_z;
                    noiseModel::Diagonal::shared_ptr gps_noise =
                            noiseModel::Diagonal::Variances(Vector3);
                    gtsam::GPSFactor gps_factor(0, gtsam::Point3(gnssPoint.x, gnssPoint.y, gnssPoint.z),
                                                gps_noise);
                    keyframeGPSfactor.push_back(gps_factor);
                    cloudKeyGPSPoses3D->points.push_back(gnssPoint);

                    transformTobeMapped[0] = cloudInfo.imuRollInit;
                    transformTobeMapped[1] = cloudInfo.imuPitchInit;
                    transformTobeMapped[2] = cloudInfo.imuYawInit;
                    if (!useImuHeadingInitialization) transformTobeMapped[2] = 0;
                    lastImuTransformation = pcl::getTransformation(
                            0, 0, 0, cloudInfo.imuRollInit, cloudInfo.imuPitchInit,
                            cloudInfo.imuYawInit);
                    systemInitialized = true;
                    ROS_WARN("GPS init success");
                }
            } else {
                transformTobeMapped[0] = cloudInfo.imuRollInit;
                transformTobeMapped[1] = cloudInfo.imuPitchInit;
                transformTobeMapped[2] = cloudInfo.imuYawInit;

                if (!useImuHeadingInitialization) transformTobeMapped[2] = 0;

                lastImuTransformation = pcl::getTransformation(
                        0, 0, 0, cloudInfo.imuRollInit, cloudInfo.imuPitchInit,
                        cloudInfo.imuYawInit);

                systemInitialized = true;
                return;
            }
        }

        if (!systemInitialized) {
            ROS_ERROR("sysyem need to be initialized");
            return;
        }

        // if not the first frame
        // use imu pre-integration estimation for pose guess
        static bool lastImuPreTransAvailable = false;
        static Eigen::Affine3f lastImuPreTransformation;
        if (cloudInfo.odomAvailable == true) {
            Eigen::Affine3f transBack = pcl::getTransformation(
                    cloudInfo.initialGuessX, cloudInfo.initialGuessY,
                    cloudInfo.initialGuessZ, cloudInfo.initialGuessRoll,
                    cloudInfo.initialGuessPitch, cloudInfo.initialGuessYaw);
            if (lastImuPreTransAvailable == false) {
                lastImuPreTransformation = transBack;
                lastImuPreTransAvailable = true;
            } else {
                Eigen::Affine3f transIncre =
                        lastImuPreTransformation.inverse() * transBack;
                Eigen::Affine3f transTobe = trans2Affine3f(transformTobeMapped);
                Eigen::Affine3f transFinal = transTobe * transIncre;
                pcl::getTranslationAndEulerAngles(
                        transFinal, transformTobeMapped[3], transformTobeMapped[4],
                        transformTobeMapped[5], transformTobeMapped[0],
                        transformTobeMapped[1], transformTobeMapped[2]);

                lastImuPreTransformation = transBack;

                lastImuTransformation = pcl::getTransformation(
                        0, 0, 0, cloudInfo.imuRollInit, cloudInfo.imuPitchInit,
                        cloudInfo.imuYawInit);  // save imu before return;
                return;
            }
        }

        // use imu incremental estimation for pose guess (only rotation)
        if (cloudInfo.imuAvailable == true) {
            Eigen::Affine3f transBack =
                    pcl::getTransformation(0, 0, 0, cloudInfo.imuRollInit,
                                           cloudInfo.imuPitchInit, cloudInfo.imuYawInit);
            Eigen::Affine3f transIncre = lastImuTransformation.inverse() * transBack;

            Eigen::Affine3f transTobe = trans2Affine3f(transformTobeMapped);
            Eigen::Affine3f transFinal = transTobe * transIncre;
            pcl::getTranslationAndEulerAngles(
                    transFinal, transformTobeMapped[3], transformTobeMapped[4],
                    transformTobeMapped[5], transformTobeMapped[0],
                    transformTobeMapped[1], transformTobeMapped[2]);

            // update last imu transformation
            lastImuTransformation = pcl::getTransformation(
                    0, 0, 0, cloudInfo.imuRollInit, cloudInfo.imuPitchInit,
                    cloudInfo.imuYawInit);  // save imu before return;
            return;
        }
    }

    void extractForLoopClosure() {
        pcl::PointCloud<PointType>::Ptr cloudToExtract(
                new pcl::PointCloud<PointType>());
        int numPoses = cloudKeyPoses3D->size();
        for (int i = numPoses - 1; i >= 0; --i) {
            if (cloudToExtract->size() <= surroundingKeyframeSize)
                cloudToExtract->push_back(cloudKeyPoses3D->points[i]);
            else
                break;
        }

        extractCloud(cloudToExtract);
    }

    void extractNearby() {
        pcl::PointCloud<PointType>::Ptr surroundingKeyPoses(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr surroundingKeyPosesDS(
                new pcl::PointCloud<PointType>());
        std::vector<int> pointSearchInd;
        std::vector<float> pointSearchSqDis;

        // extract all the nearby key poses and downsample them
        kdtreeSurroundingKeyPoses->setInputCloud(
                cloudKeyPoses3D);  // create kd-tree
        kdtreeSurroundingKeyPoses->radiusSearch(
                cloudKeyPoses3D->back(), (double) surroundingKeyframeSearchRadius,
                pointSearchInd, pointSearchSqDis);
        for (int i = 0; i < (int) pointSearchInd.size(); ++i) {
            int id = pointSearchInd[i];
            surroundingKeyPoses->push_back(cloudKeyPoses3D->points[id]);
        }

        downSizeFilterSurroundingKeyPoses.setInputCloud(surroundingKeyPoses);
        downSizeFilterSurroundingKeyPoses.filter(*surroundingKeyPosesDS);
        for (auto &pt : surroundingKeyPosesDS->points) {
            kdtreeSurroundingKeyPoses->nearestKSearch(pt, 1, pointSearchInd,
                                                      pointSearchSqDis);
            pt.intensity = cloudKeyPoses3D->points[pointSearchInd[0]].intensity;
        }

        // also extract some latest key frames in case the robot rotates in one
        // position
        int numPoses = cloudKeyPoses3D->size();
        for (int i = numPoses - 1; i >= 0; --i) {
            if (timeLaserInfoCur - cloudKeyPoses6D->points[i].time < 10.0)
                surroundingKeyPosesDS->push_back(cloudKeyPoses3D->points[i]);
            else
                break;
        }
        extractCloud(surroundingKeyPosesDS);
    }

    void extractCloud(pcl::PointCloud<PointType>::Ptr cloudToExtract) {
        // fuse the map
        laserCloudCornerFromMap->clear();
        laserCloudSurfFromMap->clear();
        for (int i = 0; i < (int) cloudToExtract->size(); ++i) {
            if (pointDistance(cloudToExtract->points[i], cloudKeyPoses3D->back()) >
                surroundingKeyframeSearchRadius)
                continue;

            int thisKeyInd = (int) cloudToExtract->points[i].intensity;
            if (laserCloudMapContainer.find(thisKeyInd) !=
                laserCloudMapContainer.end()) {
                // transformed cloud available
                *laserCloudCornerFromMap += laserCloudMapContainer[thisKeyInd].first;
                *laserCloudSurfFromMap += laserCloudMapContainer[thisKeyInd].second;
            } else {
                // transformed cloud not available
                pcl::PointCloud<PointType> laserCloudCornerTemp =
                        *transformPointCloud(cornerCloudKeyFrames[thisKeyInd],
                                             &cloudKeyPoses6D->points[thisKeyInd]);
                pcl::PointCloud<PointType> laserCloudSurfTemp =
                        *transformPointCloud(surfCloudKeyFrames[thisKeyInd],
                                             &cloudKeyPoses6D->points[thisKeyInd]);
                *laserCloudCornerFromMap += laserCloudCornerTemp;
                *laserCloudSurfFromMap += laserCloudSurfTemp;
                laserCloudMapContainer[thisKeyInd] =
                        make_pair(laserCloudCornerTemp, laserCloudSurfTemp);
            }
        }

        // Downsample the surrounding corner key frames (or map)
        downSizeFilterCorner.setInputCloud(laserCloudCornerFromMap);
        downSizeFilterCorner.filter(*laserCloudCornerFromMapDS);
        laserCloudCornerFromMapDSNum = laserCloudCornerFromMapDS->size();
        // Downsample the surrounding surf key frames (or map)
        downSizeFilterSurf.setInputCloud(laserCloudSurfFromMap);
        downSizeFilterSurf.filter(*laserCloudSurfFromMapDS);
        laserCloudSurfFromMapDSNum = laserCloudSurfFromMapDS->size();

        // clear map cache if too large
        if (laserCloudMapContainer.size() > 1000) laserCloudMapContainer.clear();
    }

    void extractSurroundingKeyFrames() {
        if (cloudKeyPoses3D->points.empty() == true) return;

        // if (loopClosureEnableFlag == true)
        // {
        //     extractForLoopClosure();
        // } else {
        //     extractNearby();
        // }

        extractNearby();
    }

    void downsampleCurrentScan() {
        laserCloudRawDS->clear();
        downSizeFilterRaw.setInputCloud(laserCloudRaw);
        downSizeFilterRaw.filter(*laserCloudRawDS);

        // Downsample cloud from current scan
        laserCloudCornerLastDS->clear();
        downSizeFilterCorner.setInputCloud(laserCloudCornerLast);
        downSizeFilterCorner.filter(*laserCloudCornerLastDS);
        laserCloudCornerLastDSNum = laserCloudCornerLastDS->size();

        laserCloudSurfLastDS->clear();
        downSizeFilterSurf.setInputCloud(laserCloudSurfLast);
        downSizeFilterSurf.filter(*laserCloudSurfLastDS);
        laserCloudSurfLastDSNum = laserCloudSurfLastDS->size();
    }

    void updatePointAssociateToMap() {
        transPointAssociateToMap = trans2Affine3f(transformTobeMapped);
    }

    void surfOptimization() {
        updatePointAssociateToMap();

#pragma omp parallel for num_threads(numberOfCores)
        for (int i = 0; i < laserCloudSurfLastDSNum; i++) {
            PointType pointOri, pointSel, coeff;
            std::vector<int> pointSearchInd;
            std::vector<float> pointSearchSqDis;

            pointOri = laserCloudSurfLastDS->points[i];
            pointAssociateToMap(&pointOri, &pointSel);
            kdtreeSurfFromMap->nearestKSearch(pointSel, 5, pointSearchInd,
                                              pointSearchSqDis);

            Eigen::Matrix<float, 5, 3> matA0;
            Eigen::Matrix<float, 5, 1> matB0;
            Eigen::Vector3f matX0;

            matA0.setZero();
            matB0.fill(-1);
            matX0.setZero();

            if (pointSearchSqDis[4] < 1.0) {
                for (int j = 0; j < 5; j++) {
                    matA0(j, 0) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].x;
                    matA0(j, 1) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].y;
                    matA0(j, 2) = laserCloudSurfFromMapDS->points[pointSearchInd[j]].z;
                }

                matX0 = matA0.colPivHouseholderQr().solve(matB0);

                float pa = matX0(0, 0);
                float pb = matX0(1, 0);
                float pc = matX0(2, 0);
                float pd = 1;

                float ps = sqrt(pa * pa + pb * pb + pc * pc);
                pa /= ps;
                pb /= ps;
                pc /= ps;
                pd /= ps;

                // Store plane coefficients for normal density weighting
                surfPlaneCoeffs[i] = Eigen::Vector4f(pa, pb, pc, pd);

                bool planeValid = true;
                for (int j = 0; j < 5; j++) {
                    if (fabs(pa * laserCloudSurfFromMapDS->points[pointSearchInd[j]].x +
                             pb * laserCloudSurfFromMapDS->points[pointSearchInd[j]].y +
                             pc * laserCloudSurfFromMapDS->points[pointSearchInd[j]].z +
                             pd) > 0.2) {
                        planeValid = false;
                        break;
                    }
                }

                if (planeValid) {
                    float pd2 = pa * pointSel.x + pb * pointSel.y + pc * pointSel.z + pd;

                    float s = 1 - 0.9 * fabs(pd2) /
                                  sqrt(sqrt(pointOri.x * pointOri.x +
                                            pointOri.y * pointOri.y +
                                            pointOri.z * pointOri.z));

                    coeff.x = s * pa;
                    coeff.y = s * pb;
                    coeff.z = s * pc;
                    coeff.intensity = s * pd2;

                    if (s > 0.1) {
                        laserCloudOriSurfVec[i] = pointOri;
                        coeffSelSurfVec[i] = coeff;
                        laserCloudOriSurfFlag[i] = true;
                    }
                }
            }
        }
    }

    // Serial version
    void computeNormalDensityWeightsSerial() {
        const int g_hist_num_bins = 360;
        const double g_pitch_exclude_min = static_cast<double>(pitchExcludeMin);
        const double pitch_exclude_upper = 180.0 - g_pitch_exclude_min;
        const double g_adaptive_sigma = static_cast<double>(adaptiveSigma);
        const int g_soft_vote_scale = softVoteScale;

        // Stores each point's bin position in the original histogram
        std::vector<float> _bin_floats(laserCloudSurfLastDSNum, -1.0f);

        // =====================================================
        // Stage 1: Build the histogram
        // =====================================================
        std::vector<int> angle_histogram(g_hist_num_bins, 0);

        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (!laserCloudOriSurfFlag[i]) {
                _bin_floats[i] = -1.0f;
                continue;
            }

            const double nx = surfPlaneCoeffs[i][0];
            const double ny = surfPlaneCoeffs[i][1];
            const double nz = surfPlaneCoeffs[i][2]; // Extract normal Z for pitch filtering

            // Check whether the point belongs to a high-elevation direction (Pitch Filter)
            double pitch_deg = std::asin(std::abs(nz)) * 180.0 / M_PI;

            surfIsHighPitch[i] =
                    (pitch_deg > g_pitch_exclude_min && pitch_deg < pitch_exclude_upper);
            if (surfIsHighPitch[i]) {
                _bin_floats[i] = -1.0f;
                continue;
            }

            // Bin the positive normal direction
            double angle_rad_pos = std::atan2(ny, nx);
            if (angle_rad_pos < 0.0) angle_rad_pos += 2.0 * M_PI;

            const double bin_float_pos = angle_rad_pos * static_cast<double>(g_hist_num_bins) / (2.0 * M_PI);
            _bin_floats[i] = static_cast<float>(bin_float_pos); // Store the positive-direction bin position

            int idx_l_pos = static_cast<int>(bin_float_pos);
            int idx_r_pos = idx_l_pos + 1;
            const double weight_r_pos = bin_float_pos - static_cast<double>(idx_l_pos);
            const double weight_l_pos = 1.0 - weight_r_pos;

            idx_l_pos %= g_hist_num_bins;
            idx_r_pos %= g_hist_num_bins;

            angle_histogram[idx_l_pos] += static_cast<int>(weight_l_pos * g_soft_vote_scale);
            angle_histogram[idx_r_pos] += static_cast<int>(weight_r_pos * g_soft_vote_scale);

            // Bin the negative normal direction
            double angle_rad_neg = angle_rad_pos + M_PI; // Negative direction is 180 degrees apart
            if (angle_rad_neg >= 2.0 * M_PI) angle_rad_neg -= 2.0 * M_PI;

            const double bin_float_neg = angle_rad_neg * static_cast<double>(g_hist_num_bins) / (2.0 * M_PI);

            int idx_l_neg = static_cast<int>(bin_float_neg);
            int idx_r_neg = idx_l_neg + 1;
            const double weight_r_neg = bin_float_neg - static_cast<double>(idx_l_neg);
            const double weight_l_neg = 1.0 - weight_r_neg;

            idx_l_neg %= g_hist_num_bins;
            idx_r_neg %= g_hist_num_bins;

            angle_histogram[idx_l_neg] += static_cast<int>(weight_l_neg * g_soft_vote_scale);
            angle_histogram[idx_r_neg] += static_cast<int>(weight_r_neg * g_soft_vote_scale);
        }

        // =====================================================
        // Stage 2: Adaptive histogram segmentation (added relative to IDW-LIO-F)
        // =====================================================

        constexpr int top_k_candidates = 3;
        std::vector<std::pair<int, int>> bin_count_pairs; // (count, bin_idx)
        bin_count_pairs.reserve(g_hist_num_bins);
        for (int i = 0; i < g_hist_num_bins; ++i) {
            bin_count_pairs.emplace_back(angle_histogram[i], i);
        }


        std::partial_sort(bin_count_pairs.begin(),
                          bin_count_pairs.begin() + std::min(top_k_candidates, static_cast<int>(bin_count_pairs.size())),
                          bin_count_pairs.end(),
                          [](const auto& a, const auto& b) { return a.first > b.first; });


        const int two_sigma_range = static_cast<int>(2.0 * g_adaptive_sigma);
        int max_bin_idx = 0;
        int max_sum_in_2sigma = 0;

        for (int k = 0; k < std::min(top_k_candidates, static_cast<int>(bin_count_pairs.size())); ++k) {
            int candidate_idx = bin_count_pairs[k].second;
            int sum_in_2sigma = 0;


            for (int offset = -two_sigma_range; offset <= two_sigma_range; ++offset) {
                int bin_idx = candidate_idx + offset;

                while (bin_idx < 0) bin_idx += g_hist_num_bins;
                while (bin_idx >= g_hist_num_bins) bin_idx -= g_hist_num_bins;
                sum_in_2sigma += angle_histogram[bin_idx];
            }


            if (sum_in_2sigma > max_sum_in_2sigma) {
                max_sum_in_2sigma = sum_in_2sigma;
                max_bin_idx = candidate_idx;
            }
        }

        const double two_sigma_deg = 2.0 * g_adaptive_sigma;
        const double two_sigma_bins = two_sigma_deg;


      const int adaptive_num_bins = static_cast<int>(std::round(360.0 / two_sigma_bins));
      const double bin_width_deg = two_sigma_bins;

      std::vector<int> adaptive_histogram(adaptive_num_bins, 0);
      std::vector<float> adaptive_bin_floats(laserCloudSurfLastDSNum, -1.0f);


      for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
        if (!laserCloudOriSurfFlag[i] || surfIsHighPitch[i]) {
          adaptive_bin_floats[i] = -1.0f;
          continue;
        }


        double orig_bin_float = static_cast<double>(_bin_floats[i]);
        if (orig_bin_float < 0) {
          adaptive_bin_floats[i] = -1.0f;
          continue;
        }


        double angle_deg = orig_bin_float;


        auto compute_adaptive_bin = [&](double angle_deg) {
          double offset_deg = angle_deg - static_cast<double>(max_bin_idx);

          offset_deg = std::fmod(offset_deg + 360.0, 360.0);
          double bin_float = offset_deg / bin_width_deg;
          if (bin_float >= adaptive_num_bins) bin_float -= adaptive_num_bins;

          return bin_float;
        };

        double new_bin_float_pos = compute_adaptive_bin(angle_deg);


        double angle_deg_neg = angle_deg + 180.0;
        if (angle_deg_neg >= 360.0) angle_deg_neg -= 360.0;
        double new_bin_float_neg = compute_adaptive_bin(angle_deg_neg);

        if (new_bin_float_pos >= 0 && new_bin_float_pos < adaptive_num_bins) {
          adaptive_bin_floats[i] = static_cast<float>(new_bin_float_pos);


          int idx_l = static_cast<int>(new_bin_float_pos);
          int idx_r = idx_l + 1;
          if (idx_r >= adaptive_num_bins) idx_r = 0;

          const double weight_r = new_bin_float_pos - static_cast<double>(idx_l);
          const double weight_l = 1.0 - weight_r;

          adaptive_histogram[idx_l] += static_cast<int>(weight_l * g_soft_vote_scale);
          adaptive_histogram[idx_r] += static_cast<int>(weight_r * g_soft_vote_scale);
        }

        if (new_bin_float_neg >= 0 && new_bin_float_neg < adaptive_num_bins) {
          int idx_l_neg = static_cast<int>(new_bin_float_neg);
          int idx_r_neg = idx_l_neg + 1;
          if (idx_r_neg >= adaptive_num_bins) idx_r_neg = 0;

          const double weight_r_neg = new_bin_float_neg - static_cast<double>(idx_l_neg);
          const double weight_l_neg = 1.0 - weight_r_neg;

          adaptive_histogram[idx_l_neg] += static_cast<int>(weight_l_neg * g_soft_vote_scale);
          adaptive_histogram[idx_r_neg] += static_cast<int>(weight_r_neg * g_soft_vote_scale);
        }
      }

        // =====================================================
        // Stage 3: Compute the valid point count and weight LUT
        // =====================================================
        int valid_points_count = 0;
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i]) valid_points_count++;
        }

        // Build the bin weight LUT
        std::vector<float> bin_weight_lut(adaptive_num_bins, 0.0f);

        for (int i = 0; i < adaptive_num_bins; ++i) {
            int raw_count = adaptive_histogram[i];

            const float bin_density = static_cast<float>(raw_count) / static_cast<float>(g_soft_vote_scale);


            if (bin_density > 1e-6f) {
                bin_weight_lut[i] = 1.0f / bin_density;
            } else {
                bin_weight_lut[i] = 0.0f;
            }
        }

        // =====================================================
        // Stage 4: Second pass: compute weights for normal points (using adaptive_bin_floats)
        // =====================================================
        double sum_normal_weights = 0.0;
        int count_normal_points = 0;

        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (!laserCloudOriSurfFlag[i]) {
                surfPointWeights[i] = 0.0;
                continue;
            }

            // Skip high-elevation points; they are handled later
            if (surfIsHighPitch[i]) {
                continue;
            }

            // Use adaptive_bin_floats
            const double bin_float = static_cast<double>(adaptive_bin_floats[i]);
            if (bin_float < 0) {
                continue;
            }

            const int idx_l_base = static_cast<int>(bin_float);
            const int idx_l = idx_l_base % adaptive_num_bins;
            const int idx_r = (idx_l + 1) % adaptive_num_bins;

            const float w_ratio = static_cast<float>(bin_float - static_cast<double>(idx_l_base));
            float w = bin_weight_lut[idx_l] * (1.0f - w_ratio) + bin_weight_lut[idx_r] * w_ratio;

            // Validate the weight
            if (std::isnan(w) || std::isinf(w) || w < 0) {
                w = 0.0f;
            }

            surfPointWeights[i] = w;

            sum_normal_weights += w;
            count_normal_points++;
        }

        // =====================================================
        // Stage 5: Collect normal-point weights for median computation
        // =====================================================
        std::vector<float> normal_weights;
        normal_weights.reserve(count_normal_points);

        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (!laserCloudOriSurfFlag[i]) continue;
            if (surfIsHighPitch[i]) continue;

            if (adaptive_bin_floats[i] < 0) continue;
            normal_weights.push_back(surfPointWeights[i]);
        }

        // Compute the median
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

        // Use the median as the fallback weight
        const float fallback_weight = median_weight;

        // =====================================================
        // Stage 6: Third pass: assign fallback_weight to high-elevation and
        // adaptive_bin_floats<0 points, then prepare for global normalization
        // =====================================================
        double sum_weights = 0.0;
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (!laserCloudOriSurfFlag[i]) continue;

            // Check both is_high_pitch and adaptive_bin_floats < 0
            if (surfIsHighPitch[i] || adaptive_bin_floats[i] < 0) {
                surfPointWeights[i] = fallback_weight;
            }
            sum_weights += surfPointWeights[i]; // Accumulate all weights
        }

        // =====================================================
        // Stage 7: Global weight normalization
        // =====================================================
        double global_scale_factor = 1.0;
        if (sum_weights > 0) {
            global_scale_factor = static_cast<double>(valid_points_count) / sum_weights;
        }
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i]) {
                surfPointWeights[i] *= global_scale_factor;
            }
        }
    }
    // Parallel version
    void computeNormalDensityWeightsParallel() {
        const int g_hist_num_bins = 360;
        const double g_pitch_exclude_min = static_cast<double>(pitchExcludeMin);
        const double pitch_exclude_upper = 180.0 - g_pitch_exclude_min;
        const double g_adaptive_sigma = static_cast<double>(adaptiveSigma);
        const int g_soft_vote_scale = softVoteScale;
        const int g_num_threads = numberOfCores > 0 ? numberOfCores : 1;


        std::vector<float> _bin_floats(laserCloudSurfLastDSNum, -1.0f);

        std::vector<int> angle_histogram(g_hist_num_bins, 0);

#pragma omp parallel num_threads(g_num_threads)
        {
            std::vector<int> local_histogram(g_hist_num_bins, 0);

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i]) {
                    _bin_floats[i] = -1.0f;
                    continue;
                }

                const double nx = surfPlaneCoeffs[i][0];
                const double ny = surfPlaneCoeffs[i][1];
                const double nz = surfPlaneCoeffs[i][2];


                double pitch_deg = std::asin(std::abs(nz)) * 180.0 / M_PI;

                surfIsHighPitch[i] =
                        (pitch_deg > g_pitch_exclude_min && pitch_deg < pitch_exclude_upper);
                if (surfIsHighPitch[i]) {
                    _bin_floats[i] = -1.0f;
                    continue;
                }


                double angle_rad_pos = std::atan2(ny, nx);
                if (angle_rad_pos < 0.0) angle_rad_pos += 2.0 * M_PI;

                const double bin_float_pos = angle_rad_pos * static_cast<double>(g_hist_num_bins) / (2.0 * M_PI);
                _bin_floats[i] = static_cast<float>(bin_float_pos);

                int idx_l_pos = static_cast<int>(bin_float_pos);
                int idx_r_pos = idx_l_pos + 1;
                const double weight_r_pos = bin_float_pos - static_cast<double>(idx_l_pos);
                const double weight_l_pos = 1.0 - weight_r_pos;

                idx_l_pos %= g_hist_num_bins;
                idx_r_pos %= g_hist_num_bins;

                local_histogram[idx_l_pos] += static_cast<int>(weight_l_pos * g_soft_vote_scale);
                local_histogram[idx_r_pos] += static_cast<int>(weight_r_pos * g_soft_vote_scale);


                double angle_rad_neg = angle_rad_pos + M_PI;
                if (angle_rad_neg >= 2.0 * M_PI) angle_rad_neg -= 2.0 * M_PI;

                const double bin_float_neg = angle_rad_neg * static_cast<double>(g_hist_num_bins) / (2.0 * M_PI);

                int idx_l_neg = static_cast<int>(bin_float_neg);
                int idx_r_neg = idx_l_neg + 1;
                const double weight_r_neg = bin_float_neg - static_cast<double>(idx_l_neg);
                const double weight_l_neg = 1.0 - weight_r_neg;

                idx_l_neg %= g_hist_num_bins;
                idx_r_neg %= g_hist_num_bins;

                local_histogram[idx_l_neg] += static_cast<int>(weight_l_neg * g_soft_vote_scale);
                local_histogram[idx_r_neg] += static_cast<int>(weight_r_neg * g_soft_vote_scale);
            }

#pragma omp critical
            for (int j = 0; j < g_hist_num_bins; ++j) {
                angle_histogram[j] += local_histogram[j];
            }
        }

        constexpr int top_k_candidates = 3;
        std::vector<std::pair<int, int>> bin_count_pairs; // (count, bin_idx)
        bin_count_pairs.reserve(g_hist_num_bins);
        for (int i = 0; i < g_hist_num_bins; ++i) {
            bin_count_pairs.emplace_back(angle_histogram[i], i);
        }

        std::partial_sort(bin_count_pairs.begin(),
                          bin_count_pairs.begin() + std::min(top_k_candidates, static_cast<int>(bin_count_pairs.size())),
                          bin_count_pairs.end(),
                          [](const auto& a, const auto& b) { return a.first > b.first; });

        const int two_sigma_range = static_cast<int>(2.0 * g_adaptive_sigma);

        int max_bin_idx = 0;
        int max_sum_in_2sigma = 0;

        for (int k = 0; k < std::min(top_k_candidates, static_cast<int>(bin_count_pairs.size())); ++k) {
            int candidate_idx = bin_count_pairs[k].second;
            int sum_in_2sigma = 0;

            for (int offset = -two_sigma_range; offset <= two_sigma_range; ++offset) {
                int bin_idx = candidate_idx + offset;
                while (bin_idx < 0) bin_idx += g_hist_num_bins;
                while (bin_idx >= g_hist_num_bins) bin_idx -= g_hist_num_bins;
                sum_in_2sigma += angle_histogram[bin_idx];
            }

            if (sum_in_2sigma > max_sum_in_2sigma) {
                max_sum_in_2sigma = sum_in_2sigma;
                max_bin_idx = candidate_idx;
            }
        }

        const double two_sigma_deg = 2.0 * g_adaptive_sigma;
        const double two_sigma_bins = two_sigma_deg;

        const int adaptive_num_bins = static_cast<int>(std::round(360.0 / two_sigma_bins));
        const double bin_width_deg = two_sigma_bins;

        std::vector<int> adaptive_histogram(adaptive_num_bins, 0);
        std::vector<float> adaptive_bin_floats(laserCloudSurfLastDSNum, -1.0f);

        auto compute_adaptive_bin = [&](double angle_deg) {
            double offset_deg = angle_deg - static_cast<double>(max_bin_idx);
            offset_deg = std::fmod(offset_deg + 360.0, 360.0);
            double bin_float = offset_deg / bin_width_deg;
            if (bin_float >= adaptive_num_bins) bin_float -= adaptive_num_bins;
            return bin_float;
        };

#pragma omp parallel num_threads(g_num_threads)
        {
            std::vector<int> local_histogram(adaptive_num_bins, 0);

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i] || surfIsHighPitch[i]) {
                    adaptive_bin_floats[i] = -1.0f;
                    continue;
                }

                double orig_bin_float = static_cast<double>(_bin_floats[i]);
                if (orig_bin_float < 0) {
                    adaptive_bin_floats[i] = -1.0f;
                    continue;
                }

                double angle_deg = orig_bin_float;

                double new_bin_float_pos = compute_adaptive_bin(angle_deg);

                double angle_deg_neg = angle_deg + 180.0;
                if (angle_deg_neg >= 360.0) angle_deg_neg -= 360.0;
                double new_bin_float_neg = compute_adaptive_bin(angle_deg_neg);

                if (new_bin_float_pos >= 0 && new_bin_float_pos < adaptive_num_bins) {
                    adaptive_bin_floats[i] = static_cast<float>(new_bin_float_pos);

                    int idx_l = static_cast<int>(new_bin_float_pos);
                    int idx_r = idx_l + 1;
                    if (idx_r >= adaptive_num_bins) idx_r = 0;

                    const double weight_r = new_bin_float_pos - static_cast<double>(idx_l);
                    const double weight_l = 1.0 - weight_r;

                    local_histogram[idx_l] += static_cast<int>(weight_l * g_soft_vote_scale);
                    local_histogram[idx_r] += static_cast<int>(weight_r * g_soft_vote_scale);
                }

                if (new_bin_float_neg >= 0 && new_bin_float_neg < adaptive_num_bins) {
                    int idx_l_neg = static_cast<int>(new_bin_float_neg);
                    int idx_r_neg = idx_l_neg + 1;
                    if (idx_r_neg >= adaptive_num_bins) idx_r_neg = 0;

                    const double weight_r_neg = new_bin_float_neg - static_cast<double>(idx_l_neg);
                    const double weight_l_neg = 1.0 - weight_r_neg;

                    local_histogram[idx_l_neg] += static_cast<int>(weight_l_neg * g_soft_vote_scale);
                    local_histogram[idx_r_neg] += static_cast<int>(weight_r_neg * g_soft_vote_scale);
                }
            }

#pragma omp critical
            for (int j = 0; j < adaptive_num_bins; ++j) {
                adaptive_histogram[j] += local_histogram[j];
            }
        }

        int valid_points_count = 0;
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i]) valid_points_count++;
        }

        std::vector<float> bin_weight_lut(adaptive_num_bins, 0.0f);

        for (int i = 0; i < adaptive_num_bins; ++i) {
            int raw_count = adaptive_histogram[i];

            const float bin_density = static_cast<float>(raw_count) / static_cast<float>(g_soft_vote_scale);

            if (bin_density > 1e-6f) {
                bin_weight_lut[i] = 1.0f / bin_density;
            } else {
                bin_weight_lut[i] = 0.0f;
            }
        }

        std::vector<double> sum_normal_weights_threads(g_num_threads, 0.0);
        std::vector<int> count_normal_points_threads(g_num_threads, 0);

#pragma omp parallel num_threads(g_num_threads)
        {
            const int tid = omp_get_thread_num();

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i]) {
                    surfPointWeights[i] = 0.0;
                    continue;
                }

                if (surfIsHighPitch[i]) {
                    continue;
                }

                const double bin_float = static_cast<double>(adaptive_bin_floats[i]);
                if (bin_float < 0) {
                    continue;
                }

                const int idx_l_base = static_cast<int>(bin_float);
                const int idx_l = idx_l_base % adaptive_num_bins;
                const int idx_r = (idx_l + 1) % adaptive_num_bins;

                const float w_ratio = static_cast<float>(bin_float - static_cast<double>(idx_l_base));
                float w = bin_weight_lut[idx_l] * (1.0f - w_ratio) + bin_weight_lut[idx_r] * w_ratio;

                if (std::isnan(w) || std::isinf(w) || w < 0) {
                    w = 0.0f;
                }

                surfPointWeights[i] = w;

                sum_normal_weights_threads[tid] += w;
                count_normal_points_threads[tid]++;
            }
        }

        double sum_normal_weights = 0.0;
        int count_normal_points = 0;
        for (int t = 0; t < g_num_threads; ++t) {
            sum_normal_weights += sum_normal_weights_threads[t];
            count_normal_points += count_normal_points_threads[t];
        }

        std::vector<int> collect_counts(g_num_threads, 0);
#pragma omp parallel num_threads(g_num_threads)
        {
            const int tid = omp_get_thread_num();
            int cnt = 0;

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i]) continue;
                if (surfIsHighPitch[i]) continue;
                if (adaptive_bin_floats[i] < 0) continue;
                ++cnt;
            }
            collect_counts[tid] = cnt;
        }

        std::vector<int> collect_offsets(g_num_threads, 0);
        for (int t = 1; t < g_num_threads; ++t) {
            collect_offsets[t] = collect_offsets[t - 1] + collect_counts[t - 1];
        }

        std::vector<float> normal_weights(collect_offsets.back() + collect_counts.back());
#pragma omp parallel num_threads(g_num_threads)
        {
            const int tid = omp_get_thread_num();
            int pos = collect_offsets[tid];

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i]) continue;
                if (surfIsHighPitch[i]) continue;
                if (adaptive_bin_floats[i] < 0) continue;
                normal_weights[pos++] = surfPointWeights[i];
            }
        }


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


        const float fallback_weight = median_weight;


        std::vector<double> sum_weights_threads(g_num_threads, 0.0);
#pragma omp parallel num_threads(g_num_threads)
        {
            const int tid = omp_get_thread_num();

#pragma omp for
            for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
                if (!laserCloudOriSurfFlag[i]) continue;

                if (surfIsHighPitch[i] || adaptive_bin_floats[i] < 0) {
                    surfPointWeights[i] = fallback_weight;
                }
                sum_weights_threads[tid] += surfPointWeights[i];
            }
        }

        double sum_weights = 0.0;
        for (int t = 0; t < g_num_threads; ++t) {
            sum_weights += sum_weights_threads[t];
        }


        double global_scale_factor = 1.0;
        if (sum_weights > 0) {
            global_scale_factor = static_cast<double>(valid_points_count) / sum_weights;
        }
#pragma omp parallel for num_threads(g_num_threads)
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i]) {
                surfPointWeights[i] *= global_scale_factor;
            }
        }
    }

    // Apply weights to surf optimization coefficients
    void applyNormalDensityWeights() {
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i]) {
                float w = sqrt(surfPointWeights[i]);
                coeffSelSurfVec[i].x *= w;
                coeffSelSurfVec[i].y *= w;
                coeffSelSurfVec[i].z *= w;
                coeffSelSurfVec[i].intensity *= w;
            }
        }
    }

    void combineOptimizationCoeffs() {
        // combine corner coeffs
        for (int i = 0; i < laserCloudCornerLastDSNum; ++i) {
            if (laserCloudOriCornerFlag[i] == true) {
                laserCloudOri->push_back(laserCloudOriCornerVec[i]);
                coeffSel->push_back(coeffSelCornerVec[i]);
            }
        }
        // combine surf coeffs
        for (int i = 0; i < laserCloudSurfLastDSNum; ++i) {
            if (laserCloudOriSurfFlag[i] == true) {
                laserCloudOri->push_back(laserCloudOriSurfVec[i]);
                coeffSel->push_back(coeffSelSurfVec[i]);
            }
        }
        // reset flag for next iteration
        std::fill(laserCloudOriCornerFlag.begin(), laserCloudOriCornerFlag.end(),
                  false);
        std::fill(laserCloudOriSurfFlag.begin(), laserCloudOriSurfFlag.end(),
                  false);
    }

    bool LMOptimization(int iterCount) {
        // This optimization is from the original loam_velodyne by Ji Zhang, need to
        // cope with coordinate transformation lidar <- camera      ---     camera
        // <- lidar x = z                ---     x = y y = x                --- y =
        // z z = y                ---     z = x roll = yaw           ---     roll =
        // pitch pitch = roll         ---     pitch = yaw yaw = pitch          ---
        // yaw = roll

        // lidar -> camera
        float srx = sin(transformTobeMapped[1]);
        float crx = cos(transformTobeMapped[1]);
        float sry = sin(transformTobeMapped[2]);
        float cry = cos(transformTobeMapped[2]);
        float srz = sin(transformTobeMapped[0]);
        float crz = cos(transformTobeMapped[0]);

        int laserCloudSelNum = laserCloudOri->size();
        if (laserCloudSelNum < 50) {
            return false;
        }

        cv::Mat matA(laserCloudSelNum, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matAt(6, laserCloudSelNum, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtA(6, 6, CV_32F, cv::Scalar::all(0));
        cv::Mat matB(laserCloudSelNum, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matAtB(6, 1, CV_32F, cv::Scalar::all(0));
        cv::Mat matX(6, 1, CV_32F, cv::Scalar::all(0));

        PointType pointOri, coeff;

        for (int i = 0; i < laserCloudSelNum; i++) {
            // lidar -> camera
            pointOri.x = laserCloudOri->points[i].y;
            pointOri.y = laserCloudOri->points[i].z;
            pointOri.z = laserCloudOri->points[i].x;
            // lidar -> camera
            coeff.x = coeffSel->points[i].y;
            coeff.y = coeffSel->points[i].z;
            coeff.z = coeffSel->points[i].x;
            coeff.intensity = coeffSel->points[i].intensity;
            // in camera
            float arx = (crx * sry * srz * pointOri.x + crx * crz * sry * pointOri.y -
                         srx * sry * pointOri.z) *
                        coeff.x +
                        (-srx * srz * pointOri.x - crz * srx * pointOri.y -
                         crx * pointOri.z) *
                        coeff.y +
                        (crx * cry * srz * pointOri.x + crx * cry * crz * pointOri.y -
                         cry * srx * pointOri.z) *
                        coeff.z;

            float ary = ((cry * srx * srz - crz * sry) * pointOri.x +
                         (sry * srz + cry * crz * srx) * pointOri.y +
                         crx * cry * pointOri.z) *
                        coeff.x +
                        ((-cry * crz - srx * sry * srz) * pointOri.x +
                         (cry * srz - crz * srx * sry) * pointOri.y -
                         crx * sry * pointOri.z) *
                        coeff.z;

            float arz = ((crz * srx * sry - cry * srz) * pointOri.x +
                         (-cry * crz - srx * sry * srz) * pointOri.y) *
                        coeff.x +
                        (crx * crz * pointOri.x - crx * srz * pointOri.y) * coeff.y +
                        ((sry * srz + cry * crz * srx) * pointOri.x +
                         (crz * sry - cry * srx * srz) * pointOri.y) *
                        coeff.z;
            // camera -> lidar
            matA.at<float>(i, 0) = arz;
            matA.at<float>(i, 1) = arx;
            matA.at<float>(i, 2) = ary;
            matA.at<float>(i, 3) = coeff.z;
            matA.at<float>(i, 4) = coeff.x;
            matA.at<float>(i, 5) = coeff.y;
            matB.at<float>(i, 0) = -coeff.intensity;
        }

        cv::transpose(matA, matAt);
        matAtA = matAt * matA;
        matAtB = matAt * matB;
        cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);

        transformTobeMapped[0] += matX.at<float>(0, 0);
        transformTobeMapped[1] += matX.at<float>(1, 0);
        transformTobeMapped[2] += matX.at<float>(2, 0);
        transformTobeMapped[3] += matX.at<float>(3, 0);
        transformTobeMapped[4] += matX.at<float>(4, 0);
        transformTobeMapped[5] += matX.at<float>(5, 0);

        float deltaR = sqrt(pow(pcl::rad2deg(matX.at<float>(0, 0)), 2) +
                            pow(pcl::rad2deg(matX.at<float>(1, 0)), 2) +
                            pow(pcl::rad2deg(matX.at<float>(2, 0)), 2));
        float deltaT = sqrt(pow(matX.at<float>(3, 0) * 100, 2) +
                            pow(matX.at<float>(4, 0) * 100, 2) +
                            pow(matX.at<float>(5, 0) * 100, 2));

        if (deltaR < 0.05 && deltaT < 0.05) {
            return true;  // converged
        }
        return false;  // keep optimizing
    }

    void scan2MapOptimization() {
        if (cloudKeyPoses3D->points.empty()) return;

        if (laserCloudCornerLastDSNum > edgeFeatureMinValidNum &&
            laserCloudSurfLastDSNum > surfFeatureMinValidNum) {
            kdtreeCornerFromMap->setInputCloud(laserCloudCornerFromMapDS);
            kdtreeSurfFromMap->setInputCloud(laserCloudSurfFromMapDS);

            for (int iterCount = 0; iterCount < 30; iterCount++) {
                laserCloudOri->clear();
                coeffSel->clear();

                surfOptimization();

                // Compute inverse-density weights once and apply them in every iteration.
                if (iterCount == 0) {
                    if (enableParallelNormalDensityWeighting) {
                        computeNormalDensityWeightsParallel();
                    } else {
                        computeNormalDensityWeightsSerial();
                    }
                }
                applyNormalDensityWeights();

                combineOptimizationCoeffs();

                if (LMOptimization(iterCount) == true) break;
            }

            transformUpdate();
        } else {
            ROS_WARN(
                    "Not enough features! Only %d edge and %d planar features available.",
                    laserCloudCornerLastDSNum, laserCloudSurfLastDSNum);
        }
    }

    void transformUpdate() {
        if (cloudInfo.imuAvailable == true) {
            if (std::abs(cloudInfo.imuPitchInit) < 1.4) {
                double imuWeight = imuRPYWeight;
                tf::Quaternion imuQuaternion;
                tf::Quaternion transformQuaternion;
                double rollMid, pitchMid, yawMid;

                // slerp roll
                transformQuaternion.setRPY(transformTobeMapped[0], 0, 0);
                imuQuaternion.setRPY(cloudInfo.imuRollInit, 0, 0);
                tf::Matrix3x3(transformQuaternion.slerp(imuQuaternion, imuWeight))
                        .getRPY(rollMid, pitchMid, yawMid);
                transformTobeMapped[0] = rollMid;

                // slerp pitch
                transformQuaternion.setRPY(0, transformTobeMapped[1], 0);
                imuQuaternion.setRPY(0, cloudInfo.imuPitchInit, 0);
                tf::Matrix3x3(transformQuaternion.slerp(imuQuaternion, imuWeight))
                        .getRPY(rollMid, pitchMid, yawMid);
                transformTobeMapped[1] = pitchMid;
            }
        }

        transformTobeMapped[0] =
                constraintTransformation(transformTobeMapped[0], rotation_tollerance);
        transformTobeMapped[1] =
                constraintTransformation(transformTobeMapped[1], rotation_tollerance);
        transformTobeMapped[5] =
                constraintTransformation(transformTobeMapped[5], z_tollerance);

        incrementalOdometryAffineBack = trans2Affine3f(transformTobeMapped);
    }

    float constraintTransformation(float value, float limit) {
        if (value < -limit) value = -limit;
        if (value > limit) value = limit;

        return value;
    }

    bool saveFrame() {
        if (cloudKeyPoses3D->points.empty()) return true;

        if (sensor == SensorType::LIVOX) {
            if (timeLaserInfoCur - cloudKeyPoses6D->back().time > 1.0) return true;
        }

        Eigen::Affine3f transStart = pclPointToAffine3f(cloudKeyPoses6D->back());
        Eigen::Affine3f transFinal = pcl::getTransformation(
                transformTobeMapped[3], transformTobeMapped[4], transformTobeMapped[5],
                transformTobeMapped[0], transformTobeMapped[1], transformTobeMapped[2]);
        Eigen::Affine3f transBetween = transStart.inverse() * transFinal;
        float x, y, z, roll, pitch, yaw;
        pcl::getTranslationAndEulerAngles(transBetween, x, y, z, roll, pitch, yaw);

        if (abs(roll) < surroundingkeyframeAddingAngleThreshold &&
            abs(pitch) < surroundingkeyframeAddingAngleThreshold &&
            abs(yaw) < surroundingkeyframeAddingAngleThreshold &&
            sqrt(x * x + y * y + z * z) < surroundingkeyframeAddingDistThreshold)
            return false;

        // std::cout << "distance gap: " << sqrt(x * x + y * y) << std::endl;
        keyframeDistances.push_back(sqrt(x * x + y * y));

        return true;
    }

    void addOdomFactor() {
        if (cloudKeyPoses3D->points.empty()) {
            noiseModel::Diagonal::shared_ptr priorNoise =
                    noiseModel::Diagonal::Variances(
                            (Vector(6) << 1e-2, 1e-2, M_PI * M_PI, 1e8, 1e8, 1e8)
                                    .finished());  // rad*rad, meter*meter

            gtSAMgraph.add(PriorFactor<Pose3>(0, trans2gtsamPose(transformTobeMapped),
                                              priorNoise));
            initialEstimate.insert(0, trans2gtsamPose(transformTobeMapped));
        } else {
            noiseModel::Diagonal::shared_ptr odometryNoise =
                    noiseModel::Diagonal::Variances(
                            (Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4).finished());
            gtsam::Pose3 poseFrom =
                    pclPointTogtsamPose3(cloudKeyPoses6D->points.back());
            gtsam::Pose3 poseTo = trans2gtsamPose(transformTobeMapped);

            mtxGraph.lock();
            gtSAMgraph.add(BetweenFactor<Pose3>(
                    cloudKeyPoses3D->size() - 1, cloudKeyPoses3D->size(),
                    poseFrom.between(poseTo), odometryNoise));
            initialEstimate.insert(cloudKeyPoses3D->size(), poseTo);
            mtxGraph.unlock();
        }
    }

    void addGPSFactor() {
        if (gpsQueue.empty()) return;

        // wait for system initialized and settles down
        if (cloudKeyPoses3D->points.empty() || cloudKeyPoses3D->points.size() == 1)
            return;
        //    else {
        //      if (pointDistance(cloudKeyPoses3D->front(), cloudKeyPoses3D->back())
        //      < 5.0)
        //        return;
        //    }

        // pose covariance small, no need to correct
        //        if (poseCovariance(3, 3) < poseCovThreshold && poseCovariance(4,
        //        4) < poseCovThreshold)
        //            return;

        // last gps position
        static PointType lastGPSPoint;
        nav_msgs::Odometry thisGPS;
        if (syncGPS(gpsQueue, thisGPS, timeLaserInfoCur, 1.0 / gpsFrequence)) {
            // GPS too noisy, skip
            float noise_x = thisGPS.pose.covariance[0];
            float noise_y = thisGPS.pose.covariance[7];
            float noise_z = thisGPS.pose.covariance[14];

            // make sure the gps data is stable encough
            if (abs(noise_x) > gpsCovThreshold || abs(noise_y) > gpsCovThreshold)
                return;

//            float gps_x = thisGPS.pose.pose.position.x;
//            float gps_y = thisGPS.pose.pose.position.y;
//            float gps_z = thisGPS.pose.pose.position.z;
            double gps_x = 0.0, gps_y = 0.0, gps_z = 0.0;
            Eigen::Vector3d LLA(thisGPS.pose.covariance[1], thisGPS.pose.covariance[2], thisGPS.pose.covariance[3]);
            geo_converter.Forward(LLA[0], LLA[1], LLA[2], gps_x, gps_y, gps_z);

            if (!useGpsElevation) {
                gps_z = transformTobeMapped[5];
                noise_z = 0.01;
            }
            // GPS not properly initialized (0,0,0)
            if (abs(gps_x) < 1e-6 && abs(gps_y) < 1e-6) return;

            // Add GPS every a few meters
            PointType curGPSPoint;
            curGPSPoint.x = gps_x;
            curGPSPoint.y = gps_y;
            curGPSPoint.z = gps_z;
            if (pointDistance(curGPSPoint, lastGPSPoint) < GPSDISTANCE)
                return;
            else
                lastGPSPoint = curGPSPoint;

            if (debugGps) {
                ROS_INFO("curr gps pose: %f, %f , %f", gps_x, gps_y, gps_z);
                ROS_INFO("curr gps cov: %f, %f , %f", thisGPS.pose.covariance[0],
                         thisGPS.pose.covariance[7], thisGPS.pose.covariance[14]);
            }

            gtsam::Vector Vector3(3);
            Vector3 << noise_x, noise_y, noise_z;
            // Vector3 << max(noise_x, 1.0f), max(noise_y, 1.0f), max(noise_z, 1.0f);
            noiseModel::Diagonal::shared_ptr gps_noise =
                    noiseModel::Diagonal::Variances(Vector3);
            gtsam::GPSFactor gps_factor(cloudKeyPoses3D->size(),
                                        gtsam::Point3(gps_x, gps_y, gps_z),
                                        gps_noise);
            keyframeGPSfactor.push_back(gps_factor);
            cloudKeyGPSPoses3D->points.push_back(curGPSPoint);

            // only a trick!
            // we need to accumulate some accurate gps points to initialize the
            // transform between gps coordinate system and LIO coordinate system and
            // then we can add gps points one by one into the pose graph or the whole
            // pose graph will crashed if giving some respectively bad gps points at
            // first.
            if (keyframeGPSfactor.size() < 20) {
                ROS_INFO("Accumulated gps factor: %zu", keyframeGPSfactor.size());
                return;
            }

            if (!gpsTransfromInit) {
                ROS_INFO("Initialize GNSS transform!");
                for (std::size_t i = 0; i < keyframeGPSfactor.size(); ++i) {
                    gtsam::GPSFactor gpsFactor = keyframeGPSfactor.at(i);
                    gtSAMgraph.add(gpsFactor);
                    gpsIndexContainer[gpsFactor.key()] = i;
                }
                gpsTransfromInit = true;
            } else {
                // After the coordinate systems are aligned, in theory, the GPS z and
                // the z estimated by the current LIO system should not be too
                // different. Otherwise, there is a problem with the quality of the
                // secondary GPS point.
                //                if (abs(gps_z - cloudKeyPoses3D->back().z) > 10.0) {
                //                    // ROS_WARN("Too large GNSS z noise %f", noise_z);
                //                    gtsam::Vector Vector3(3);
                //                    Vector3 << max(noise_x, 10000.0f), max(noise_y,
                //                    10000.0f), max(noise_z, 100000.0f);
                //                    // gps_noise =
                //                    noiseModel::Diagonal::Variances(Vector3);
                //                    // gps_factor =
                //                    gtsam::GPSFactor(cloudKeyPoses3D->size(),
                //                    gtsam::Point3(gps_x, gps_y, gps_z),
                //                    // gps_noise);
                //                }
                // add loop constriant
                mtxGraph.lock();
                gtSAMgraph.add(gps_factor);
                mtxGraph.unlock();
                gpsIndexContainer[cloudKeyPoses3D->size()] =
                        cloudKeyGPSPoses3D->size() - 1;
            }
            aLoopIsClosed = true;
        }
    }

    void addLoopFactor() {
        if (loopIndexQueue.empty()) return;

        for (int i = 0; i < (int) loopIndexQueue.size(); ++i) {
            int indexFrom = loopIndexQueue[i].first;
            int indexTo = loopIndexQueue[i].second;
            gtsam::Pose3 poseBetween = loopPoseQueue[i];
            gtsam::noiseModel::Diagonal::shared_ptr noiseBetween = loopNoiseQueue[i];
            mtxGraph.lock();
            gtSAMgraph.add(
                    BetweenFactor<Pose3>(indexFrom, indexTo, poseBetween, noiseBetween));
            mtxGraph.unlock();
        }

        loopIndexQueue.clear();
        loopPoseQueue.clear();
        loopNoiseQueue.clear();
        aLoopIsClosed = true;
    }

    void saveKeyFramesAndFactor() {
        if (saveFrame() == false) return;

        // odom factor
        addOdomFactor();

        // gps factor
        if (useGPS) addGPSFactor();

        // loop factor
        addLoopFactor();

        // cout << "****************************************************" << endl;
        // gtSAMgraph.print("GTSAM Graph:\n");

        // add raw odom
        nav_msgs::Odometry laserOdometryROS;
        transformEiegn2Odom(timeLaserInfoCur, laserOdometryROS,
                            transformTobeMapped);
        keyframeRawOdom.push_back(laserOdometryROS);

        // update iSAM
        isam->update(gtSAMgraph, initialEstimate);
        isam->update();

        if (aLoopIsClosed == true) {
            isam->update();
            isam->update();
            isam->update();
            isam->update();
            isam->update();
        }

        gtSAMgraph.resize(0);
        initialEstimate.clear();

        // save key poses
        PointType thisPose3D;
        PointTypePose thisPose6D;
        Pose3 latestEstimate;

        isamCurrentEstimate = isam->calculateEstimate();
        latestEstimate =
                isamCurrentEstimate.at<Pose3>(isamCurrentEstimate.size() - 1);
        // cout << "****************************************************" << endl;
        // isamCurrentEstimate.print("Current estimate: ");

        thisPose3D.x = latestEstimate.translation().x();
        thisPose3D.y = latestEstimate.translation().y();
        thisPose3D.z = latestEstimate.translation().z();
        thisPose3D.intensity =
                cloudKeyPoses3D->size();  // this can be used as index
        cloudKeyPoses3D->push_back(thisPose3D);

        thisPose6D.x = thisPose3D.x;
        thisPose6D.y = thisPose3D.y;
        thisPose6D.z = thisPose3D.z;
        thisPose6D.intensity = thisPose3D.intensity;  // this can be used as index
        thisPose6D.roll = latestEstimate.rotation().roll();
        thisPose6D.pitch = latestEstimate.rotation().pitch();
        thisPose6D.yaw = latestEstimate.rotation().yaw();
        thisPose6D.time = timeLaserInfoCur;
        cloudKeyPoses6D->push_back(thisPose6D);

        // cout << "****************************************************" << endl;
        // cout << "Pose covariance:" << endl;
        // cout << isam->marginalCovariance(isamCurrentEstimate.size()-1) << endl <<
        // endl;
        poseCovariance = isam->marginalCovariance(isamCurrentEstimate.size() - 1);

        // save updated transform
        transformTobeMapped[0] = latestEstimate.rotation().roll();
        transformTobeMapped[1] = latestEstimate.rotation().pitch();
        transformTobeMapped[2] = latestEstimate.rotation().yaw();
        transformTobeMapped[3] = latestEstimate.translation().x();
        transformTobeMapped[4] = latestEstimate.translation().y();
        transformTobeMapped[5] = latestEstimate.translation().z();

        // save all the received edge and surf points
        pcl::PointCloud<PointType>::Ptr thisCornerKeyFrame(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr thisSurfKeyFrame(
                new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr thislaserCloudRawKeyFrame(
                new pcl::PointCloud<PointType>());
        pcl::copyPointCloud(*laserCloudCornerLastDS, *thisCornerKeyFrame);
        pcl::copyPointCloud(*laserCloudSurfLastDS, *thisSurfKeyFrame);
//        pcl::copyPointCloud(*laserCloudRawDS, *thislaserCloudRawKeyFrame);
        pcl::copyPointCloud(*laserCloudRaw, *thislaserCloudRawKeyFrame);

        // save key frame cloud
        cornerCloudKeyFrames.push_back(thisCornerKeyFrame);
        surfCloudKeyFrames.push_back(thisSurfKeyFrame);
        // if you want to save raw cloud
//        laserCloudRawKeyFrames.push_back(thislaserCloudRawKeyFrame);
        keyframeCloudDeskewed.push_back(cloudInfo.cloud_deskewed);
        keyframeTimes.push_back(timeLaserInfoStamp.toSec());

        // save keyframe pose odom
        //        nav_msgs::Odometry updatesOdometryROS;
        //        transformEiegn2Odom(timeLaserInfoCur, updatesOdometryROS,
        //        transformTobeMapped);
        //        keyframePosesOdom.push_back(updatesOdometryROS);

        // save path for visualization
        updatePath(thisPose6D);
    }

    void correctPoses() {
        if (cloudKeyPoses3D->points.empty()) return;

        if (aLoopIsClosed == true) {
            // clear map cache
            laserCloudMapContainer.clear();
            // clear path
            globalPath.poses.clear();

            // update key poses
            int numPoses = isamCurrentEstimate.size();
            for (int i = 0; i < numPoses; ++i) {
                cloudKeyPoses3D->points[i].x =
                        isamCurrentEstimate.at<Pose3>(i).translation().x();
                cloudKeyPoses3D->points[i].y =
                        isamCurrentEstimate.at<Pose3>(i).translation().y();
                cloudKeyPoses3D->points[i].z =
                        isamCurrentEstimate.at<Pose3>(i).translation().z();

                cloudKeyPoses6D->points[i].x = cloudKeyPoses3D->points[i].x;
                cloudKeyPoses6D->points[i].y = cloudKeyPoses3D->points[i].y;
                cloudKeyPoses6D->points[i].z = cloudKeyPoses3D->points[i].z;
                cloudKeyPoses6D->points[i].roll =
                        isamCurrentEstimate.at<Pose3>(i).rotation().roll();
                cloudKeyPoses6D->points[i].pitch =
                        isamCurrentEstimate.at<Pose3>(i).rotation().pitch();
                cloudKeyPoses6D->points[i].yaw =
                        isamCurrentEstimate.at<Pose3>(i).rotation().yaw();

                updatePath(cloudKeyPoses6D->points[i]);
            }

            aLoopIsClosed = false;
        }
    }

    void updatePath(const PointTypePose &pose_in) {
        geometry_msgs::PoseStamped pose_stamped;

        /*----------------------------------------------------------*/
        // transform Current frame to Body_imu frame
        //    tf::Quaternion rot_to_bodyimu(0.003148, -0.002479, 0.000524,0.999992);
        //    //tf::Quaternion rot_to_bodyimu(0,0,0,1);
        //    tf::Vector3 trans_to_bodyimu(-0.047781, 0.007303, -0.026583);
        //    tf::Transform current_to_bodyimu(rot_to_bodyimu,trans_to_bodyimu);
        //    tf::Transform current_pose(tf::createQuaternionFromRPY(pose_in.roll,
        //    pose_in.pitch, pose_in.yaw),
        //                               tf::Vector3(pose_in.x, pose_in.y,
        //                               pose_in.z));
        //    //std::cout<< "previous pose: " << current_pose.getOrigin().x() <<"
        //    "<<current_pose.getOrigin().y()<<"  " <<current_pose.getOrigin().z()
        //    << std::endl; current_pose = current_to_bodyimu * current_pose;
        // std::cout<< "Transformed pose: " << current_pose.getOrigin().x()<<"  "
        // <<current_pose.getOrigin().y()<<"  " <<current_pose.getOrigin().z() <<
        // "\n" << std::endl;

        //    pose_stamped.header.stamp = ros::Time().fromSec(pose_in.time);
        //    pose_stamped.header.frame_id = odometryFrame;
        //    pose_stamped.pose.position.x = current_pose.getOrigin().x();
        //    pose_stamped.pose.position.y = current_pose.getOrigin().y();
        //    pose_stamped.pose.position.z = current_pose.getOrigin().z();
        //    pose_stamped.pose.orientation.x =  current_pose.getRotation().x();
        //    pose_stamped.pose.orientation.y =  current_pose.getRotation().y();
        //    pose_stamped.pose.orientation.z =  current_pose.getRotation().z();
        //    pose_stamped.pose.orientation.w =  current_pose.getRotation().w();
        /*----------------------------------------------------------*/

        pose_stamped.header.stamp = ros::Time().fromSec(pose_in.time);
        pose_stamped.header.frame_id = odometryFrame;
        pose_stamped.pose.position.x = pose_in.x;
        pose_stamped.pose.position.y = pose_in.y;
        pose_stamped.pose.position.z = pose_in.z;
        tf::Quaternion q =
                tf::createQuaternionFromRPY(pose_in.roll, pose_in.pitch, pose_in.yaw);
        pose_stamped.pose.orientation.x = q.x();
        pose_stamped.pose.orientation.y = q.y();
        pose_stamped.pose.orientation.z = q.z();
        pose_stamped.pose.orientation.w = q.w();

        globalPath.poses.push_back(pose_stamped);
    }

    void transformEiegn2Odom(double timestamp,
                             nav_msgs::Odometry &laserOdometryROS,
                             float transform[6]) {
        laserOdometryROS.header.stamp = ros::Time().fromSec(timestamp);
        laserOdometryROS.header.frame_id = odometryFrame;
        laserOdometryROS.child_frame_id = "odom_mapping";
        laserOdometryROS.pose.pose.position.x = transform[3];
        laserOdometryROS.pose.pose.position.y = transform[4];
        laserOdometryROS.pose.pose.position.z = transform[5];
        laserOdometryROS.pose.pose.orientation =
                tf::createQuaternionMsgFromRollPitchYaw(transform[0], transform[1],
                                                        transform[2]);
    }

    void publishOdometry() {
        // Publish odometry for ROS (global)
        nav_msgs::Odometry laserOdometryROS;
        transformEiegn2Odom(timeLaserInfoCur, laserOdometryROS,
                            transformTobeMapped);
        //        laserOdometryROS.header.stamp = timeLaserInfoStamp;
        //        laserOdometryROS.header.frame_id = odometryFrame;
        //        laserOdometryROS.child_frame_id = "odom_mapping";
        //        laserOdometryROS.pose.pose.position.x = transformTobeMapped[3];
        //        laserOdometryROS.pose.pose.position.y = transformTobeMapped[4];
        //        laserOdometryROS.pose.pose.position.z = transformTobeMapped[5];
        //        laserOdometryROS.pose.pose.orientation =
        //                tf::createQuaternionMsgFromRollPitchYaw(transformTobeMapped[0],
        //                transformTobeMapped[1],
        //                                                        transformTobeMapped[2]);
        pubLaserOdometryGlobal.publish(laserOdometryROS);

        // Publish TF
        static tf::TransformBroadcaster br;
        tf::Transform t_odom_to_lidar = tf::Transform(
                tf::createQuaternionFromRPY(transformTobeMapped[0],
                                            transformTobeMapped[1],
                                            transformTobeMapped[2]),
                tf::Vector3(transformTobeMapped[3], transformTobeMapped[4],
                            transformTobeMapped[5]));
        tf::StampedTransform trans_odom_to_lidar = tf::StampedTransform(
                t_odom_to_lidar, timeLaserInfoStamp, odometryFrame, "lidar_link");
        br.sendTransform(trans_odom_to_lidar);

        if (useGPS) {
//            if (gpsTransfromInit) {
            /** we first update the initial GPS origin points since it may not fix here */
            //                Eigen::Vector3d origin_point(cloudKeyPoses6D->at(0).x,
            //                                             cloudKeyPoses6D->at(0).y,
            //                                             cloudKeyPoses6D->at(0).z);
            //                // ENU->LLA
            //                Eigen::Vector3d update_origin_lla;
            //                geo_converter.Reverse(origin_point[0], origin_point[1], origin_point[2], update_origin_lla[0],
            //                                      update_origin_lla[1],
            //                                      update_origin_lla[2]);
            //geo_converter.Reset(update_origin_lla[0], update_origin_lla[1], update_origin_lla[2]);
            // std::cout << " origin points: " << originLLA.transpose() << std::endl;
            // std::cout << " update origin points: " << update_origin_lla.transpose() << std::endl;
            //                originLLA = update_origin_lla;
            //                updateOrigin = false;
            // ROS_WARN("UPDATE MAP ORIGIN SUCCESS!");
//            }

            /** we transform the  ENU point to LLA point for visualization with rviz_satellite*/
            Eigen::Vector3d curr_point(cloudKeyPoses6D->back().x,
                                       cloudKeyPoses6D->back().y,
                                       cloudKeyPoses6D->back().z);
            Eigen::Vector3d curr_lla;
            // ENU->LLA
            geo_converter.Reverse(curr_point[0], curr_point[1], curr_point[2], curr_lla[0], curr_lla[1],
                                  curr_lla[2]);
            //                std::cout << std::setprecision(9)
            //                          << "CURR LLA: " << originLLA.transpose() << std::endl;
            //                std::cout << std::setprecision(9)
            //                          << "update LLA: " << curr_lla.transpose() << std::endl;
            sensor_msgs::NavSatFix fix_msgs;
            fix_msgs.header.stamp = ros::Time().fromSec(timeLaserInfoCur);
            fix_msgs.header.frame_id = odometryFrame;
            fix_msgs.latitude = curr_lla[0];
            fix_msgs.longitude = curr_lla[1];
            fix_msgs.altitude = curr_lla[2];
            pubGPSOdometry.publish(fix_msgs);
        }

        // Publish odometry for ROS (incremental)
        static bool lastIncreOdomPubFlag = false;
        static nav_msgs::Odometry laserOdomIncremental;  // incremental odometry msg
        static Eigen::Affine3f increOdomAffine;  // incremental odometry in affine
        if (lastIncreOdomPubFlag == false) {
            lastIncreOdomPubFlag = true;
            laserOdomIncremental = laserOdometryROS;
            increOdomAffine = trans2Affine3f(transformTobeMapped);
        } else {
            Eigen::Affine3f affineIncre = incrementalOdometryAffineFront.inverse() *
                                          incrementalOdometryAffineBack;
            increOdomAffine = increOdomAffine * affineIncre;
            float x, y, z, roll, pitch, yaw;
            pcl::getTranslationAndEulerAngles(increOdomAffine, x, y, z, roll, pitch,
                                              yaw);
            if (cloudInfo.imuAvailable == true) {
                if (std::abs(cloudInfo.imuPitchInit) < 1.4) {
                    double imuWeight = 0.1;
                    tf::Quaternion imuQuaternion;
                    tf::Quaternion transformQuaternion;
                    double rollMid, pitchMid, yawMid;

                    // slerp roll
                    transformQuaternion.setRPY(roll, 0, 0);
                    imuQuaternion.setRPY(cloudInfo.imuRollInit, 0, 0);
                    tf::Matrix3x3(transformQuaternion.slerp(imuQuaternion, imuWeight))
                            .getRPY(rollMid, pitchMid, yawMid);
                    roll = rollMid;

                    // slerp pitch
                    transformQuaternion.setRPY(0, pitch, 0);
                    imuQuaternion.setRPY(0, cloudInfo.imuPitchInit, 0);
                    tf::Matrix3x3(transformQuaternion.slerp(imuQuaternion, imuWeight))
                            .getRPY(rollMid, pitchMid, yawMid);
                    pitch = pitchMid;
                }
            }
            laserOdomIncremental.header.stamp = timeLaserInfoStamp;
            laserOdomIncremental.header.frame_id = odometryFrame;
            laserOdomIncremental.child_frame_id = "odom_mapping";
            laserOdomIncremental.pose.pose.position.x = x;
            laserOdomIncremental.pose.pose.position.y = y;
            laserOdomIncremental.pose.pose.position.z = z;
            laserOdomIncremental.pose.pose.orientation =
                    tf::createQuaternionMsgFromRollPitchYaw(roll, pitch, yaw);
            if (isDegenerate)
                laserOdomIncremental.pose.covariance[0] = 1;
            else
                laserOdomIncremental.pose.covariance[0] = 0;
        }
        pubLaserOdometryIncremental.publish(laserOdomIncremental);
    }

    void publishFrames() {
        if (cloudKeyPoses3D->points.empty()) return;
        // publish key poses
        publishCloud(pubKeyPoses, cloudKeyPoses3D, timeLaserInfoStamp,
                     odometryFrame);
        // Publish surrounding key frames
        publishCloud(pubRecentKeyFrames, laserCloudSurfFromMapDS,
                     timeLaserInfoStamp, odometryFrame);
        // publish registered key frame
        if (pubRecentKeyFrame.getNumSubscribers() != 0) {
            pcl::PointCloud<PointType>::Ptr cloudOut(
                    new pcl::PointCloud<PointType>());
            PointTypePose thisPose6D = trans2PointTypePose(transformTobeMapped);
            *cloudOut += *transformPointCloud(laserCloudCornerLastDS, &thisPose6D);
            *cloudOut += *transformPointCloud(laserCloudSurfLastDS, &thisPose6D);
            publishCloud(pubRecentKeyFrame, cloudOut, timeLaserInfoStamp,
                         odometryFrame);
        }
        // publish registered high-res raw cloud
        if (pubCloudRegisteredRaw.getNumSubscribers() != 0) {
            pcl::PointCloud<PointType>::Ptr cloudOut(
                    new pcl::PointCloud<PointType>());
            pcl::fromROSMsg(cloudInfo.cloud_deskewed, *cloudOut);
            PointTypePose thisPose6D = trans2PointTypePose(transformTobeMapped);
            *cloudOut = *transformPointCloud(cloudOut, &thisPose6D);
            publishCloud(pubCloudRegisteredRaw, cloudOut, timeLaserInfoStamp,
                         odometryFrame);
        }
        if (pubCloudRaw.getNumSubscribers() != 0) {
            pcl::PointCloud<PointType>::Ptr cloudOut(
                    new pcl::PointCloud<PointType>());
            pcl::fromROSMsg(cloudInfo.cloud_deskewed, *cloudOut);
            publishCloud(pubCloudRaw, cloudOut, timeLaserInfoStamp, lidarFrame);
        }

        // publish path
        if (pubPath.getNumSubscribers() != 0) {
            globalPath.header.stamp = timeLaserInfoStamp;
            globalPath.header.frame_id = odometryFrame;
            pubPath.publish(globalPath);
        }
        // publish SLAM infomation for 3rd-party usage
        static int lastSLAMInfoPubSize = -1;
        if (pubSLAMInfo.getNumSubscribers() != 0) {
            if (lastSLAMInfoPubSize != cloudKeyPoses6D->size()) {
                idw_lio_o::cloud_info slamInfo;
                slamInfo.header.stamp = timeLaserInfoStamp;
                pcl::PointCloud<PointType>::Ptr cloudOut(
                        new pcl::PointCloud<PointType>());
                *cloudOut += *laserCloudCornerLastDS;
                *cloudOut += *laserCloudSurfLastDS;
                slamInfo.key_frame_cloud = publishCloud(ros::Publisher(), cloudOut,
                                                        timeLaserInfoStamp, lidarFrame);
                slamInfo.key_frame_poses =
                        publishCloud(ros::Publisher(), cloudKeyPoses6D, timeLaserInfoStamp,
                                     odometryFrame);
                pcl::PointCloud<PointType>::Ptr localMapOut(
                        new pcl::PointCloud<PointType>());
                *localMapOut += *laserCloudCornerFromMapDS;
                *localMapOut += *laserCloudSurfFromMapDS;
                slamInfo.key_frame_map = publishCloud(
                        ros::Publisher(), localMapOut, timeLaserInfoStamp, odometryFrame);
                pubSLAMInfo.publish(slamInfo);
                lastSLAMInfoPubSize = cloudKeyPoses6D->size();
            }
        }
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "idw_lio_o");
    mapOptimization MO;
    ROS_INFO("\033[1;32m----> Map Optimization Started.\033[0m");

    std::thread loopthread(&mapOptimization::loopClosureThread, &MO);
    std::thread visualizeMapThread(&mapOptimization::visualizeGlobalMapThread,
                                   &MO);

    ros::spin();

    loopthread.join();
    visualizeMapThread.join();

    return 0;
}
