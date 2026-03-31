/*
 * Copyright (C) 2021 by Autonomous Driving Group, Shanghai AI Laboratory
 * Limited. All rights reserved.
 * Yan Guohang <yanguohang@pjlab.org.cn>
 * Ouyang Jinhua <ouyangjinhua@pjlab.org.cn>
 */
#include <Eigen/Core>
#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>

#include "calibration.hpp"
#include "extrinsic_param.hpp"
#include "registration.hpp"
// #include "gen_BALM_feature.hpp"
#include <iostream>

#include "logging.hpp"
#include "transform_util.hpp"
using namespace std;

int main(int argc, char **argv) {
  if (argc != 4) {
    cout << "Usage: ./run_lidar2imu <lidar_pcds_dir> <poses_path> "
            "<extrinsic_json> "
            "\nexample:\n\t"
            "./bin/run_lidar2imu data/top_center_lidar/ "
            "data/NovAtel-pose-lidar-time.txt "
            "data/gnss-to-top_center_lidar-extrinsic.json "
         << endl;
    return 0;
  }
  string lidar_pcds_dir = argv[1];
  string poses_path = argv[2];
  string extrinsic_json = argv[3];
  string stitching_path = "stitching.pcd";
  // load extrinsic
  Eigen::Matrix4d json_param;
  LoadExtrinsic(extrinsic_json, json_param);
  LOGI("Load extrinsic!");
  // convert to lidar 2 imu
  // Eigen::Matrix4d lidar2imu_extrinsic = json_param.inverse().eval();
  // std::cout << json_param << std::endl;

  // Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  // Registrator registrator;
  // registrator.LoadOdometerData(poses_path, json_param);
  // registrator.LoadLidarPCDs(lidar_pcds_dir);
  // registrator.RegistrationByGroundPlane(transform);
  // registrator.RegistrationByVoxelOccupancy(transform);
  // registrator.SaveStitching(stitching_path);
  // std::cout << "the calibration result is " << std::endl;
  // std::cout << transform << std::endl;
  // Eigen::Quaterniond transform_q(transform.block<3, 3>(0, 0));
  // transform_q.normalized();
  // std::cout << "ql2i w x y z " << std::endl;
  // std::cout << transform_q.w() << ", " << transform_q.x() << ", " << transform_q.y() << ", " << transform_q.z() << " " << std::endl;
  // std::cout << "tl2i x y z " <<std::endl;
  // std::cout << transform(0, 3) << ", " << transform(1, 3) << ", " << transform(2, 3) << " " << std::endl;
  
  Calibrator calibrator;
  calibrator.Calibration(lidar_pcds_dir, poses_path, json_param);

  return 0;
}

// int main(int argc, char **argv) {
//   if (argc != 2) {
//     cout << "Usage: ./run_lidar2imu <lidar_pcd_path> "
//             "\nexample:\n\t"
//             "./bin/run_lidar2imu data/top_center_lidar/example.pcd "
//          << endl;
//     return 0;
//   }
//     pcl::PointCloud<LidarPointXYZIRT>::Ptr cloud(
//         new pcl::PointCloud<LidarPointXYZIRT>);
//     std::string lidar_file_name = argv[1];
//     if (pcl::io::loadPCDFile(lidar_file_name, *cloud) < 0) {
//         std::cout << "cannot open pcd_file: " << lidar_file_name << "\n";
//         exit(1);
//     }
//     pcl::PointCloud<pcl::PointXYZI>::Ptr pl_corn(new
//     pcl::PointCloud<pcl::PointXYZI>);
//     pcl::PointCloud<pcl::PointXYZI>::Ptr pl_surf(new
//     pcl::PointCloud<pcl::PointXYZI>);
//     pcl::PointCloud<pcl::PointXYZI>::Ptr pl_surf_sharp(new
//     pcl::PointCloud<pcl::PointXYZI>);
//     genPcdFeature(cloud, pl_surf, pl_surf_sharp, pl_corn);
//     return 0;
// }