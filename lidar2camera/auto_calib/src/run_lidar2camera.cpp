/*
 * Copyright (C) 2021 by Autonomous Driving Group, Shanghai AI Laboratory
 * Limited. All rights reserved.
 * Yan Guohang <yanguohang@pjlab.org.cn>
 */

#include "DataReader.hpp"
#include "camera_feature.hpp"
#include "lidar_feature.hpp"
#include "optimizer.hpp"
#include <iostream>
#include <opencv2/opencv.hpp>

using namespace std;
int main(int argc, char **argv) {

  if (argc != 5) {
    cout << "Usage: ./run_lidar2camera <mask_path> <pcd_path> <intrinsic_json> "
            "<extrinsic_json>"
            "\nexample:\n\t"
            "./bin/run_lidar2camera data/mask.jpg data/calib.pcd "
            "data/center_camera-intrinsic.json "
            "data/top_center_lidar-to-center_camera-extrinsic.json"
         << endl;
    return 0;
  }

  string image_path = argv[1];
  string pcd_path = argv[2];
  string intrinsic_json_path = argv[3];
  string extrinsic_json_path = argv[4];

  // readParameters(config_file, car_config_path);
  Eigen::Matrix4d extrinsic;
  Eigen::Matrix3d intrinsic;
  cv::Mat distortion;

  LoadIntrinsic(intrinsic_json_path, intrinsic, distortion);
  LoadExtrinsic(extrinsic_json_path, extrinsic);
  std::cout << "original extrinsic: " << std::endl << "rotation matrix: " << std::fixed << std::setprecision(9) << std::endl
            << extrinsic(0, 0) << " " << extrinsic(0, 1) << " " << extrinsic(0, 2) << " " << extrinsic(0, 3) << std::endl
            << extrinsic(1, 0) << " " << extrinsic(1, 1) << " " << extrinsic(1, 2) << " " << extrinsic(1, 3) << std::endl
            << extrinsic(2, 0) << " " << extrinsic(2, 1) << " " << extrinsic(2, 2) << " " << extrinsic(2, 3) << std::endl
            << extrinsic(3, 0) << " " << extrinsic(3, 1) << " " << extrinsic(3, 2) << " " << extrinsic(3, 3) << std::endl
            << std::endl; 

  LidarFeature lidar_feature(pcd_path, intrinsic, extrinsic);
  pcl::PointCloud<pcl::PointXYZI>::Ptr register_cloud(
      new pcl::PointCloud<pcl::PointXYZI>);
  // std::cout << "intrinsic before undistortion: " << std::fixed << std::setprecision(6) << std::endl
  //           << intrinsic(0, 0) << " " << intrinsic(0, 1) << " " << intrinsic(0, 2) << std::endl
  //           << intrinsic(1, 0) << " " << intrinsic(1, 1) << " " << intrinsic(1, 2) << std::endl
  //           << intrinsic(2, 0) << " " << intrinsic(2, 1) << " " << intrinsic(2, 2) << std::endl
  //           << std::endl;
  cv::Mat distance_img =
      CameraFeature::undistortion(image_path, intrinsic, distortion);

  // std::cout << "intrinsic after undistortion: " << std::fixed << std::setprecision(6) << std::endl
  //           << intrinsic(0, 0) << " " << intrinsic(0, 1) << " " << intrinsic(0, 2) << std::endl
  //           << intrinsic(1, 0) << " " << intrinsic(1, 1) << " " << intrinsic(1, 2) << std::endl
  //           << intrinsic(2, 0) << " " << intrinsic(2, 1) << " " << intrinsic(2, 2) << std::endl
  //           << std::endl;
  lidar_feature.extract_feature(&distance_img, register_cloud);

  register_cloud->height = 1;
  register_cloud->width = register_cloud->points.size();
  pcl::io::savePCDFileBinary("register_cloud.pcd", *register_cloud);

  pcl::PointCloud<pcl::PointXYZI>::Ptr register_cloud_hand(
      new pcl::PointCloud<pcl::PointXYZI>);
  std::cout << "data/carefree17/register_cloud.pcd" << std::endl;
  if (pcl::io::loadPCDFile<pcl::PointXYZI>("data/carefree17/register_cloud.pcd", *register_cloud_hand) ==
      -1) //* load the file
  {
    PCL_ERROR("Couldn't read file test_pcd.pcd \n");
    return 0;
  }

  // optimizing
  Optimizer optimizer(&intrinsic, &extrinsic);
  // optimizer.Calibrate(&distance_img, register_cloud);
  optimizer.Calibrate(&distance_img, register_cloud_hand);
  return 0;
}