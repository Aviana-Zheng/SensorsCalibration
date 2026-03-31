#include <chrono> // NOLINT
#include <iostream>
#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/crop_box.h>
#include <thread> // NOLINT
#include <time.h>

#include "calibration.hpp"

unsigned char color_map[10][3] = {{255, 255, 255}, // "white"
                                  {255, 0, 0},     // "red"
                                  {0, 255, 0},     // "green"
                                  {0, 0, 255},     // "blue"
                                  {255, 255, 0},   // "yellow"
                                  {255, 0, 255},   // "pink"
                                  {50, 255, 255},  // "light-blue"
                                  {135, 60, 0},    //
                                  {150, 240, 80},  //
                                  {80, 30, 180}};  //

void LoadPointCloud(
    const std::string &filename,
    std::map<int32_t, pcl::PointCloud<pcl::PointXYZI>> &lidar_points) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cout << "[ERROR] open file " << filename << " failed." << std::endl;
    exit(1);
  }
  std::string line, tmpStr;
  while (getline(file, line)) {
    int32_t device_id;
    std::string point_cloud_path;
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZI>);

    std::stringstream ss(line);
    ss >> tmpStr >> device_id;
    getline(file, line);
    ss = std::stringstream(line);
    ss >> tmpStr >> point_cloud_path;
    if (pcl::io::loadPCDFile(point_cloud_path, *cloud) < 0) {
      std::cout << "[ERROR] cannot open pcd_file: " << point_cloud_path << "\n";
      exit(1);
    }

    std::vector<int> mapping;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, mapping);

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_no_ceiling(new pcl::PointCloud<pcl::PointXYZI>);
    if(device_id != 0) {
      pcl::CropBox<pcl::PointXYZI> cropBoxFilter;
      cropBoxFilter.setMin(Eigen::Vector4f(-30.0, -30.0, -10.0, 1.0));
      cropBoxFilter.setMax(Eigen::Vector4f(30.0, 30.0, 1.0, 1.0));
      cropBoxFilter.setNegative(false);     
      cropBoxFilter.setInputCloud(cloud);
      cropBoxFilter.filter(*cloud_no_ceiling);

      lidar_points.insert(std::make_pair(device_id, *cloud_no_ceiling));
    } else {
      lidar_points.insert(std::make_pair(device_id, *cloud));
    }
  }
}

void LoadCalibFile(const std::string &filename,
                   std::map<int32_t, InitialExtrinsic> &calib_extrinsic) {
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cout << "open file " << filename << " failed." << std::endl;
    exit(1);
  }
  float degree_2_radian = 0.017453293;
  std::string line, tmpStr;
  while (getline(file, line)) {
    int32_t device_id;
    InitialExtrinsic extrinsic;
    std::stringstream ss(line);
    ss >> tmpStr >> device_id;
    getline(file, line);
    ss = std::stringstream(line);
    ss >> tmpStr >> extrinsic.euler_angles[0] >> extrinsic.euler_angles[1] >>
        extrinsic.euler_angles[2] >> extrinsic.t_matrix[0] >>
        extrinsic.t_matrix[1] >> extrinsic.t_matrix[2];

    extrinsic.euler_angles[0] = extrinsic.euler_angles[0] * degree_2_radian;
    extrinsic.euler_angles[1] = extrinsic.euler_angles[1] * degree_2_radian;
    extrinsic.euler_angles[2] = extrinsic.euler_angles[2] * degree_2_radian;
    calib_extrinsic.insert(std::make_pair(device_id, extrinsic));
  }
}

void saveResult(const int &slave_id, const Eigen::Matrix4d &calibration_matrix) {
  std::string file_name =
      "lidar2lidar_extrinsic_" + std::to_string(slave_id) + ".txt";
  std::ofstream fCalib(file_name);
  if (!fCalib.is_open()) {
    std::cerr << "open file " << file_name << " failed." << std::endl;
    return;
  }
  fCalib << "Extrinsic:\n" << std::endl;
  fCalib << "R:\n"
         << calibration_matrix(0, 0) << " " << calibration_matrix(0, 1) << " "
         << calibration_matrix(0, 2) << "\n"
         << calibration_matrix(1, 0) << " " << calibration_matrix(1, 1) << " "
         << calibration_matrix(1, 2) << "\n"
         << calibration_matrix(2, 0) << " " << calibration_matrix(2, 1) << " "
         << calibration_matrix(2, 2) << "\n" << std::endl;
  
  Eigen::Quaterniond transform_q(calibration_matrix.block<3, 3>(0, 0));
  transform_q.normalized();
  fCalib << "q: w x y z\n"
         << transform_q.w() << " " << transform_q.x() << " " 
         << transform_q.y() << " " << transform_q.z() << "\n"
         << std::endl;
  
  fCalib << "t: x y z\n " 
         << calibration_matrix(0, 3) << " " << calibration_matrix(1, 3) 
         << " " << calibration_matrix(2, 3) << "\n" << std::endl;

  fCalib << "************* json format *************" << std::endl;
  fCalib << "Extrinsic:" << std::endl;
  fCalib << "[" << calibration_matrix(0, 0) << "," << calibration_matrix(0, 1)
         << "," << calibration_matrix(0, 2) << "," << calibration_matrix(0, 3)
         << "],"
         << "[" << calibration_matrix(1, 0) << "," << calibration_matrix(1, 1)
         << "," << calibration_matrix(1, 2) << "," << calibration_matrix(1, 3)
         << "],"
         << "[" << calibration_matrix(2, 0) << "," << calibration_matrix(2, 1)
         << "," << calibration_matrix(2, 2) << "," << calibration_matrix(2, 3)
         << "],"
         << "[" << calibration_matrix(3, 0) << "," << calibration_matrix(3, 1)
         << "," << calibration_matrix(3, 2) << "," << calibration_matrix(3, 3)
         << "]" << std::endl;
  fCalib.close();
}

int main(int argc, char *argv[]) {
  if (argc != 3) {
    std::cout << "Usage: ./run_lidar2lidar <lidar_file> <calib_file>"
                 "\nexample:\n\t"
                 "./bin/run_lidar2lidar data/0001/lidar_cloud_path.txt "
                 "data/0001/initial_extrinsic.txt"
              << std::endl;
    return 0;
  }
  auto lidar_file = argv[1];
  auto calib_file = argv[2];
  std::map<int32_t, pcl::PointCloud<pcl::PointXYZI>> lidar_points;
  LoadPointCloud(lidar_file, lidar_points);
  std::map<int32_t, InitialExtrinsic> extrinsics;
  LoadCalibFile(calib_file, extrinsics);

  // calibration
  Calibrator calibrator;
  calibrator.LoadCalibrationData(lidar_points, extrinsics);
  auto time_begin = std::chrono::steady_clock::now();
  calibrator.Calibrate();
  auto time_end = std::chrono::steady_clock::now();
  std::cout << "calib cost "
            << std::chrono::duration<double>(time_end - time_begin).count()
            << "s" << std::endl;
  std::map<int32_t, Eigen::Matrix4d> refined_extrinsics =
      calibrator.GetFinalTransformation();
  
  // stitching
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr all_cloud(
      new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::PointXYZI>::Ptr mid_intensity(
      new pcl::PointCloud<pcl::PointXYZI>);
  auto master_iter = lidar_points.find(0);
  pcl::PointCloud<pcl::PointXYZI> master_pc = master_iter->second;
  for (auto src : master_pc.points) {
    int32_t master_id = 0;
    pcl::PointXYZRGB point;
    point.x = src.x;
    point.y = src.y;
    point.z = src.z;
    point.r = color_map[master_id % 7][0];
    point.g = color_map[master_id % 7][1];
    point.b = color_map[master_id % 7][2];
    all_cloud->push_back(point);
  }

  for (auto iter = refined_extrinsics.begin(); iter != refined_extrinsics.end();
       iter++) {
    int32_t slave_id = iter->first;
    Eigen::Matrix4d transform = iter->second;

    auto slave_iter = lidar_points.find(slave_id);
    pcl::PointCloud<pcl::PointXYZI> slave_pc = slave_iter->second;

    pcl::PointCloud<pcl::PointXYZI> trans_cloud;
    pcl::transformPointCloud(slave_pc, trans_cloud, transform);
    for (auto src : trans_cloud.points) {
      pcl::PointXYZRGB point;
      point.x = src.x;
      point.y = src.y;
      point.z = src.z;
      point.r = color_map[slave_id % 7][0];
      point.g = color_map[slave_id % 7][1];
      point.b = color_map[slave_id % 7][2];
      all_cloud->push_back(point);
      mid_intensity->push_back(src);
    }

    saveResult(slave_id, transform);
  }
  all_cloud->height = 1;
  all_cloud->width = all_cloud->points.size();
  std::string path = "stitching.pcd";
  pcl::io::savePCDFileBinary(path, *all_cloud);
  std::string path_intensity = "mid_trans.pcd";
  pcl::io::savePCDFileBinary(path_intensity, *mid_intensity);
  return 0;
}
