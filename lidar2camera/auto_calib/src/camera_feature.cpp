/*
 * Copyright (C) 2021 by Autonomous Driving Group, Shanghai AI Laboratory
 * Limited. All rights reserved.
 * Yan Guohang <yanguohang@pjlab.org.cn>
 */
#include "camera_feature.hpp"

#include "logging.hpp"
#include <opencv2/core/eigen.hpp>

cv::Mat CameraFeature::undistortion(const std::string &image_path,
                                    const Eigen::Matrix3d &intrinsic,
                                    const cv::Mat &distortion) {
  cv::Mat image = cv::imread(image_path, 1);
  cv::Mat threshold;
  threshold = image;
  cv::Mat K;
  cv::eigen2cv(intrinsic, K);
  cv::Mat map1;
  cv::Mat map2;
  // std::cout << "old intrinsic" << std::endl << format(K, cv::Formatter::FMT_PYTHON) << std::endl;
  // std::cout << "old intrinsic" << std::fixed << std::setprecision(6) << std::endl 
  //           << K.at<double>(0, 0) << " " << K.at<double>(0, 1) << " " << K.at<double>(0, 2) << " " << std::endl
  //           << K.at<double>(1, 0) << " " << K.at<double>(1, 1) << " " << K.at<double>(1, 2) << " " << std::endl
  //           << K.at<double>(2, 0) << " " << K.at<double>(2, 1) << " " << K.at<double>(2, 2) << " " << std::endl
  //           << std::endl;
  cv::initUndistortRectifyMap(K, distortion, cv::Mat::eye(3, 3, CV_32FC1), K,
                              threshold.size(), CV_32FC1, map1, map2);
  cv::remap(threshold, threshold, map1, map2, cv::INTER_LINEAR);
  // std::cout << "new intrinsic" << std::endl << format(K, cv::Formatter::FMT_PYTHON) << std::endl;
  // std::cout << "new intrinsic" << std::fixed << std::setprecision(6) << std::endl 
  //           << K.at<double>(0, 0) << " " << K.at<double>(0, 1) << " " << K.at<double>(0, 2) << " " << std::endl
  //           << K.at<double>(1, 0) << " " << K.at<double>(1, 1) << " " << K.at<double>(1, 2) << " " << std::endl
  //           << K.at<double>(2, 0) << " " << K.at<double>(2, 1) << " " << K.at<double>(2, 2) << " " << std::endl
  //           << std::endl;
  // cv::cv2eigen(K, intrinsic);
  return threshold;
}
