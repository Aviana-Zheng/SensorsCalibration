import os
import shutil
import numpy as np
from decimal import *

import cv2

cam_intrinsic_params = [907.8089713790927, 907.5909361666008, 647.2392006047907, 351.9941711725234]
cam_distortion_params = [0.10895611434731392, -0.23788995203439028, 0.0018084570824880234, 0.002988166197660334, 0.0]

root_path = "/home/zy/calibration/SensorsCalibration/camera_intrinsic/calib_verification/data"
for i in range(101, 121):
    src_img = os.path.join(root_path, str(i) + ".png")
    dst_img = os.path.join(root_path, str(i) + "_dis.png")

    img_buf = cv2.imread(src_img)
    img_w = 1280
    img_h = 720
    img_intrinsic = np.array([
        [cam_intrinsic_params[0], 0.0, cam_intrinsic_params[2]],
        [0.0, cam_intrinsic_params[1], cam_intrinsic_params[3]],
        [0.0, 0.0, 1.0]
    ])
    img_distortion = np.array(cam_distortion_params)
    print(img_intrinsic)
    print(img_distortion)
    new_img_intrinsic, _ = cv2.getOptimalNewCameraMatrix(img_intrinsic, img_distortion,
                                        (img_w, img_h), alpha=0.0, newImgSize=(img_w, img_h))
    cv2.imwrite(dst_img, 
                cv2.undistort(img_buf, img_intrinsic, img_distortion,
                                        newCameraMatrix=new_img_intrinsic))