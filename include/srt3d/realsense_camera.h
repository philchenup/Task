// SPDX-License-Identifier: MIT
// Copyright (c) 2021 Manuel Stoiber, German Aerospace Center (DLR)
// RealSense D435 adaptation for SRT3D.

#ifndef OBJECT_TRACKING_INCLUDE_SRT3D_REALSENSE_CAMERA_H_
#define OBJECT_TRACKING_INCLUDE_SRT3D_REALSENSE_CAMERA_H_

#include <srt3d/camera.h>
#include <srt3d/common.h>

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>

#include <string>

namespace srt3d {

// Color camera for the Intel RealSense D435 series (D435, D435i, D435f).
class RealSenseCamera : public Camera {
 public:
  RealSenseCamera(const std::string &name, int width = 1280, int height = 720,
                  int fps = 30, float image_scale = 1.0f);
  ~RealSenseCamera();
  bool SetUp() override;

  void set_image_scale(float image_scale);

  bool UpdateImage() override;

  float image_scale() const;

 private:
  bool StartRealSense();
  void GetIntrinsicsAndDistortionMap();

  rs2::pipeline pipe_;
  rs2::pipeline_profile profile_;
  std::string serial_number_;
  int width_ = 1280;
  int height_ = 720;
  int fps_ = 30;
  float image_scale_ = 1.0f;
  cv::Mat distortion_map_;
  bool initial_set_up_ = false;
};

}  // namespace srt3d

#endif  // OBJECT_TRACKING_INCLUDE_SRT3D_REALSENSE_CAMERA_H_
