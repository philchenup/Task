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

// srt3d is a DLL. Mark the methods the examples call so the import library
// contains them. srt3d_EXPORTS is defined only while compiling the DLL.
#ifndef SRT3D_API
#if defined(_WIN32) && defined(SRT3D_SHARED)
#if defined(srt3d_EXPORTS)
#define SRT3D_API __declspec(dllexport)
#else
#define SRT3D_API __declspec(dllimport)
#endif
#else
#define SRT3D_API
#endif
#endif

namespace srt3d {

// Color camera for the Intel RealSense D435 series (D435, D435i, D435f).
class RealSenseCamera : public Camera {
 public:
  SRT3D_API RealSenseCamera(const std::string &name, int width = 1280,
                            int height = 720, int fps = 30,
                            float image_scale = 1.0f);
  SRT3D_API ~RealSenseCamera();
  SRT3D_API bool SetUp() override;

  SRT3D_API void set_image_scale(float image_scale);

  SRT3D_API bool UpdateImage() override;

  SRT3D_API float image_scale() const;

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
