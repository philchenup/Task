// SPDX-License-Identifier: MIT
// Copyright (c) 2021 Manuel Stoiber, German Aerospace Center (DLR)
// RealSense D435 adaptation for SRT3D.

#include <srt3d/realsense_camera.h>

#include <iostream>
#include <utility>
#include <vector>

namespace srt3d {

RealSenseCamera::RealSenseCamera(const std::string &name, int width, int height,
                                 int fps, float image_scale)
    : Camera{name},
      width_{width},
      height_{height},
      fps_{fps},
      image_scale_{image_scale} {}

RealSenseCamera::~RealSenseCamera() {
  if (initial_set_up_) pipe_.stop();
}

bool RealSenseCamera::SetUp() {
  set_up_ = false;
  if (!initial_set_up_)
    if (!StartRealSense()) return false;
  GetIntrinsicsAndDistortionMap();
  SaveMetaDataIfDesired();
  set_up_ = true;
  initial_set_up_ = true;
  return UpdateImage();
}

void RealSenseCamera::set_image_scale(float image_scale) {
  image_scale_ = image_scale;
  set_up_ = false;
}

bool RealSenseCamera::UpdateImage() {
  if (!set_up_) {
    std::cerr << "Set up camera " << name_ << " first" << std::endl;
    return false;
  }

  rs2::frameset frames;
  if (!pipe_.try_wait_for_frames(&frames, 1000)) {
    std::cerr << "RealSense camera " << name_ << " timed out" << std::endl;
    return false;
  }
  rs2::video_frame color = frames.get_color_frame();
  cv::Mat raw{cv::Size{intrinsics_.width, intrinsics_.height}, CV_8UC3,
              const_cast<void *>(color.get_data()), cv::Mat::AUTO_STEP};
  if (distortion_map_.empty())
    raw.copyTo(image_);
  else
    cv::remap(raw, image_, distortion_map_, cv::Mat{}, cv::INTER_NEAREST,
              cv::BORDER_CONSTANT);

  SaveImageIfDesired();
  return true;
}

float RealSenseCamera::image_scale() const { return image_scale_; }

bool RealSenseCamera::StartRealSense() {
  rs2::context context;
  for (auto &&device : context.query_devices()) {
    if (!device.supports(RS2_CAMERA_INFO_NAME) ||
        !device.supports(RS2_CAMERA_INFO_SERIAL_NUMBER))
      continue;
    const std::string product = device.get_info(RS2_CAMERA_INFO_NAME);
    if (product.find("D435") == std::string::npos) continue;
    serial_number_ = device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
    std::cout << "Using RealSense " << product << " (" << serial_number_ << ")"
              << std::endl;
    break;
  }
  if (serial_number_.empty()) {
    std::cerr << "No Intel RealSense D435 series camera was found" << std::endl;
    return false;
  }

  const std::vector<std::pair<int, int>> resolutions{
      {width_, height_}, {1280, 720}, {848, 480}, {640, 480}};
  bool started = false;
  for (const auto &resolution : resolutions) {
    if (resolution.first <= 0 || resolution.second <= 0) continue;
    if (started && resolution.first == width_ && resolution.second == height_)
      continue;
    rs2::config config;
    config.enable_device(serial_number_);
    config.enable_stream(RS2_STREAM_COLOR, resolution.first, resolution.second,
                         RS2_FORMAT_BGR8, fps_);
    try {
      profile_ = pipe_.start(config);
      width_ = resolution.first;
      height_ = resolution.second;
      started = true;
      break;
    } catch (const rs2::error &error) {
      std::cerr << "RealSense " << resolution.first << "x" << resolution.second
                << "@" << fps_ << " failed: " << error.what() << std::endl;
    }
  }
  if (!started) {
    std::cerr << "Could not start a D435 color stream" << std::endl;
    return false;
  }

  constexpr int kNumberImagesDropped = 15;
  for (int i = 0; i < kNumberImagesDropped; ++i) pipe_.wait_for_frames();
  return true;
}

void RealSenseCamera::GetIntrinsicsAndDistortionMap() {
  const rs2_intrinsics param = profile_.get_stream(RS2_STREAM_COLOR)
                                   .as<rs2::video_stream_profile>()
                                   .get_intrinsics();
  intrinsics_.fu = param.fx * image_scale_;
  intrinsics_.fv = param.fy * image_scale_;
  intrinsics_.ppu = param.ppx;
  intrinsics_.ppv = param.ppy;
  intrinsics_.width = param.width;
  intrinsics_.height = param.height;

  const bool has_distortion =
      param.model != RS2_DISTORTION_NONE &&
      (param.coeffs[0] != 0.0f || param.coeffs[1] != 0.0f ||
       param.coeffs[2] != 0.0f || param.coeffs[3] != 0.0f ||
       param.coeffs[4] != 0.0f);
  if (!has_distortion) {
    distortion_map_.release();
    return;
  }

  cv::Mat1f camera_matrix(3, 3);
  camera_matrix << param.fx, 0.0f, param.ppx, 0.0f, param.fy, param.ppy, 0.0f,
      0.0f, 1.0f;
  cv::Mat1f new_camera_matrix(3, 3);
  new_camera_matrix << intrinsics_.fu, 0.0f, intrinsics_.ppu, 0.0f,
      intrinsics_.fv, intrinsics_.ppv, 0.0f, 0.0f, 1.0f;
  cv::Mat1f distortion_coeff(1, 5);
  distortion_coeff << param.coeffs[0], param.coeffs[1], param.coeffs[2],
      param.coeffs[3], param.coeffs[4];
  cv::Mat map1, map2, map3;
  cv::initUndistortRectifyMap(camera_matrix, distortion_coeff, cv::Mat{},
                              new_camera_matrix,
                              cv::Size{intrinsics_.width, intrinsics_.height},
                              CV_32FC1, map1, map2);
  cv::convertMaps(map1, map2, distortion_map_, map3, CV_16SC2, true);
}

}  // namespace srt3d
