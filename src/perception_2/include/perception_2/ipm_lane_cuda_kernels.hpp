#pragma once

#include <cstddef>

#include <cuda_runtime.h>

namespace ipm_lane_detection
{

cudaError_t launch_lane_white_mask_kernel(
  const unsigned char * bev_bgr,
  std::size_t bev_pitch_bytes,
  unsigned char * mask_out,
  std::size_t mask_pitch_bytes,
  int width,
  int height,
  int hsv_s_max,
  int hsv_v_min,
  int bgr_white_min,
  cudaStream_t stream);

}  // namespace ipm_lane_detection
