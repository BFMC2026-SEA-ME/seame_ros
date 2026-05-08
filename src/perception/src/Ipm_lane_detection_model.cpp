#include <array>
#include <memory>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <yaml-cpp/yaml.h>

using std::placeholders::_1;

namespace
{

constexpr double kPi = 3.14159265358979323846;

}  // namespace

// -----------------------------------------------------------------------------
// Ipm_lane_detector.cpp (C++ IPM lane detection)
//
// Subscriptions:
//  - /d455f/d455f/color/camera_info (sensor_msgs::msg::CameraInfo)
//  - /d455f/d455f/color/image_raw   (sensor_msgs::msg::Image)
//
// Publications:
//  - /lane_points_base (sensor_msgs::msg::PointCloud2)  : lane points in base_link
//  - /debug/bev_image  (sensor_msgs::msg::Image)        : BEV mask overlay debug
//
// Main 기능:
//  - 카메라 intrinsic으로 IPM(원근 변환) homography 계산
//  - BEV 이미지에서 흰색 차선 마스크 추출(HSV + BGR + morph)
//  - 마스크 픽셀을 차량 좌표계 포인트로 샘플링하여 PointCloud2 발행
// -----------------------------------------------------------------------------

// YAML/ROS 파라미터로 읽은 값을 한곳에 모아두는 내부 설정 구조체 , 디폴트 값 설정
struct IpmLaneParams
{
  double lane_width = 0.35;
  double cam_height = 0.27;
  double cam_pitch = 0.3735005;
  double cam_x = -0.032;  // 좌표 오프셋 값 (카메라 중심에서 base_link 까지의 거리)
  double cam_y = 0.0;    // 좌표 오프셋 y (카메라가 차량 중심에서 좌/우 이동 시 조정)

  // IPM 변환과 샘플링 범위 설정
  double x_min = 0.2;
  double x_max = 0.95;
  double y_min = -0.25;
  double y_max = 0.25;

  // bird eye view 이미지 해상도 
  int bev_width = 240;
  int bev_height = 180;

  // 샘플링과 필터링 관련 파라미터
  double x_filter_min = 0.15;
  double x_filter_max = 1.0;
  bool vehicle_mask_enable = false;
  double vehicle_mask_x_min = 0.0;
  double vehicle_mask_x_max = 0.0;
  double vehicle_mask_y_min = 0.0;
  double vehicle_mask_y_max = 0.0;

  // 흰색 차선을 분리하기 위한 threshold 파라미터.
  // hsv_s_max:
  //   HSV의 S(채도) 상한이다. 흰색에 가까울수록 채도가 낮으므로
  //   이 값을 낮추면 색이 섞인 바닥/반사광을 더 강하게 제거한다.
  // hsv_v_min:
  //   HSV의 V(명도) 하한이다. 밝은 픽셀만 통과시키는 역할을 하며
  //   값을 높이면 어두운 바닥 노이즈는 줄지만 실제 차선도 일부 잘릴 수 있다.
  // bgr_white_min:
  //   BGR 각 채널이 이 값 이상인 픽셀만 흰색 후보로 인정한다.
  //   HSV만으로는 남는 밝은 잡광을 한 번 더 걸러내는 보조 threshold다.
  double hsv_s_max = 60.0;
  double hsv_v_min = 200.0;
  int bgr_white_min = 150;

  // 샘플링과 디버그 관련 파라미터
  int downsample_stride = 4;
  int target_points = 200;
  int morph_kernel_size = 3;
  bool polar_nearest_filter = true;
  int polar_num_bins = 120;
  double polar_angle_min_deg = -70.0;
  double polar_angle_max_deg = 70.0;
  // OpenCV 트랙바로 hsv_s_max / hsv_v_min / bgr_white_min과
  // IPM 영역(x_min / x_max / y_min / y_max)을 실시간 조정할지 여부.
  // false면 기존과 동일하게 YAML/ROS 파라미터 값만 사용하고,
  // true면 디버그 창에서 threshold를 바꾸면서 마스크 결과를 바로 보고,
  // 디버그 BEV 이미지를 함께 퍼블리시한다.
  bool trackbar_debug = false;

  // 차선 중심 기반 노이즈 제거 변수
  bool centerline_filter = true;
  double lane_center_margin = 0.05;
  double lane_edge_min = 0.13;
  double lane_edge_max = 0.20;
  bool centerline_require_both = false;
  bool centerline_bootstrap_require_both = true;
  bool centerline_track = true;
  double centerline_track_y_window = 0.12;
  bool centerline_use_lower_half = true;
  int centerline_spatial_window = 1;
  double centerline_max_segment_width = 0.08;
  double centerline_y_proximity_weight = 0.2;
  double centerline_single_side_edge_tolerance = 0.05;
  double centerline_lane_width_tolerance = 0.10;
  double centerline_temporal_alpha = 0.35;
  double centerline_spline_ds = 0.03;
  double centerline_model_ref_x = 0.5;
  double centerline_model_half_window = 0.12;
  int centerline_model_min_points = 6;
  double centerline_max_abs_slope_deg = 25.0;
  double centerline_max_slope_delta_deg = 12.0;
  double centerline_max_ref_y_delta = 0.08;
  double centerline_fit_rms_max = 0.03;
  bool centerline_reuse_previous_on_reject = true;
};

template<typename T>
struct ParamDesc
{
  const char * name;
  T IpmLaneParams::* member;
};

constexpr std::array<ParamDesc<double>, 35> kConfigDoubleParams{{
  {"lane_width", &IpmLaneParams::lane_width},
  {"cam_height", &IpmLaneParams::cam_height},
  {"cam_pitch", &IpmLaneParams::cam_pitch},
  {"cam_x", &IpmLaneParams::cam_x},
  {"cam_y", &IpmLaneParams::cam_y},
  {"x_min", &IpmLaneParams::x_min},
  {"x_max", &IpmLaneParams::x_max},
  {"y_min", &IpmLaneParams::y_min},
  {"y_max", &IpmLaneParams::y_max},
  {"x_filter_min", &IpmLaneParams::x_filter_min},
  {"x_filter_max", &IpmLaneParams::x_filter_max},
  {"vehicle_mask_x_min", &IpmLaneParams::vehicle_mask_x_min},
  {"vehicle_mask_x_max", &IpmLaneParams::vehicle_mask_x_max},
  {"vehicle_mask_y_min", &IpmLaneParams::vehicle_mask_y_min},
  {"vehicle_mask_y_max", &IpmLaneParams::vehicle_mask_y_max},
  {"hsv_s_max", &IpmLaneParams::hsv_s_max},
  {"hsv_v_min", &IpmLaneParams::hsv_v_min},
  {"polar_angle_min_deg", &IpmLaneParams::polar_angle_min_deg},
  {"polar_angle_max_deg", &IpmLaneParams::polar_angle_max_deg},
  {"lane_center_margin", &IpmLaneParams::lane_center_margin},
  {"lane_edge_min", &IpmLaneParams::lane_edge_min},
  {"lane_edge_max", &IpmLaneParams::lane_edge_max},
  {"centerline_track_y_window", &IpmLaneParams::centerline_track_y_window},
  {"centerline_max_segment_width", &IpmLaneParams::centerline_max_segment_width},
  {"centerline_y_proximity_weight", &IpmLaneParams::centerline_y_proximity_weight},
  {"centerline_single_side_edge_tolerance", &IpmLaneParams::centerline_single_side_edge_tolerance},
  {"centerline_lane_width_tolerance", &IpmLaneParams::centerline_lane_width_tolerance},
  {"centerline_temporal_alpha", &IpmLaneParams::centerline_temporal_alpha},
  {"centerline_spline_ds", &IpmLaneParams::centerline_spline_ds},
  {"centerline_model_ref_x", &IpmLaneParams::centerline_model_ref_x},
  {"centerline_model_half_window", &IpmLaneParams::centerline_model_half_window},
  {"centerline_max_abs_slope_deg", &IpmLaneParams::centerline_max_abs_slope_deg},
  {"centerline_max_slope_delta_deg", &IpmLaneParams::centerline_max_slope_delta_deg},
  {"centerline_max_ref_y_delta", &IpmLaneParams::centerline_max_ref_y_delta},
  {"centerline_fit_rms_max", &IpmLaneParams::centerline_fit_rms_max},
}};

constexpr std::array<ParamDesc<int>, 9> kConfigIntParams{{
  {"bev_width", &IpmLaneParams::bev_width},
  {"bev_height", &IpmLaneParams::bev_height},
  {"bgr_white_min", &IpmLaneParams::bgr_white_min},
  {"downsample_stride", &IpmLaneParams::downsample_stride},
  {"target_points", &IpmLaneParams::target_points},
  {"morph_kernel_size", &IpmLaneParams::morph_kernel_size},
  {"polar_num_bins", &IpmLaneParams::polar_num_bins},
  {"centerline_spatial_window", &IpmLaneParams::centerline_spatial_window},
  {"centerline_model_min_points", &IpmLaneParams::centerline_model_min_points},
}};

constexpr std::array<ParamDesc<bool>, 8> kConfigBoolParams{{
  {"polar_nearest_filter", &IpmLaneParams::polar_nearest_filter},
  {"vehicle_mask_enable", &IpmLaneParams::vehicle_mask_enable},
  {"centerline_filter", &IpmLaneParams::centerline_filter},
  {"centerline_require_both", &IpmLaneParams::centerline_require_both},
  {"centerline_bootstrap_require_both", &IpmLaneParams::centerline_bootstrap_require_both},
  {"centerline_track", &IpmLaneParams::centerline_track},
  {"centerline_use_lower_half", &IpmLaneParams::centerline_use_lower_half},
  {"centerline_reuse_previous_on_reject", &IpmLaneParams::centerline_reuse_previous_on_reject},
}};

// 파라미터 조합이 계산 가능한 범위인지 검사 & load 할때 검사해서 이상하면 반영 x 
static bool validate_params(const IpmLaneParams & cfg, std::string & reason)
{
  if (cfg.bev_width <= 0 || cfg.bev_height <= 0) {
    reason = "bev_width and bev_height must be > 0";
    return false;
  }
  if (cfg.x_max <= cfg.x_min) {
    reason = "x_max must be > x_min";
    return false;
  }
  if (cfg.y_max <= cfg.y_min) {
    reason = "y_max must be > y_min";
    return false;
  }
  if (cfg.downsample_stride < 1) {
    reason = "downsample_stride must be >= 1";
    return false;
  }
  if (cfg.target_points < 1) {
    reason = "target_points must be >= 1";
    return false;
  }
  if (cfg.vehicle_mask_enable) {
    if (cfg.vehicle_mask_x_max <= cfg.vehicle_mask_x_min) {
      reason = "vehicle_mask_x_max must be > vehicle_mask_x_min when vehicle_mask_enable is true";
      return false;
    }
    if (cfg.vehicle_mask_y_max <= cfg.vehicle_mask_y_min) {
      reason = "vehicle_mask_y_max must be > vehicle_mask_y_min when vehicle_mask_enable is true";
      return false;
    }
  }
  if (cfg.polar_num_bins < 1) {
    reason = "polar_num_bins must be >= 1";
    return false;
  }
  if (cfg.morph_kernel_size < 1) {
    reason = "morph_kernel_size must be >= 1";
    return false;
  }
  if (cfg.lane_width <= 0.0) {
    reason = "lane_width must be > 0";
    return false;
  }
  if (cfg.lane_center_margin < 0.0) {
    reason = "lane_center_margin must be >= 0";
    return false;
  }
  if (cfg.lane_edge_min < 0.0 || cfg.lane_edge_max < 0.0) {
    reason = "lane_edge_min/max must be >= 0";
    return false;
  }
  if (cfg.lane_edge_max > 0.0 && cfg.lane_edge_max < cfg.lane_edge_min) {
    reason = "lane_edge_max must be >= lane_edge_min";
    return false;
  }
  if (cfg.centerline_track_y_window < 0.0) {
    reason = "centerline_track_y_window must be >= 0";
    return false;
  }
  if (cfg.centerline_max_segment_width < 0.0) {
    reason = "centerline_max_segment_width must be >= 0";
    return false;
  }
  if (cfg.centerline_y_proximity_weight < 0.0) {
    reason = "centerline_y_proximity_weight must be >= 0";
    return false;
  }
  if (cfg.centerline_single_side_edge_tolerance < 0.0) {
    reason = "centerline_single_side_edge_tolerance must be >= 0";
    return false;
  }
  if (cfg.centerline_max_abs_slope_deg < 0.0) {
    reason = "centerline_max_abs_slope_deg must be >= 0";
    return false;
  }
  if (cfg.centerline_spatial_window < 0) {
    reason = "centerline_spatial_window must be >= 0";
    return false;
  }
  if (cfg.centerline_lane_width_tolerance < 0.0) {
    reason = "centerline_lane_width_tolerance must be >= 0";
    return false;
  }
  if (cfg.centerline_temporal_alpha < 0.0 || cfg.centerline_temporal_alpha > 1.0) {
    reason = "centerline_temporal_alpha must be in [0,1]";
    return false;
  }
  if (cfg.centerline_spline_ds <= 0.0) {
    reason = "centerline_spline_ds must be > 0";
    return false;
  }
  if (cfg.centerline_model_half_window <= 0.0) {
    reason = "centerline_model_half_window must be > 0";
    return false;
  }
  if (cfg.centerline_model_min_points < 2) {
    reason = "centerline_model_min_points must be >= 2";
    return false;
  }
  if (cfg.centerline_max_slope_delta_deg < 0.0) {
    reason = "centerline_max_slope_delta_deg must be >= 0";
    return false;
  }
  if (cfg.centerline_max_ref_y_delta < 0.0) {
    reason = "centerline_max_ref_y_delta must be >= 0";
    return false;
  }
  if (cfg.centerline_fit_rms_max < 0.0) {
    reason = "centerline_fit_rms_max must be >= 0";
    return false;
  }
  if (cfg.bgr_white_min < 0 || cfg.bgr_white_min > 255) {
    reason = "bgr_white_min must be in [0,255]";
    return false;
  }
  if (cfg.hsv_s_max < 0.0 || cfg.hsv_s_max > 255.0 ||
      cfg.hsv_v_min < 0.0 || cfg.hsv_v_min > 255.0) {
    reason = "hsv thresholds must be in [0,255]";
    return false;
  }
  if (cfg.polar_angle_max_deg <= cfg.polar_angle_min_deg) {
    reason = "polar_angle_max_deg must be > polar_angle_min_deg";
    return false;
  }
  return true;
}

static bool looks_like_lane_config_node(const YAML::Node & node)
{
  return node && node.IsMap() && (
    node["lane_width"] || node["cam_height"] || node["cam_pitch"] ||
    node["x_min"] || node["y_min"] || node["bev_width"] ||
    node["centerline_filter"]);
}

static YAML::Node find_lane_config_node(const YAML::Node & node)
{
  if (!node || !node.IsMap()) {
    return YAML::Node();
  }
  if (looks_like_lane_config_node(node)) {
    return node;
  }

  constexpr std::array<const char *, 4> preferred_keys{{
    "ros__parameters",
    "ipm_lane_detector",
    "ipm_lane_detection_cpp",
    "/perception",
  }};

  for (const auto * key : preferred_keys) {
    const YAML::Node child = node[key];
    if (!child) {
      continue;
    }
    const YAML::Node found = find_lane_config_node(child);
    if (found) {
      return found;
    }
  }

  for (const auto & entry : node) {
    const YAML::Node found = find_lane_config_node(entry.second);
    if (found) {
      return found;
    }
  }

  return YAML::Node();
}

class IpmGeometry
{
public:
  // 파라미터 변경 시 IPM 범위와 LUT를 다시 계산한다.
  void set_params(const IpmLaneParams & cfg)
  {
    cam_height_ = cfg.cam_height;
    cam_pitch_ = cfg.cam_pitch;
    x_min_ = cfg.x_min;
    x_max_ = cfg.x_max;
    y_min_ = cfg.y_min;
    y_max_ = cfg.y_max;
    bev_width_ = cfg.bev_width;
    bev_height_ = cfg.bev_height;

    update_bev_scale();
    if (camera_ready_) {
      compute_homography();
    }
  }

  // camera_info에서 받은 intrinsic으로 homography를 준비한다.(내부 파라미터)
  bool set_camera(double fx, double fy, double cx, double cy)
  {
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    camera_ready_ = true;
    return compute_homography();
  }

  // BEV 좌표를 빠르게 쓰기 위한 lookup table과 homography를 노출한다.
  // loockup table : bev 이미지 픽셀에 대응하는 월드 좌표 미리 계산한 테이블 
  bool ready() const { return !H_.empty() && !remap_x_.empty() && !remap_y_.empty(); }
  const cv::Mat & homography() const { return H_; }
  // Lut : BEV 이미지의 각 row/col이 실제 차량 좌표의 어느 x,y에 대응하는지 미리 계산해둔 테이블
  const std::vector<float> & lut_x() const { return lut_x_; }
  const std::vector<float> & lut_y() const { return lut_y_; }
  int bev_width() const { return bev_width_; }
  int bev_height() const { return bev_height_; }
  void remap_to_bev(const cv::Mat & src, cv::Mat & dst) const
  {
    if (!ready() || remap_x_.empty() || remap_y_.empty()) {
      dst.release();
      return;
    }

    cv::remap(
      src,
      dst,
      remap_x_,
      remap_y_,
      cv::INTER_LINEAR,
      cv::BORDER_CONSTANT,
      cv::Scalar()
    );
  }

  // base_link 평면 좌표를 BEV 픽셀 좌표로 변환한다.
  bool base_to_bev(double x, double y, int & row, int & col) const
  {
    if (bev_width_ <= 0 || bev_height_ <= 0) {
      return false;
    }
    if (x < x_min_ || x > x_max_ || y < y_min_ || y > y_max_) {
      return false;
    }
    const double row_f =
      (x_max_ - x) / (x_max_ - x_min_) * static_cast<double>(bev_height_ - 1);
    const double col_f =
      (y_max_ - y) / (y_max_ - y_min_) * static_cast<double>(bev_width_ - 1);
    row = static_cast<int>(std::lround(row_f));
    col = static_cast<int>(std::lround(col_f));
    row = std::clamp(row, 0, bev_height_ - 1);
    col = std::clamp(col, 0, bev_width_ - 1);
    return true;
  }

private:
  // 각 BEV row/col이 실제 차량 좌표의 어느 x,y에 대응하는지 LUT를 만든다.
  void update_bev_scale()
  {
    lut_x_.clear();
    lut_y_.clear();

    if (bev_width_ <= 0 || bev_height_ <= 0) {
      return;
    }

    lut_x_.resize(bev_height_);
    lut_y_.resize(bev_width_);

    if (bev_height_ == 1) {
      lut_x_[0] = static_cast<float>(0.5 * (x_min_ + x_max_));
    } else {
      const double scale_x =
        (x_min_ - x_max_) / static_cast<double>(bev_height_ - 1);
      for (int r = 0; r < bev_height_; ++r) {
        lut_x_[r] = static_cast<float>(x_max_ + r * scale_x);
      }
    }

    if (bev_width_ == 1) {
      lut_y_[0] = static_cast<float>(0.5 * (y_min_ + y_max_));
    } else {
      const double scale_y =
        (y_min_ - y_max_) / static_cast<double>(bev_width_ - 1);
      for (int c = 0; c < bev_width_; ++c) {
        lut_y_[c] = static_cast<float>(y_max_ + c * scale_y);
      }
    }
  }

  // 평면 바닥 기준 4점으로 원본 이미지 -> BEV homography(3*3 변환행렬)를 계산한다.
  bool compute_homography()
  {
    if (!camera_ready_ || bev_width_ <= 0 || bev_height_ <= 0) {
      H_.release();
      remap_x_.release();
      remap_y_.release();
      return false;
    }

    std::vector<cv::Point2f> src_pts;
    std::vector<cv::Point2f> dst_pts;

    const std::vector<cv::Point3f> src_ground = {
      {static_cast<float>(x_max_), static_cast<float>(y_max_), 0.0f},
      {static_cast<float>(x_max_), static_cast<float>(y_min_), 0.0f},
      {static_cast<float>(x_min_), static_cast<float>(y_max_), 0.0f},
      {static_cast<float>(x_min_), static_cast<float>(y_min_), 0.0f}
    };

    const double theta = cam_pitch_;
    const double cos_t = std::cos(theta);
    const double sin_t = std::sin(theta);

    for (const auto & p : src_ground) {
      const double dx = p.x;
      const double dy = p.y;
      const double dz = p.z - cam_height_;

      const double rot_x = dx * cos_t - dz * sin_t;
      const double rot_y = dy;
      const double rot_z = dx * sin_t + dz * cos_t;

      const double opt_x = -rot_y;
      const double opt_y = -rot_z;
      const double opt_z = rot_x;

      if (opt_z <= 0.01) {
        H_.release();
        remap_x_.release();
        remap_y_.release();
        return false;
      }

      const double u = fx_ * (opt_x / opt_z) + cx_;
      const double v = fy_ * (opt_y / opt_z) + cy_;
      src_pts.emplace_back(static_cast<float>(u), static_cast<float>(v));
    }

    dst_pts = {
      {0.0f, 0.0f},
      {static_cast<float>(bev_width_ - 1), 0.0f},
      {0.0f, static_cast<float>(bev_height_ - 1)},
      {static_cast<float>(bev_width_ - 1), static_cast<float>(bev_height_ - 1)}
    };

    H_ = cv::getPerspectiveTransform(src_pts, dst_pts);
    if (H_.empty()) {
      remap_x_.release();
      remap_y_.release();
      return false;
    }

    build_remap_maps();
    return !remap_x_.empty() && !remap_y_.empty();
  }

  void build_remap_maps()
  {
    remap_x_.release();
    remap_y_.release();
    if (H_.empty() || bev_width_ <= 0 || bev_height_ <= 0) {
      return;
    }

    const cv::Mat H_inv = H_.inv();
    if (H_inv.empty()) {
      return;
    }

    remap_x_.create(bev_height_, bev_width_, CV_32FC1);
    remap_y_.create(bev_height_, bev_width_, CV_32FC1);

    for (int row = 0; row < bev_height_; ++row) {
      float * map_x_row = remap_x_.ptr<float>(row);
      float * map_y_row = remap_y_.ptr<float>(row);
      for (int col = 0; col < bev_width_; ++col) {
        const double dst_x = static_cast<double>(col);
        const double dst_y = static_cast<double>(row);
        const double w =
          H_inv.at<double>(2, 0) * dst_x +
          H_inv.at<double>(2, 1) * dst_y +
          H_inv.at<double>(2, 2);

        if (std::abs(w) <= 1e-9) {
          map_x_row[col] = -1.0f;
          map_y_row[col] = -1.0f;
          continue;
        }

        map_x_row[col] = static_cast<float>(
          (H_inv.at<double>(0, 0) * dst_x +
          H_inv.at<double>(0, 1) * dst_y +
          H_inv.at<double>(0, 2)) / w);
        map_y_row[col] = static_cast<float>(
          (H_inv.at<double>(1, 0) * dst_x +
          H_inv.at<double>(1, 1) * dst_y +
          H_inv.at<double>(1, 2)) / w);
      }
    }
  }

  double fx_ = 0.0, fy_ = 0.0, cx_ = 0.0, cy_ = 0.0;
  bool camera_ready_ = false;

  double cam_height_ = 0.0;
  double cam_pitch_ = 0.0;
  double x_min_ = 0.0, x_max_ = 0.0, y_min_ = 0.0, y_max_ = 0.0;
  int bev_width_ = 0, bev_height_ = 0;

  std::vector<float> lut_x_;
  std::vector<float> lut_y_;
  cv::Mat H_;
  cv::Mat remap_x_;
  cv::Mat remap_y_;
};

class LaneMaskExtractor
{
public:
  // 색상 임계값과 morphology 커널을 파라미터로 갱신한다.
  void set_params(const IpmLaneParams & cfg)
  {
    hsv_s_max_ = cfg.hsv_s_max;
    hsv_v_min_ = cfg.hsv_v_min;
    bgr_white_min_ = cfg.bgr_white_min;
    kernel_size_ = std::max(1, cfg.morph_kernel_size);
    kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size_, kernel_size_));
  }

  // BEV 이미지에서 흰색 차선 마스크를 추출한다.
  cv::Mat extract(const cv::Mat & bev)
  {
    if (bev.empty()) {
      hsv_.release();
      mask_hsv_.release();
      mask_bgr_.release();
      mask_.release();
      return mask_;
    }

    cv::cvtColor(bev, hsv_, cv::COLOR_BGR2HSV);

    cv::inRange(
      hsv_,
      cv::Scalar(0, 0, hsv_v_min_),
      cv::Scalar(180, hsv_s_max_, 255),
      mask_hsv_
    );

    cv::inRange(
      bev,
      cv::Scalar(bgr_white_min_, bgr_white_min_, bgr_white_min_),
      cv::Scalar(255, 255, 255),
      mask_bgr_
    );

    cv::bitwise_and(mask_hsv_, mask_bgr_, mask_);

    if (!kernel_.empty() && kernel_size_ > 0) {
      cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, kernel_);
    }

    return mask_;
  }

private:
  double hsv_s_max_ = 60.0;
  double hsv_v_min_ = 200.0;
  int bgr_white_min_ = 150;
  int kernel_size_ = 3;
  cv::Mat kernel_;
  cv::Mat hsv_;
  cv::Mat mask_hsv_;
  cv::Mat mask_bgr_;
  cv::Mat mask_;
};

class LanePointSampler
{
public:
  // 샘플링 간격과 중심선 추정 관련 파라미터를 적용한다.
  void set_params(const IpmLaneParams & cfg)
  {
    base_stride_ = std::max(1, cfg.downsample_stride);
    target_points_ = std::max(1, cfg.target_points);
    adaptive_stride_ = base_stride_;
    x_filter_min_ = cfg.x_filter_min;
    x_filter_max_ = cfg.x_filter_max;
    cam_x_ = cfg.cam_x;
    cam_y_ = cfg.cam_y;
    vehicle_mask_enable_ = cfg.vehicle_mask_enable;
    vehicle_mask_x_min_ = cfg.vehicle_mask_x_min;
    vehicle_mask_x_max_ = cfg.vehicle_mask_x_max;
    vehicle_mask_y_min_ = cfg.vehicle_mask_y_min;
    vehicle_mask_y_max_ = cfg.vehicle_mask_y_max;
    polar_nearest_filter_ = cfg.polar_nearest_filter;
    polar_num_bins_ = std::max(1, cfg.polar_num_bins);
    polar_angle_min_rad_ = cfg.polar_angle_min_deg * kPi / 180.0;
    polar_angle_max_rad_ = cfg.polar_angle_max_deg * kPi / 180.0;
    centerline_filter_ = cfg.centerline_filter;
    lane_half_width_ = cfg.lane_width * 0.5;
    double edge_min = cfg.lane_edge_min;
    double edge_max = cfg.lane_edge_max;
    if (edge_max <= 0.0) {
      edge_max = lane_half_width_ + cfg.lane_center_margin;
    }
    if (edge_min <= 0.0) {
      edge_min = std::max(0.0, lane_half_width_ - cfg.lane_center_margin);
    }
    if (edge_max < edge_min) {
      std::swap(edge_min, edge_max);
    }
    lane_edge_min_ = edge_min;
    lane_edge_max_ = edge_max;
    centerline_require_both_ = cfg.centerline_require_both;
    centerline_bootstrap_require_both_ = cfg.centerline_bootstrap_require_both;
    centerline_track_ = cfg.centerline_track;
    centerline_track_y_window_ = cfg.centerline_track_y_window;
    centerline_use_lower_half_ = cfg.centerline_use_lower_half;
    centerline_min_x_ = 0.5 * (cfg.x_min + cfg.x_max);
    centerline_spatial_window_ = std::max(0, cfg.centerline_spatial_window);
    centerline_max_segment_width_ = cfg.centerline_max_segment_width;
    centerline_y_proximity_weight_ = cfg.centerline_y_proximity_weight;
    centerline_single_side_edge_tolerance_ = cfg.centerline_single_side_edge_tolerance;
    centerline_lane_width_tolerance_ = cfg.centerline_lane_width_tolerance;
    centerline_temporal_alpha_ = std::clamp(cfg.centerline_temporal_alpha, 0.0, 1.0);
    centerline_spline_ds_ = cfg.centerline_spline_ds;
    centerline_model_ref_x_ = cfg.centerline_model_ref_x;
    centerline_model_half_window_ = cfg.centerline_model_half_window;
    centerline_model_min_points_ = std::max(2, cfg.centerline_model_min_points);
    centerline_max_abs_slope_rad_ =
      std::max(0.0, cfg.centerline_max_abs_slope_deg) * kPi / 180.0;
    centerline_max_slope_delta_rad_ =
      std::max(0.0, cfg.centerline_max_slope_delta_deg) * kPi / 180.0;
    centerline_max_ref_y_delta_ = cfg.centerline_max_ref_y_delta;
    centerline_fit_rms_max_ = cfg.centerline_fit_rms_max;
    centerline_reuse_previous_on_reject_ = cfg.centerline_reuse_previous_on_reject;
    polar_cache_ready_ = false;
    prev_centerline_.clear();
  }
  // 기존방식 --> vector 사용--> 부하가 큼 
  // std::vector<cv::Point3f> sample(const cv::Mat & mask, const IpmGeometry & geom)
  // {
  //   std::vector<cv::Point3f> points;
  //   if (mask.empty()) {
  //     return points;
  //   }

  //   const auto & lut_x = geom.lut_x();
  //   const auto & lut_y = geom.lut_y();

  //   if (static_cast<int>(lut_x.size()) != mask.rows || static_cast<int>(lut_y.size()) != mask.cols) {
  //     return points;
  //   }

  //   std::vector<cv::Point> nonzero_pts;
  //   cv::findNonZero(mask, nonzero_pts);
  //   if (nonzero_pts.empty()) {
  //     return points;
  //   }

  //   points.reserve(nonzero_pts.size() / std::max(1, adaptive_stride_));
  //   const int stride = std::max(1, adaptive_stride_);
  //   int seen = 0;

  //   for (size_t i = 0; i < nonzero_pts.size(); ++i) {
  //     const int col = nonzero_pts[i].x;
  //     const int row = nonzero_pts[i].y;

  //     const float base_x = lut_x[row] + static_cast<float>(cam_x_);
  //     if (base_x < x_filter_min_ || base_x > x_filter_max_) {
  //       continue;
  //     }

  //     ++seen;
  //     if ((seen - 1) % stride != 0) {
  //       continue;
  //     }

  //     const float real_y = lut_y[col];
  //     points.emplace_back(base_x, real_y, 0.0f);
  //   }

  //   if (seen > 0) {
  //     adaptive_stride_ = std::max(base_stride_, seen / target_points_);
  //     if (adaptive_stride_ < 1) {
  //       adaptive_stride_ = 1;
  //     }
  //   }

  //   return points;
  // }

  // BEV 마스크를 순회하며 차량 좌표계 차선 포인트로 샘플링한다.
  std::vector<cv::Point3f> sample(const cv::Mat & mask, const IpmGeometry & geom)
  {
    std::vector<cv::Point3f> points;
    if (mask.empty()) {
      return points;
    }

    const auto & lut_x = geom.lut_x();
    const auto & lut_y = geom.lut_y();

    if (static_cast<int>(lut_x.size()) != mask.rows || static_cast<int>(lut_y.size()) != mask.cols) {
      return points;
    }

    if (polar_nearest_filter_) {
      ensure_polar_cache(geom);

      struct PolarBin
      {
        bool valid{false};
        float range_sq{0.0f};
        cv::Point3f point;
      };

      std::vector<PolarBin> bins(static_cast<std::size_t>(polar_num_bins_));
      int seen = 0;

      for (int row = 0; row < mask.rows; ++row) {
        const uint8_t * row_ptr = mask.ptr<uint8_t>(row);

        if (row < 0 || row >= static_cast<int>(cached_row_enabled_.size()) || !cached_row_enabled_[row]) {
          continue;
        }
        const float base_x = cached_row_base_x_[static_cast<std::size_t>(row)];
        const std::size_t row_offset = static_cast<std::size_t>(row) * static_cast<std::size_t>(mask.cols);

        for (int col = 0; col < mask.cols; ++col) {
          if (row_ptr[col] == 0) {
            continue;
          }

          const std::size_t cache_idx = row_offset + static_cast<std::size_t>(col);
          const int bin_idx = polar_bin_indices_[cache_idx];
          if (bin_idx < 0) {
            continue;
          }

          const float base_y = cached_col_base_y_[static_cast<std::size_t>(col)];
          if (is_vehicle_masked(base_x, base_y)) {
            continue;
          }

          ++seen;
          const float range_sq = polar_range_sq_[cache_idx];
          auto & bin = bins[static_cast<std::size_t>(bin_idx)];
          if (!bin.valid || range_sq < bin.range_sq) {
            bin.valid = true;
            bin.range_sq = range_sq;
            bin.point = cv::Point3f(base_x, base_y, 0.0f);
          }
        }
      }

      points.reserve(static_cast<std::size_t>(polar_num_bins_));
      for (const auto & bin : bins) {
        if (bin.valid) {
          points.push_back(bin.point);
        }
      }

      std::sort(
        points.begin(), points.end(),
        [](const cv::Point3f & a, const cv::Point3f & b) {
          if (a.x == b.x) {
            return a.y < b.y;
          }
          return a.x < b.x;
        });

      if (seen > 0) {
        adaptive_stride_ = std::max(1, static_cast<int>(points.size() / std::max(1, target_points_)));
      }
      return points;
    }

    const int stride = std::max(1, adaptive_stride_);
    int seen = 0;
    points.reserve((mask.rows * mask.cols) / std::max(8, stride * 8));

    for (int row = 0; row < mask.rows; ++row) {
      const uint8_t * row_ptr = mask.ptr<uint8_t>(row);

      const float base_x = lut_x[row] + static_cast<float>(cam_x_);
      if (base_x < x_filter_min_ || base_x > x_filter_max_) {
        continue;
      }

      for (int col = 0; col < mask.cols; ++col) {
        if (row_ptr[col] == 0) {
          continue;
        }

        const float base_y = lut_y[col] + static_cast<float>(cam_y_);
        if (is_vehicle_masked(base_x, base_y)) {
          continue;
        }

        ++seen;
        if ((seen - 1) % stride != 0) {
          continue;
        }

        points.emplace_back(base_x, base_y, 0.0f);
      }
    }

    if (seen > 0) {
      adaptive_stride_ = std::max(base_stride_, seen / target_points_);
      adaptive_stride_ = std::max(1, adaptive_stride_);
    }

    return points;
  }

  // 필터링된 lane point 집합에서 중심선을 추정한다.
  std::vector<cv::Point3f> centerline_points(
    const std::vector<cv::Point3f> & filtered_points,
    const IpmGeometry & geom)
  {
    if (!centerline_filter_) {
      prev_centerline_.clear();
      return {};
    }

    if (filtered_points.empty()) {
      if (centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      prev_centerline_.clear();
      return {};
    }

    std::vector<cv::Point3f> points;
    points.reserve(filtered_points.size());
    for (const auto & pt : filtered_points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
        continue;
      }
      if (centerline_use_lower_half_ && pt.x > centerline_min_x_) {
        continue;
      }
      points.push_back(pt);
    }

    if (points.empty()) {
      if (centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      prev_centerline_.clear();
      return {};
    }

    std::sort(
      points.begin(), points.end(),
      [](const cv::Point3f & a, const cv::Point3f & b) {
        if (a.x == b.x) {
          return a.y < b.y;
        }
        return a.x < b.x;
      });

    const double side_prior_min_abs_y =
      std::max(0.0, lane_edge_min_ - centerline_single_side_edge_tolerance_);
    const double side_prior_max_abs_y =
      std::max(side_prior_min_abs_y, lane_edge_max_ + centerline_single_side_edge_tolerance_);
    const double single_side_center_limit =
      lane_half_width_ + centerline_lane_width_tolerance_;
    const int side_evidence_min_points = std::max(3, centerline_model_min_points_ / 2);

    int left_edge_like_points = 0;
    int right_edge_like_points = 0;
    for (const auto & pt : points) {
      if (static_cast<double>(pt.y) >= side_prior_min_abs_y) {
        ++left_edge_like_points;
      }
      if (static_cast<double>(pt.y) <= -side_prior_min_abs_y) {
        ++right_edge_like_points;
      }
    }

    const bool clear_single_side_evidence =
      (left_edge_like_points >= side_evidence_min_points &&
       right_edge_like_points < side_evidence_min_points) ||
      (right_edge_like_points >= side_evidence_min_points &&
       left_edge_like_points < side_evidence_min_points);

    struct EdgeCandidate
    {
      bool valid = false;
      double y = 0.0;
      double edge_err = std::numeric_limits<double>::infinity();
      double score = std::numeric_limits<double>::infinity();
    };

    const auto prev_model = fit_centerline_model(prev_centerline_);
    const bool has_prev_model = prev_model.valid;
    const auto & lut_x = geom.lut_x();
    double slice_dx = 0.03;
    if (lut_x.size() >= 2) {
      const double row_dx = std::abs(static_cast<double>(lut_x[1] - lut_x[0]));
      if (row_dx > 1e-6) {
        slice_dx = std::max(slice_dx, row_dx * 6.0);
      }
    }
    const double x_span = std::max(0.05, static_cast<double>(points.back().x - points.front().x));
    slice_dx = std::max(slice_dx, x_span / 24.0);
    const double slice_half_window = 0.5 * slice_dx + 1e-6;
    const double candidate_edge_gate =
      std::max(centerline_lane_width_tolerance_, centerline_single_side_edge_tolerance_ * 2.0);
    const double cluster_gap_y =
      std::clamp(std::max(0.01, 0.35 * centerline_max_segment_width_), 0.01, 0.05);
    const double split_break_y =
      std::max(0.04, 0.75 * centerline_track_y_window_);

    std::vector<cv::Point3f> centers;
    centers.reserve(32);
    int both_side_centers = 0;
    int single_side_centers = 0;

    bool has_prev_center = false;
    bool has_prev_left = false;
    bool has_prev_right = false;
    double prev_center_y = 0.0;
    double prev_left_y = 0.0;
    double prev_right_y = 0.0;
    bool had_side_conflict = false;

    struct SliceCluster
    {
      double y = 0.0;
      double y_min = 0.0;
      double y_max = 0.0;
      double width = 0.0;
      int count = 0;
    };

    const auto edge_matches_side_prior =
      [&](bool want_left, double edge_y) {
        if (!std::isfinite(edge_y)) {
          return false;
        }
        if (want_left) {
          if (edge_y <= 0.0) {
            return false;
          }
        } else if (edge_y >= 0.0) {
          return false;
        }

        const double abs_y = std::abs(edge_y);
        return abs_y >= side_prior_min_abs_y && abs_y <= side_prior_max_abs_y;
      };

    std::size_t begin = 0;
    std::size_t end = 0;
    for (double x_bin = static_cast<double>(points.front().x);
         x_bin <= static_cast<double>(points.back().x) + 0.5 * slice_dx;
         x_bin += slice_dx)
    {
      while (begin < points.size() &&
             static_cast<double>(points[begin].x) < x_bin - slice_half_window) {
        ++begin;
      }
      if (end < begin) {
        end = begin;
      }
      while (end < points.size() &&
             static_cast<double>(points[end].x) <= x_bin + slice_half_window) {
        ++end;
      }
      if (end <= begin) {
        continue;
      }

      double x_mean = 0.0;
      for (std::size_t i = begin; i < end; ++i) {
        x_mean += static_cast<double>(points[i].x);
      }
      x_mean /= static_cast<double>(end - begin);

      std::vector<double> slice_y;
      slice_y.reserve(end - begin);
      for (std::size_t i = begin; i < end; ++i) {
        slice_y.push_back(static_cast<double>(points[i].y));
      }
      std::sort(slice_y.begin(), slice_y.end());

      std::vector<SliceCluster> clusters;
      clusters.reserve(slice_y.size());
      auto append_cluster =
        [&](std::size_t cbegin, std::size_t cend) {
          if (cbegin >= cend) {
            return;
          }
          const double y_min = slice_y[cbegin];
          const double y_max = slice_y[cend - 1];
          const double width = y_max - y_min;
          if (centerline_max_segment_width_ > 1e-6 &&
              width > centerline_max_segment_width_) {
            return;
          }

          const std::size_t mid = cbegin + (cend - cbegin) / 2;
          SliceCluster cluster;
          cluster.y = slice_y[mid];
          cluster.y_min = y_min;
          cluster.y_max = y_max;
          cluster.width = width;
          cluster.count = static_cast<int>(cend - cbegin);
          clusters.push_back(cluster);
        };

      std::size_t cluster_begin = 0;
      for (std::size_t i = 1; i <= slice_y.size(); ++i) {
        const bool boundary =
          (i == slice_y.size()) ||
          ((slice_y[i] - slice_y[i - 1]) > cluster_gap_y);
        if (boundary) {
          append_cluster(cluster_begin, i);
          cluster_begin = i;
        }
      }

      if (clusters.empty()) {
        continue;
      }

      const double model_center_y =
        has_prev_model ? predict_centerline_y(prev_model, x_mean) : 0.0;
      const double expected_center_y =
        has_prev_center ? prev_center_y : model_center_y;
      const double expected_left_y = expected_center_y + lane_half_width_;
      const double expected_right_y = expected_center_y - lane_half_width_;

      const auto select_candidate =
        [&](bool want_left, double expected_edge_y, bool prefer_prev_edge, double prev_edge_y) {
          EdgeCandidate best;
          for (int attempt = 0; attempt < 2; ++attempt) {
            const double side_margin = (attempt == 0) ? 0.02 : lane_half_width_;
            const double gate =
              candidate_edge_gate + ((attempt == 0) ? 0.0 : centerline_track_y_window_);
            for (const auto & cluster : clusters) {
              const double py = cluster.y;
              if (want_left) {
                if (py <= 0.0) {
                  continue;
                }
              } else if (py >= 0.0) {
                continue;
              }
              if (want_left) {
                if (py < expected_center_y - side_margin) {
                  continue;
                }
              } else {
                if (py > expected_center_y + side_margin) {
                  continue;
                }
              }

              const double edge_err = std::abs(py - expected_edge_y);
              if (edge_err > gate) {
                continue;
              }

              const double continuity_err =
                prefer_prev_edge ? std::abs(py - prev_edge_y) : 0.0;
              const double outer_y_penalty =
                centerline_y_proximity_weight_ *
                std::max(0.0, std::abs(py - expected_center_y) - lane_half_width_);
              const double width_penalty = 0.35 * cluster.width;
              const double sparse_penalty = cluster.count <= 1 ? 0.01 : 0.0;
              const double score =
                edge_err + 0.5 * continuity_err + outer_y_penalty +
                width_penalty + sparse_penalty;
              if (score < best.score) {
                best.valid = true;
                best.y = py;
                best.edge_err = edge_err;
                best.score = score;
              }
            }
            if (best.valid) {
              break;
            }
          }
          return best;
        };

      const EdgeCandidate left = select_candidate(
        true, expected_left_y, has_prev_left, prev_left_y);
      const EdgeCandidate right = select_candidate(
        false, expected_right_y, has_prev_right, prev_right_y);

      bool accepted = false;
      bool used_single_side = false;
      bool used_both_sides = false;
      double center_y = expected_center_y;

      if (left.valid && right.valid) {
        const double lane_width = left.y - right.y;
        if (std::abs(lane_width - (2.0 * lane_half_width_)) <= centerline_lane_width_tolerance_) {
          center_y = 0.5 * (left.y + right.y);
          accepted = true;
          used_both_sides = true;
        }
      }

      const bool allow_single_side =
        !centerline_require_both_ &&
        (has_prev_center || has_prev_model || !centerline_bootstrap_require_both_);
      if (!accepted && allow_single_side) {
        const double single_side_gate =
          std::max(centerline_single_side_edge_tolerance_, centerline_track_y_window_);
        if (left.valid && left.edge_err <= single_side_gate) {
          const double inferred_center_y = left.y - lane_half_width_;
          if (edge_matches_side_prior(true, left.y) &&
              std::abs(inferred_center_y) <= single_side_center_limit)
          {
            center_y = inferred_center_y;
            accepted = true;
            used_single_side = true;
          } else {
            had_side_conflict = true;
          }
        }
        if (!accepted && right.valid && right.edge_err <= single_side_gate) {
          const double inferred_center_y = right.y + lane_half_width_;
          if (edge_matches_side_prior(false, right.y) &&
              std::abs(inferred_center_y) <= single_side_center_limit)
          {
            center_y = inferred_center_y;
            accepted = true;
            used_single_side = true;
          } else {
            had_side_conflict = true;
          }
        }
      }

      if (!accepted) {
        continue;
      }

      if (centerline_track_ && (has_prev_center || has_prev_model)) {
        const double track_ref_y = has_prev_center ? prev_center_y : model_center_y;
        const double delta_y = center_y - track_ref_y;
        if (std::abs(delta_y) > centerline_track_y_window_) {
          if (used_single_side) {
            center_y = track_ref_y +
              std::copysign(centerline_track_y_window_, delta_y);
          } else if (!used_both_sides && has_prev_model) {
            center_y = track_ref_y +
              std::copysign(centerline_track_y_window_, delta_y);
          } else if (!used_both_sides) {
            continue;
          }
        }
      }

      if (centers.size() >= 2) {
        const auto & prev1 = centers[centers.size() - 1];
        const auto & prev2 = centers[centers.size() - 2];
        const double dx_prev = static_cast<double>(prev1.x - prev2.x);
        const double dx_cur = x_mean - static_cast<double>(prev1.x);
        if (dx_prev > 1e-4 && dx_cur > 0.0) {
          const double local_slope =
            static_cast<double>(prev1.y - prev2.y) / dx_prev;
          const double predicted_center_y =
            static_cast<double>(prev1.y) + local_slope * dx_cur;
          if (std::abs(center_y - predicted_center_y) > split_break_y) {
            break;
          }
        }
      }

      centers.emplace_back(static_cast<float>(x_mean), static_cast<float>(center_y), 0.0f);
      if (used_single_side) {
        ++single_side_centers;
      } else {
        ++both_side_centers;
      }
      prev_center_y = center_y;
      has_prev_center = true;

      if (left.valid) {
        prev_left_y = left.y;
        has_prev_left = true;
      }
      if (right.valid) {
        prev_right_y = right.y;
        has_prev_right = true;
      }
    }

    if (centers.empty()) {
      if (clear_single_side_evidence || had_side_conflict) {
        prev_centerline_.clear();
        return {};
      }
      if (centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      prev_centerline_.clear();
      return {};
    }

    auto geometry_pruned = prune_by_local_geometry(centers);
    if (geometry_pruned.empty()) {
      if (centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      prev_centerline_.clear();
      return {};
    }

    const bool strong_current_measurement =
      both_side_centers >= std::max(3, single_side_centers);
    auto smoothed = smooth_spatially(geometry_pruned);
    auto spline_smoothed = smooth_with_spline(smoothed);
    spline_smoothed = prune_by_local_geometry(spline_smoothed);
    if (spline_smoothed.empty()) {
      if (centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      prev_centerline_.clear();
      return {};
    }
    const bool allow_reuse_previous =
      !clear_single_side_evidence && !had_side_conflict;
    auto gated = strong_current_measurement
      ? spline_smoothed
      : gate_with_previous_model(spline_smoothed, allow_reuse_previous);
    const double temporal_alpha = strong_current_measurement
      ? std::max(centerline_temporal_alpha_, 0.75)
      : centerline_temporal_alpha_;
    return smooth_temporally(gated, temporal_alpha);
  }

private:
  struct CenterlineModel
  {
    bool valid = false;
    double slope = 0.0;
    double intercept = 0.0;
    double y_ref = 0.0;
    double fit_rms = std::numeric_limits<double>::infinity();
  };

  std::vector<cv::Point3f> smooth_with_spline(const std::vector<cv::Point3f> & centers) const
  {
    if (centers.size() < 3 || centerline_spline_ds_ <= 1e-4) {
      return centers;
    }

    std::vector<cv::Point3f> unique;
    unique.reserve(centers.size());
    for (const auto & pt : centers) {
      if (!unique.empty() && std::abs(static_cast<double>(pt.x - unique.back().x)) < 1e-4) {
        unique.back().y = 0.5f * (unique.back().y + pt.y);
      } else {
        unique.push_back(pt);
      }
    }
    if (unique.size() < 3) {
      return unique;
    }

    const std::size_t n = unique.size();
    std::vector<double> slopes(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
      double sec_prev = 0.0;
      double sec_next = 0.0;
      if (i == 0) {
        const double dx = static_cast<double>(unique[1].x - unique[0].x);
        sec_next = (std::abs(dx) > 1e-6)
          ? static_cast<double>(unique[1].y - unique[0].y) / dx
          : 0.0;
        slopes[i] = sec_next;
      } else if (i + 1 == n) {
        const double dx = static_cast<double>(unique[n - 1].x - unique[n - 2].x);
        sec_prev = (std::abs(dx) > 1e-6)
          ? static_cast<double>(unique[n - 1].y - unique[n - 2].y) / dx
          : 0.0;
        slopes[i] = sec_prev;
      } else {
        const double dx_prev = static_cast<double>(unique[i].x - unique[i - 1].x);
        const double dx_next = static_cast<double>(unique[i + 1].x - unique[i].x);
        sec_prev = (std::abs(dx_prev) > 1e-6)
          ? static_cast<double>(unique[i].y - unique[i - 1].y) / dx_prev
          : 0.0;
        sec_next = (std::abs(dx_next) > 1e-6)
          ? static_cast<double>(unique[i + 1].y - unique[i].y) / dx_next
          : 0.0;
        const double dx = static_cast<double>(unique[i + 1].x - unique[i - 1].x);
        slopes[i] = (std::abs(dx) > 1e-6)
          ? static_cast<double>(unique[i + 1].y - unique[i - 1].y) / dx
          : 0.0;
      }

      const double ref = std::max(std::abs(sec_prev), std::abs(sec_next));
      if (ref > 1e-6) {
        const double slope_limit = 1.5 * ref + 0.25;
        slopes[i] = std::clamp(slopes[i], -slope_limit, slope_limit);
      }
    }

    std::vector<cv::Point3f> spline;
    spline.reserve(unique.size() * 2);
    spline.push_back(unique.front());

    for (std::size_t i = 0; i + 1 < n; ++i) {
      const double x0 = static_cast<double>(unique[i].x);
      const double y0 = static_cast<double>(unique[i].y);
      const double x1 = static_cast<double>(unique[i + 1].x);
      const double y1 = static_cast<double>(unique[i + 1].y);
      const double dx = x1 - x0;
      if (dx <= 1e-6) {
        continue;
      }

      const int steps = std::max(1, static_cast<int>(std::ceil(dx / centerline_spline_ds_)));
      for (int step = 1; step <= steps; ++step) {
        const double t = static_cast<double>(step) / static_cast<double>(steps);
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        const double h10 = t3 - 2.0 * t2 + t;
        const double h01 = -2.0 * t3 + 3.0 * t2;
        const double h11 = t3 - t2;
        const double x = x0 + t * dx;
        const double y =
          h00 * y0 +
          h10 * dx * slopes[i] +
          h01 * y1 +
          h11 * dx * slopes[i + 1];
        const double overshoot_margin = 0.01 + 0.25 * std::abs(y1 - y0);
        const double y_min = std::min(y0, y1) - overshoot_margin;
        const double y_max = std::max(y0, y1) + overshoot_margin;
        spline.emplace_back(
          static_cast<float>(x),
          static_cast<float>(std::clamp(y, y_min, y_max)),
          0.0f);
      }
    }

    return spline;
  }

  CenterlineModel fit_centerline_model(const std::vector<cv::Point3f> & centers) const
  {
    CenterlineModel model;
    if (static_cast<int>(centers.size()) < 2) {
      return model;
    }

    std::vector<cv::Point3f> local;
    local.reserve(centers.size());
    for (const auto & pt : centers) {
      if (std::abs(static_cast<double>(pt.x) - centerline_model_ref_x_) <= centerline_model_half_window_) {
        local.push_back(pt);
      }
    }
    if (static_cast<int>(local.size()) < centerline_model_min_points_) {
      std::vector<cv::Point3f> sorted = centers;
      std::sort(
        sorted.begin(), sorted.end(),
        [&](const cv::Point3f & a, const cv::Point3f & b) {
          return std::abs(static_cast<double>(a.x) - centerline_model_ref_x_) <
                 std::abs(static_cast<double>(b.x) - centerline_model_ref_x_);
        });
      const std::size_t keep = std::min(
        sorted.size(), static_cast<std::size_t>(std::max(2, centerline_model_min_points_)));
      local.assign(
        sorted.begin(),
        sorted.begin() + static_cast<std::vector<cv::Point3f>::difference_type>(keep));
      std::sort(
        local.begin(), local.end(),
        [](const cv::Point3f & a, const cv::Point3f & b) {
          return a.x < b.x;
        });
    }
    if (static_cast<int>(local.size()) < 2) {
      return model;
    }

    double sx = 0.0;
    double sy = 0.0;
    double sxx = 0.0;
    double sxy = 0.0;
    for (const auto & pt : local) {
      const double x = static_cast<double>(pt.x);
      const double y = static_cast<double>(pt.y);
      sx += x;
      sy += y;
      sxx += x * x;
      sxy += x * y;
    }

    const double n = static_cast<double>(local.size());
    const double denom = n * sxx - sx * sx;
    if (std::abs(denom) < 1e-6) {
      return model;
    }

    const double slope = (n * sxy - sx * sy) / denom;
    const double intercept = (sy - slope * sx) / n;

    double rss = 0.0;
    for (const auto & pt : local) {
      const double y_fit = slope * static_cast<double>(pt.x) + intercept;
      const double err = static_cast<double>(pt.y) - y_fit;
      rss += err * err;
    }

    model.valid = true;
    model.slope = slope;
    model.intercept = intercept;
    model.y_ref = slope * centerline_model_ref_x_ + intercept;
    model.fit_rms = std::sqrt(rss / n);
    return model;
  }

  std::vector<cv::Point3f> prune_by_local_geometry(
    const std::vector<cv::Point3f> & centers) const
  {
    if (centers.size() < 2) {
      return centers;
    }

    std::vector<cv::Point3f> pruned;
    pruned.reserve(centers.size());
    pruned.push_back(centers.front());

    bool prev_heading_valid = false;
    double prev_heading = 0.0;

    for (std::size_t i = 1; i < centers.size(); ++i) {
      const auto & prev = pruned.back();
      const auto & cur = centers[i];
      const double dx = static_cast<double>(cur.x - prev.x);
      const double dy = static_cast<double>(cur.y - prev.y);
      if (dx <= 1e-4) {
        break;
      }

      const double heading = std::atan2(dy, dx);
      if (std::abs(heading) > centerline_max_abs_slope_rad_) {
        break;
      }

      if (prev_heading_valid) {
        const double heading_delta =
          std::abs(std::atan2(
            std::sin(heading - prev_heading),
            std::cos(heading - prev_heading)));
        if (heading_delta > centerline_max_slope_delta_rad_) {
          break;
        }
      }

      pruned.push_back(cur);
      prev_heading = heading;
      prev_heading_valid = true;
    }

    if (pruned.size() < 2) {
      return {};
    }
    return pruned;
  }

  double predict_centerline_y(const CenterlineModel & model, double x) const
  {
    return model.slope * x + model.intercept;
  }

  std::vector<cv::Point3f> gate_with_previous_model(
    const std::vector<cv::Point3f> & centers,
    bool allow_reuse_previous) const
  {
    if (centers.empty()) {
      return centers;
    }

    const auto current_model = fit_centerline_model(centers);
    if (!current_model.valid || current_model.fit_rms > centerline_fit_rms_max_) {
      if (allow_reuse_previous && centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      return {};
    }

    const double cur_angle = std::atan(current_model.slope);
    if (std::abs(cur_angle) > centerline_max_abs_slope_rad_) {
      if (allow_reuse_previous && centerline_reuse_previous_on_reject_ && !prev_centerline_.empty()) {
        return prev_centerline_;
      }
      return {};
    }

    if (prev_centerline_.empty()) {
      return centers;
    }

    const auto prev_model = fit_centerline_model(prev_centerline_);
    if (!prev_model.valid) {
      return centers;
    }

    const double prev_angle = std::atan(prev_model.slope);
    const double slope_delta = std::abs(cur_angle - prev_angle);
    const double ref_y_delta = std::abs(current_model.y_ref - prev_model.y_ref);

    if (slope_delta > centerline_max_slope_delta_rad_ ||
        ref_y_delta > centerline_max_ref_y_delta_) {
      if (allow_reuse_previous && centerline_reuse_previous_on_reject_) {
        return prev_centerline_;
      }
      return {};
    }

    return centers;
  }

  std::vector<cv::Point3f> smooth_spatially(const std::vector<cv::Point3f> & centers) const
  {
    if (centerline_spatial_window_ <= 0 || centers.size() < 3) {
      return centers;
    }

    std::vector<cv::Point3f> smoothed = centers;
    const int n = static_cast<int>(centers.size());
    for (int i = 0; i < n; ++i) {
      const int begin = std::max(0, i - centerline_spatial_window_);
      const int end = std::min(n - 1, i + centerline_spatial_window_);
      float sum_y = 0.0f;
      int count = 0;
      for (int j = begin; j <= end; ++j) {
        sum_y += centers[static_cast<std::size_t>(j)].y;
        ++count;
      }
      smoothed[static_cast<std::size_t>(i)].y = sum_y / static_cast<float>(count);
    }
    return smoothed;
  }

  std::vector<cv::Point3f> smooth_temporally(
    const std::vector<cv::Point3f> & centers,
    double temporal_alpha)
  {
    if (centers.empty()) {
      prev_centerline_.clear();
      return centers;
    }

    const double alpha = std::clamp(temporal_alpha, 0.0, 1.0);
    if (prev_centerline_.empty() || alpha >= 1.0) {
      prev_centerline_ = centers;
      return centers;
    }

    std::vector<cv::Point3f> smoothed = centers;
    std::size_t prev_idx = 0;
    double max_dx = 0.05;
    if (centers.size() >= 2) {
      const double row_dx = std::abs(static_cast<double>(centers[1].x - centers[0].x));
      if (row_dx > 1e-6) {
        max_dx = std::max(max_dx, row_dx * 2.5);
      }
    }

    for (std::size_t i = 0; i < smoothed.size(); ++i) {
      const auto & cur = centers[i];
      while (prev_idx + 1 < prev_centerline_.size()) {
        const double dx_cur = std::abs(static_cast<double>(prev_centerline_[prev_idx].x - cur.x));
        const double dx_next = std::abs(static_cast<double>(prev_centerline_[prev_idx + 1].x - cur.x));
        if (dx_next <= dx_cur) {
          ++prev_idx;
        } else {
          break;
        }
      }

      const auto & prev = prev_centerline_[prev_idx];
      if (std::abs(static_cast<double>(prev.x - cur.x)) > max_dx) {
        continue;
      }

      const float alpha_f = static_cast<float>(alpha);
      smoothed[i].x = (1.0f - alpha_f) * prev.x + alpha_f * cur.x;
      smoothed[i].y = (1.0f - alpha_f) * prev.y + alpha_f * cur.y;
    }

    prev_centerline_ = smoothed;
    return smoothed;
  }

  bool is_vehicle_masked(float x, float y) const
  {
    if (!vehicle_mask_enable_) {
      return false;
    }
    return
      x >= static_cast<float>(vehicle_mask_x_min_) &&
      x <= static_cast<float>(vehicle_mask_x_max_) &&
      y >= static_cast<float>(vehicle_mask_y_min_) &&
      y <= static_cast<float>(vehicle_mask_y_max_);
  }

  void ensure_polar_cache(const IpmGeometry & geom)
  {
    const auto & lut_x = geom.lut_x();
    const auto & lut_y = geom.lut_y();
    const std::size_t rows = lut_x.size();
    const std::size_t cols = lut_y.size();

    if (rows == 0 || cols == 0) {
      polar_cache_ready_ = false;
      cached_row_base_x_.clear();
      cached_row_enabled_.clear();
      cached_col_base_y_.clear();
      polar_bin_indices_.clear();
      polar_range_sq_.clear();
      return;
    }

    const float row_first = lut_x.front() + static_cast<float>(cam_x_);
    const float row_last = lut_x.back() + static_cast<float>(cam_x_);
    const float col_first = lut_y.front() + static_cast<float>(cam_y_);
    const float col_last = lut_y.back() + static_cast<float>(cam_y_);

    const bool cache_matches =
      polar_cache_ready_ &&
      cached_rows_ == rows &&
      cached_cols_ == cols &&
      cached_polar_num_bins_ == polar_num_bins_ &&
      std::abs(cached_polar_angle_min_rad_ - polar_angle_min_rad_) <= 1e-9 &&
      std::abs(cached_polar_angle_max_rad_ - polar_angle_max_rad_) <= 1e-9 &&
      std::abs(cached_x_filter_min_ - x_filter_min_) <= 1e-9 &&
      std::abs(cached_x_filter_max_ - x_filter_max_) <= 1e-9 &&
      !cached_row_base_x_.empty() &&
      !cached_col_base_y_.empty() &&
      std::abs(static_cast<double>(cached_row_base_x_.front() - row_first)) <= 1e-6 &&
      std::abs(static_cast<double>(cached_row_base_x_.back() - row_last)) <= 1e-6 &&
      std::abs(static_cast<double>(cached_col_base_y_.front() - col_first)) <= 1e-6 &&
      std::abs(static_cast<double>(cached_col_base_y_.back() - col_last)) <= 1e-6;
    if (cache_matches) {
      return;
    }

    cached_rows_ = rows;
    cached_cols_ = cols;
    cached_polar_num_bins_ = polar_num_bins_;
    cached_polar_angle_min_rad_ = polar_angle_min_rad_;
    cached_polar_angle_max_rad_ = polar_angle_max_rad_;
    cached_x_filter_min_ = x_filter_min_;
    cached_x_filter_max_ = x_filter_max_;

    cached_row_base_x_.resize(rows);
    cached_row_enabled_.resize(rows);
    for (std::size_t row = 0; row < rows; ++row) {
      const float base_x = lut_x[row] + static_cast<float>(cam_x_);
      cached_row_base_x_[row] = base_x;
      cached_row_enabled_[row] = (base_x >= x_filter_min_ && base_x <= x_filter_max_) ? 1 : 0;
    }

    cached_col_base_y_.resize(cols);
    for (std::size_t col = 0; col < cols; ++col) {
      cached_col_base_y_[col] = lut_y[col] + static_cast<float>(cam_y_);
    }

    const std::size_t total = rows * cols;
    polar_bin_indices_.assign(total, -1);
    polar_range_sq_.resize(total);

    const double angle_span = std::max(1e-6, polar_angle_max_rad_ - polar_angle_min_rad_);
    for (std::size_t row = 0; row < rows; ++row) {
      const float base_x = cached_row_base_x_[row];
      const std::size_t row_offset = row * cols;
      for (std::size_t col = 0; col < cols; ++col) {
        const float base_y = cached_col_base_y_[col];
        const std::size_t idx = row_offset + col;
        polar_range_sq_[idx] = base_x * base_x + base_y * base_y;

        const double theta = std::atan2(static_cast<double>(base_y), static_cast<double>(base_x));
        if (theta < polar_angle_min_rad_ || theta > polar_angle_max_rad_) {
          continue;
        }

        int bin_idx = static_cast<int>(
          (theta - polar_angle_min_rad_) / angle_span * static_cast<double>(polar_num_bins_));
        polar_bin_indices_[idx] = std::clamp(bin_idx, 0, polar_num_bins_ - 1);
      }
    }

    polar_cache_ready_ = true;
  }

  int base_stride_ = 4;
  int target_points_ = 200;
  int adaptive_stride_ = 4;
  double x_filter_min_ = 0.15;
  double x_filter_max_ = 1.0;
  double cam_x_ = -0.032;
  double cam_y_ = 0.0;
  bool vehicle_mask_enable_ = false;
  double vehicle_mask_x_min_ = 0.0;
  double vehicle_mask_x_max_ = 0.0;
  double vehicle_mask_y_min_ = 0.0;
  double vehicle_mask_y_max_ = 0.0;
  bool polar_nearest_filter_ = true;
  int polar_num_bins_ = 120;
  double polar_angle_min_rad_ = -70.0 * kPi / 180.0;
  double polar_angle_max_rad_ = 70.0 * kPi / 180.0;
  bool centerline_filter_ = true;
  double lane_half_width_ = 0.175;
  double lane_edge_min_ = 0.13;
  double lane_edge_max_ = 0.20;
  bool centerline_require_both_ = false;
  bool centerline_bootstrap_require_both_ = true;
  bool centerline_track_ = true;
  double centerline_track_y_window_ = 0.08; // x가 가까운 쪽부터 연속적으로 추적할 때 허용되는 y 차이 최대값 (m)
  bool centerline_use_lower_half_ = true;
  double centerline_min_x_ = 0.0;
  int centerline_spatial_window_ = 1;
  double centerline_max_segment_width_ = 0.08;
  double centerline_y_proximity_weight_ = 0.2;
  double centerline_single_side_edge_tolerance_ = 0.05;
  double centerline_lane_width_tolerance_ = 0.10;
  double centerline_temporal_alpha_ = 0.35;
  double centerline_spline_ds_ = 0.03;
  double centerline_model_ref_x_ = 0.5;
  double centerline_model_half_window_ = 0.12;
  int centerline_model_min_points_ = 6;
  double centerline_max_abs_slope_rad_ = 25.0 * kPi / 180.0;
  double centerline_max_slope_delta_rad_ = 12.0 * kPi / 180.0;
  double centerline_max_ref_y_delta_ = 0.08;
  double centerline_fit_rms_max_ = 0.03;
  bool centerline_reuse_previous_on_reject_ = true;
  bool polar_cache_ready_ = false;
  std::size_t cached_rows_ = 0;
  std::size_t cached_cols_ = 0;
  int cached_polar_num_bins_ = 0;
  double cached_polar_angle_min_rad_ = 0.0;
  double cached_polar_angle_max_rad_ = 0.0;
  double cached_x_filter_min_ = 0.0;
  double cached_x_filter_max_ = 0.0;
  std::vector<float> cached_row_base_x_;
  std::vector<uint8_t> cached_row_enabled_;
  std::vector<float> cached_col_base_y_;
  std::vector<int> polar_bin_indices_;
  std::vector<float> polar_range_sq_;
  std::vector<cv::Point3f> prev_centerline_;
};

// 노드 클래스 정의 
class IpmLaneDetectionNode : public rclcpp::Node
{
public:
  // 구독/퍼블리셔를 만들고 초기 파라미터를 로드한다.
  IpmLaneDetectionNode()
  : Node("ipm_lane_detection_model")
  {
    declare_ros_params();
    load_config_or_throw(config_file_);

    apply_processing_params();
    update_trackbar_window();

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&IpmLaneDetectionNode::on_param_change, this, _1));

    auto qos_sensor = rclcpp::QoS(rclcpp::KeepLast(1))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .history(rclcpp::HistoryPolicy::KeepLast);

    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/d455f/d455f/color/camera_info", qos_sensor,
      std::bind(&IpmLaneDetectionNode::cb_cam_info, this, _1));

    if (use_dl_mask_) {
      // DL 모드: Python 노드가 발행한 perspective 마스크를 받아 BEV 변환만 수행
      sub_dl_mask_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/lane_mask_perspective", 10,
        std::bind(&IpmLaneDetectionNode::cb_dl_mask, this, _1));
      sub_dl_stopline_mask_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/stopline_mask_perspective", 10,
        std::bind(&IpmLaneDetectionNode::cb_dl_stopline_mask, this, _1));
      RCLCPP_INFO(this->get_logger(),
        "DL mask mode: subscribing to /lane_mask_perspective + /stopline_mask_perspective");
    } else {
      // 기존 HSV 모드
      sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/d455f/d455f/color/image_raw", qos_sensor,
        std::bind(&IpmLaneDetectionNode::cb_image, this, _1));
      RCLCPP_INFO(this->get_logger(), "HSV mode: subscribing to /d455f/d455f/color/image_raw");
    }

    // lane points base는 카메라 프레임 기준으로 x,y,z 좌표를 가지는 포인트 클라우드
    pub_lane_base_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lane_points_base", 10);
    pub_stopline_base_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/stopline_points_base", 10);
    pub_debug_bev_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/bev_image", 10);
    pub_centerline_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/center_line_points",
      rclcpp::SensorDataQoS());

    point_fields_.resize(3);
    point_fields_[0].name = "x";
    point_fields_[0].offset = 0;
    point_fields_[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    point_fields_[0].count = 1;

    point_fields_[1].name = "y";
    point_fields_[1].offset = 4;
    point_fields_[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    point_fields_[1].count = 1;

    point_fields_[2].name = "z";
    point_fields_[2].offset = 8;
    point_fields_[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    point_fields_[2].count = 1;
  }

private:
  static constexpr const char * kTrackbarWindowName = "ipm_lane_threshold_debug";
  static constexpr int kTrackbarMeterScale = 100;
  static constexpr int kTrackbarXMaxCm = 300;
  static constexpr int kTrackbarYSpanCm = 300;
  static constexpr int kTrackbarYOffsetCm = kTrackbarYSpanCm / 2;
  static constexpr double kTrackbarMinGapM = 0.01;

  static int meters_to_x_slider(double value_m)
  {
    return std::clamp(
      static_cast<int>(std::lround(value_m * kTrackbarMeterScale)),
      0,
      kTrackbarXMaxCm);
  }

  static int meters_to_y_slider(double value_m)
  {
    return std::clamp(
      static_cast<int>(std::lround(value_m * kTrackbarMeterScale)) + kTrackbarYOffsetCm,
      0,
      kTrackbarYSpanCm);
  }

  static double x_slider_to_meters(int value)
  {
    return static_cast<double>(std::clamp(value, 0, kTrackbarXMaxCm)) /
      static_cast<double>(kTrackbarMeterScale);
  }

  static double y_slider_to_meters(int value)
  {
    return static_cast<double>(std::clamp(value, 0, kTrackbarYSpanCm) - kTrackbarYOffsetCm) /
      static_cast<double>(kTrackbarMeterScale);
  }

  template<typename T, std::size_t N>
  void load_config_group(
    IpmLaneParams & cfg,
    const YAML::Node & node,
    const std::array<ParamDesc<T>, N> & descriptors) const
  {
    for (const auto & desc : descriptors) {
      const auto value = node[desc.name];
      if (value) {
        cfg.*(desc.member) = value.template as<T>();
      }
    }
  }

  static std::string default_config_file_path()
  {
    const std::string repo_config = "src/Params/lane_filtering.yaml";
    std::ifstream repo_config_stream(repo_config);
    if (repo_config_stream.good()) {
      return repo_config;
    }

    try {
      return ament_index_cpp::get_package_share_directory("perception") +
        "/config/lane_filtering.yaml";
    } catch (const std::exception &) {
      return repo_config;
    }
  }

  void apply_processing_params()
  {
    geometry_.set_params(params_);
    mask_extractor_.set_params(params_);
    sampler_.set_params(params_);
  }

  // ros 파라미터 정의
  void declare_ros_params()
  {
    config_file_ = this->declare_parameter<std::string>("config_file", default_config_file_path());
    params_.trackbar_debug = this->declare_parameter("trackbar_debug", params_.trackbar_debug);
    use_dl_mask_ = this->declare_parameter("use_dl_mask", false);
  }

  // yaml 파일 읽어오기
  bool load_config_file(
    const std::string & path,
    IpmLaneParams & cfg,
    std::string & reason) const
  {
    try {
      const YAML::Node root = YAML::LoadFile(path);
      const YAML::Node node = find_lane_config_node(root);
      if (!node) {
        reason = "no lane config block found in yaml";
        return false;
      }

      cfg = IpmLaneParams{};
      load_config_group(cfg, node, kConfigDoubleParams);
      load_config_group(cfg, node, kConfigIntParams);
      load_config_group(cfg, node, kConfigBoolParams);

      if (!validate_params(cfg, reason)) {
        return false;
      }
      return true;
    } catch (const YAML::Exception & e) {
      reason = e.what();
      return false;
    } catch (const std::exception & e) {
      reason = e.what();
      return false;
    }
  }

  
  void load_config_or_throw(const std::string & path)
  {
    IpmLaneParams next_cfg;
    std::string reason;
    if (!load_config_file(path, next_cfg, reason)) {
      throw std::runtime_error("failed to load lane config '" + path + "': " + reason);
    }

    next_cfg.trackbar_debug = params_.trackbar_debug;
    params_ = next_cfg;
    RCLCPP_INFO(this->get_logger(), "Loaded lane filtering config: %s", path.c_str());
  }

  // trackbar_debug가 켜지면 threshold와 IPM 영역 조정용 OpenCV 창과 트랙바를 준비한다.
  void update_trackbar_window()
  {
    if (!params_.trackbar_debug) {
      if (trackbar_window_initialized_) {
        cv::destroyWindow(kTrackbarWindowName);
        trackbar_window_initialized_ = false;
      }
      return;
    }

    if (!trackbar_window_initialized_) {
      cv::namedWindow(kTrackbarWindowName, cv::WINDOW_NORMAL);
      trackbar_window_initialized_ = true;

      trackbar_hsv_s_max_ = std::clamp(static_cast<int>(std::lround(params_.hsv_s_max)), 0, 255);
      trackbar_hsv_v_min_ = std::clamp(static_cast<int>(std::lround(params_.hsv_v_min)), 0, 255);
      trackbar_bgr_white_min_ = std::clamp(params_.bgr_white_min, 0, 255);
      trackbar_x_min_ = meters_to_x_slider(params_.x_min);
      trackbar_x_max_ = meters_to_x_slider(params_.x_max);
      trackbar_y_min_ = meters_to_y_slider(params_.y_min);
      trackbar_y_max_ = meters_to_y_slider(params_.y_max);

      cv::createTrackbar("hsv_s_max", kTrackbarWindowName, &trackbar_hsv_s_max_, 255);
      cv::createTrackbar("hsv_v_min", kTrackbarWindowName, &trackbar_hsv_v_min_, 255);
      cv::createTrackbar("bgr_white_min", kTrackbarWindowName, &trackbar_bgr_white_min_, 255);
      cv::createTrackbar("x_min(cm)", kTrackbarWindowName, &trackbar_x_min_, kTrackbarXMaxCm);
      cv::createTrackbar("x_max(cm)", kTrackbarWindowName, &trackbar_x_max_, kTrackbarXMaxCm);
      cv::createTrackbar("y_min(+150cm)", kTrackbarWindowName, &trackbar_y_min_, kTrackbarYSpanCm);
      cv::createTrackbar("y_max(+150cm)", kTrackbarWindowName, &trackbar_y_max_, kTrackbarYSpanCm);
    }

    sync_trackbars_from_params();
  }

  // 파라미터 값이 바뀌면 트랙바 위치도 같이 맞춘다.
  void sync_trackbars_from_params()
  {
    if (!trackbar_window_initialized_) {
      return;
    }

    trackbar_hsv_s_max_ = std::clamp(static_cast<int>(std::lround(params_.hsv_s_max)), 0, 255);
    trackbar_hsv_v_min_ = std::clamp(static_cast<int>(std::lround(params_.hsv_v_min)), 0, 255);
    trackbar_bgr_white_min_ = std::clamp(params_.bgr_white_min, 0, 255);
    trackbar_x_min_ = meters_to_x_slider(params_.x_min);
    trackbar_x_max_ = meters_to_x_slider(params_.x_max);
    trackbar_y_min_ = meters_to_y_slider(params_.y_min);
    trackbar_y_max_ = meters_to_y_slider(params_.y_max);

    cv::setTrackbarPos("hsv_s_max", kTrackbarWindowName, trackbar_hsv_s_max_);
    cv::setTrackbarPos("hsv_v_min", kTrackbarWindowName, trackbar_hsv_v_min_);
    cv::setTrackbarPos("bgr_white_min", kTrackbarWindowName, trackbar_bgr_white_min_);
    cv::setTrackbarPos("x_min(cm)", kTrackbarWindowName, trackbar_x_min_);
    cv::setTrackbarPos("x_max(cm)", kTrackbarWindowName, trackbar_x_max_);
    cv::setTrackbarPos("y_min(+150cm)", kTrackbarWindowName, trackbar_y_min_);
    cv::setTrackbarPos("y_max(+150cm)", kTrackbarWindowName, trackbar_y_max_);
  }

  // 트랙바를 움직인 값을 현재 threshold 파라미터에 반영한다.
  // 이 값은 디버그 확인용으로 즉시 mask extractor에 반영되며,
  // 노드를 재시작하면 YAML/ROS 파라미터 값으로 다시 시작한다.
  void sync_params_from_trackbars()
  {
    if (!params_.trackbar_debug || !trackbar_window_initialized_) {
      return;
    }

    IpmLaneParams next_cfg = params_;
    next_cfg.hsv_s_max = static_cast<double>(trackbar_hsv_s_max_);
    next_cfg.hsv_v_min = static_cast<double>(trackbar_hsv_v_min_);
    next_cfg.bgr_white_min = trackbar_bgr_white_min_;
    next_cfg.x_min = x_slider_to_meters(trackbar_x_min_);
    next_cfg.x_max = x_slider_to_meters(trackbar_x_max_);
    next_cfg.y_min = y_slider_to_meters(trackbar_y_min_);
    next_cfg.y_max = y_slider_to_meters(trackbar_y_max_);

    if (next_cfg.x_max <= next_cfg.x_min + kTrackbarMinGapM) {
      next_cfg.x_max = std::min(
        static_cast<double>(kTrackbarXMaxCm) / static_cast<double>(kTrackbarMeterScale),
        next_cfg.x_min + kTrackbarMinGapM);
    }
    if (next_cfg.y_max <= next_cfg.y_min + kTrackbarMinGapM) {
      next_cfg.y_max = std::min(
        static_cast<double>(kTrackbarYSpanCm - kTrackbarYOffsetCm) /
        static_cast<double>(kTrackbarMeterScale),
        next_cfg.y_min + kTrackbarMinGapM);
    }

    const bool changed =
      next_cfg.hsv_s_max != params_.hsv_s_max ||
      next_cfg.hsv_v_min != params_.hsv_v_min ||
      next_cfg.bgr_white_min != params_.bgr_white_min ||
      next_cfg.x_min != params_.x_min ||
      next_cfg.x_max != params_.x_max ||
      next_cfg.y_min != params_.y_min ||
      next_cfg.y_max != params_.y_max;

    if (!changed) {
      return;
    }

    params_ = next_cfg;
    apply_processing_params();
    sync_trackbars_from_params();
  }

  // 런타임 파라미터 변경 요청을 검증하고 처리한다.
  rcl_interfaces::msg::SetParametersResult on_param_change(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    auto next_debug_cfg = params_;
    std::string next_config_file = config_file_;

    for (const auto & p : parameters) {
      if (p.get_name() == "config_file") {
        next_config_file = p.as_string();
      } else if (p.get_name() == "trackbar_debug") {
        next_debug_cfg.trackbar_debug = p.as_bool();
      }
    }

    IpmLaneParams next_cfg;
    std::string reason;
    rcl_interfaces::msg::SetParametersResult result;
    if (!load_config_file(next_config_file, next_cfg, reason)) {
      result.successful = false;
      result.reason = reason;
      return result;
    }

    next_cfg.trackbar_debug = next_debug_cfg.trackbar_debug;

    config_file_ = next_config_file;
    params_ = next_cfg;
    apply_processing_params();
    update_trackbar_window();

    result.successful = true;
    return result;
  }

  // camera_info에서 intrinsic을 한 번 받아 IPM geometry를 완성한다.
  void cb_cam_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (camera_info_received_) {
      return;
    }

    const double fx = msg->k[0];
    const double fy = msg->k[4];
    const double cx = msg->k[2];
    const double cy = msg->k[5];

    camera_info_received_ = true;

    const bool main_ready = geometry_.set_camera(fx, fy, cx, cy);
    if (!main_ready) {
      RCLCPP_WARN(this->get_logger(), "Failed to compute homography from camera info.");
    }
    sub_info_.reset();  // 카메라 정보는 한 번만 받아오면 되므로 구독 해제
  }

  // 입력 영상을 BEV로 변환하고 차선 포인트/중심선을 퍼블리시한다.
  void cb_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!geometry_.ready())
    {
      return;
    }

    cv::Mat bgr_img;

    try {
      auto cv_ptr = cv_bridge::toCvShare(msg);
      if (msg->encoding == "rgb8") {
        cv::cvtColor(cv_ptr->image, bgr_img, cv::COLOR_RGB2BGR);
      } else if (msg->encoding == "bgr8") {
        bgr_img = cv_ptr->image;
      } else {
        auto tmp = cv_bridge::toCvCopy(msg, "bgr8");
        bgr_img = tmp->image;
      }
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    if (bgr_img.empty()) {
      return;
    }

    cv::Mat bev_img;
    geometry_.remap_to_bev(bgr_img, bev_img);
    if (bev_img.empty()) {
      return;
    }

    sync_params_from_trackbars();
    const cv::Mat mask = mask_extractor_.extract(bev_img);
    const auto points = sampler_.sample(mask, geometry_);
    if (!points.empty()) {
      auto pc_msg = create_pointcloud2(points, msg->header.stamp, "base_link");
      pub_lane_base_->publish(pc_msg);
    }

    const auto centerline = sampler_.centerline_points(points, geometry_);

    if (params_.trackbar_debug && !mask.empty()) {
      cv::Mat masked_bev;
      cv::bitwise_and(bev_img, bev_img, masked_bev, mask);
      for (const auto & p : centerline) {
        int row = 0;
        int col = 0;
        if (geometry_.base_to_bev(p.x, p.y, row, col)) {
          cv::circle(masked_bev, cv::Point(col, row), 2, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
        }
      }
      if (pub_debug_bev_->get_subscription_count() > 0) {
        auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", masked_bev).toImageMsg();
        pub_debug_bev_->publish(*debug_msg);
      }
      if (trackbar_window_initialized_) {
        cv::imshow(kTrackbarWindowName, masked_bev);
        cv::waitKey(1);
      }
    }

    if (!centerline.empty()) {
      auto center_msg = create_pointcloud2(centerline, msg->header.stamp, "base_link");
      pub_centerline_->publish(center_msg);
    }
  }

  // DL 모드: Python 노드가 발행한 perspective 마스크를 받아 BEV 변환 후 동일한 파이프라인 실행.
  void cb_dl_mask(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!geometry_.ready()) {
      return;
    }

    cv::Mat perspective_mask;
    try {
      auto cv_ptr = cv_bridge::toCvCopy(msg, "mono8");
      perspective_mask = cv_ptr->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    if (perspective_mask.empty()) {
      return;
    }

    // perspective 마스크를 BEV 공간으로 변환
    cv::Mat bev_mask;
    geometry_.remap_to_bev(perspective_mask, bev_mask);
    if (bev_mask.empty()) {
      return;
    }

    // 보간으로 생긴 중간값 제거 → 이진 마스크 복원
    cv::threshold(bev_mask, bev_mask, 127, 255, cv::THRESH_BINARY);

    // DL 마스크는 perspective→BEV 변환 시 갭이 크게 생기므로
    // HSV 경로보다 큰 커널로 close 처리한다.
    {
      const int dl_kernel = std::max(5, params_.morph_kernel_size * 2 - 1);
      const cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_RECT, cv::Size(dl_kernel, dl_kernel));
      cv::morphologyEx(bev_mask, bev_mask, cv::MORPH_CLOSE, kernel);
    }

    const auto points = sampler_.sample(bev_mask, geometry_);
    if (!points.empty()) {
      auto pc_msg = create_pointcloud2(points, msg->header.stamp, "base_link");
      pub_lane_base_->publish(pc_msg);
    }

    const auto centerline = sampler_.centerline_points(points, geometry_);
    if (!centerline.empty()) {
      auto center_msg = create_pointcloud2(centerline, msg->header.stamp, "base_link");
      pub_centerline_->publish(center_msg);
    }

    if (pub_debug_bev_->get_subscription_count() > 0) {
      cv::Mat debug_img;
      cv::cvtColor(bev_mask, debug_img, cv::COLOR_GRAY2BGR);
      for (const auto & p : centerline) {
        int row = 0, col = 0;
        if (geometry_.base_to_bev(p.x, p.y, row, col)) {
          cv::circle(debug_img, cv::Point(col, row), 2, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
        }
      }
      auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", debug_img).toImageMsg();
      pub_debug_bev_->publish(*debug_msg);
    }

    // 같은 프레임의 stopline mask가 버퍼에 있으면 여기서 함께 처리한다.
    if (pending_stopline_valid_ && !pending_stopline_mask_.empty()) {
      pending_stopline_valid_ = false;

      cv::Mat sl_bev;
      geometry_.remap_to_bev(pending_stopline_mask_, sl_bev);
      if (!sl_bev.empty()) {
        cv::threshold(sl_bev, sl_bev, 127, 255, cv::THRESH_BINARY);
        const int dl_kernel = std::max(5, params_.morph_kernel_size * 2 - 1);
        const cv::Mat kernel = cv::getStructuringElement(
          cv::MORPH_RECT, cv::Size(dl_kernel, dl_kernel));
        cv::morphologyEx(sl_bev, sl_bev, cv::MORPH_CLOSE, kernel);
        const auto sl_points = sampler_.sample(sl_bev, geometry_);
        if (!sl_points.empty()) {
          auto pc_msg = create_pointcloud2(sl_points, pending_stopline_stamp_, "base_link");
          pub_stopline_base_->publish(pc_msg);
        }
      }
    }
  }

  // DL 모드: stopline perspective 마스크를 BEV 변환 후 /stopline_points_base 발행.
  // 정지선은 중심선 추출 없이 단순 샘플링만 수행한다.
  void cb_dl_stopline_mask(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv::Mat perspective_mask;
    try {
      auto cv_ptr = cv_bridge::toCvCopy(msg, "mono8");
      perspective_mask = cv_ptr->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge stopline: %s", e.what());
      return;
    }

    if (perspective_mask.empty()) {
      return;
    }

    pending_stopline_mask_ = perspective_mask;
    pending_stopline_stamp_ = msg->header.stamp;
    pending_stopline_valid_ = true;
  }

  // cv::Point3f 배열을 PointCloud2 메시지로 패킹한다.
  sensor_msgs::msg::PointCloud2 create_pointcloud2(
    const std::vector<cv::Point3f> & points,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id)
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;

    msg.height = 1;
    msg.width = static_cast<uint32_t>(points.size());
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.fields = point_fields_;
    msg.point_step = 12;
    msg.row_step = msg.point_step * msg.width;

    msg.data.resize(msg.row_step);

    uint8_t * ptr = msg.data.data();
    for (const auto & p : points) {
      std::memcpy(ptr + 0, &p.x, sizeof(float));
      std::memcpy(ptr + 4, &p.y, sizeof(float));
      std::memcpy(ptr + 8, &p.z, sizeof(float));
      ptr += 12;
    }

    return msg;
  }

private:
  IpmLaneParams params_;
  std::string config_file_;
  bool use_dl_mask_ = false;
  IpmGeometry geometry_;
  LaneMaskExtractor mask_extractor_;
  LanePointSampler sampler_;

  bool camera_info_received_ = false;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_dl_mask_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_dl_stopline_mask_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_base_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stopline_base_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_centerline_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_bev_;
  cv::Mat pending_stopline_mask_;        // perspective 좌표 stopline mask 버퍼
  builtin_interfaces::msg::Time pending_stopline_stamp_;
  bool pending_stopline_valid_{false};

  std::vector<sensor_msgs::msg::PointField> point_fields_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  bool trackbar_window_initialized_ = false;
  int trackbar_hsv_s_max_ = 60;
  int trackbar_hsv_v_min_ = 200;
  int trackbar_bgr_white_min_ = 150;
  int trackbar_x_min_ = 20;
  int trackbar_x_max_ = 150;
  int trackbar_y_min_ = 90;
  int trackbar_y_max_ = 210;
};

int main(int argc, char ** argv)
{
  // 노드를 생성하고 종료될 때까지 spin한다.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IpmLaneDetectionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
