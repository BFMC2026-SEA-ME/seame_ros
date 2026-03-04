#include <memory>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <builtin_interfaces/msg/time.hpp>

using std::placeholders::_1;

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

struct IpmLaneParams
{
  double lane_width = 0.35;
  double cam_height = 0.2742;
  double cam_pitch = 0.421149;
  double cam_x = -0.032;  // 좌표 오프셋 값 (카메라 중심에서 차량 중심까지의 거리)
  double cam_y = 0.0;
  double cam_z = 0.24;

  double x_min = 0.2;
  double x_max = 1.5;
  double y_min = -0.6;
  double y_max = 0.6;

  int bev_width = 240;
  int bev_height = 180;

  double x_filter_min = 0.15;
  double x_filter_max = 1.0;

  double hsv_s_max = 60.0;
  double hsv_v_min = 200.0;
  int bgr_white_min = 150;

  int downsample_stride = 4;
  int target_points = 200;
  int morph_kernel_size = 3;
  bool img_debug = false;  // 디버그 이미지 퍼블리시 여부

  // 차선 중심 기반 노이즈 제거
  bool centerline_filter = true;
  double lane_center_margin = 0.05;
  double lane_edge_min = 0.13;
  double lane_edge_max = 0.20;
  double x_bin_size = 0.05;
  bool centerline_require_both = false;
  bool centerline_track = true;
  double centerline_track_y_window = 0.12;
  bool centerline_use_lower_half = true;
};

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
  if (cfg.x_bin_size < 0.0) {
    reason = "x_bin_size must be >= 0";
    return false;
  }
  if (cfg.centerline_track_y_window < 0.0) {
    reason = "centerline_track_y_window must be >= 0";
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
  return true;
}

class IpmGeometry
{
public:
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

  bool set_camera(double fx, double fy, double cx, double cy)
  {
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    camera_ready_ = true;
    return compute_homography();
  }

  bool ready() const { return !H_.empty(); }
  const cv::Mat & homography() const { return H_; }
  const std::vector<float> & lut_x() const { return lut_x_; }
  const std::vector<float> & lut_y() const { return lut_y_; }
  int bev_width() const { return bev_width_; }
  int bev_height() const { return bev_height_; }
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
  void update_bev_scale()
  {
    lut_x_.clear();
    lut_y_.clear();

    if (bev_width_ <= 0 || bev_height_ <= 0) {
      return;
    }

    const double scale_x = (x_min_ - x_max_) / static_cast<double>(bev_height_);
    const double scale_y = (y_min_ - y_max_) / static_cast<double>(bev_width_);

    lut_x_.resize(bev_height_);
    lut_y_.resize(bev_width_);

    for (int r = 0; r < bev_height_; ++r) {
      lut_x_[r] = static_cast<float>(x_max_ + r * scale_x);
    }
    for (int c = 0; c < bev_width_; ++c) {
      lut_y_[c] = static_cast<float>(y_max_ + c * scale_y);
    }
  }

  bool compute_homography()
  {
    if (!camera_ready_ || bev_width_ <= 0 || bev_height_ <= 0) {
      H_.release();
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
        return false;
      }

      const double u = fx_ * (opt_x / opt_z) + cx_;
      const double v = fy_ * (opt_y / opt_z) + cy_;
      src_pts.emplace_back(static_cast<float>(u), static_cast<float>(v));
    }

    dst_pts = {
      {0.0f, 0.0f},
      {static_cast<float>(bev_width_), 0.0f},
      {0.0f, static_cast<float>(bev_height_)},
      {static_cast<float>(bev_width_), static_cast<float>(bev_height_)}
    };

    H_ = cv::getPerspectiveTransform(src_pts, dst_pts);
    return !H_.empty();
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
};

class LaneMaskExtractor
{
public:
  void set_params(const IpmLaneParams & cfg)
  {
    hsv_s_max_ = cfg.hsv_s_max;
    hsv_v_min_ = cfg.hsv_v_min;
    bgr_white_min_ = cfg.bgr_white_min;
    kernel_size_ = std::max(1, cfg.morph_kernel_size);
    kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size_, kernel_size_));
  }

  cv::Mat extract(const cv::Mat & bev)
  {
    if (bev.empty()) {
      mask_.release();
      return mask_;
    }

    cv::Mat hsv, mask_hsv, mask_bgr;
    cv::cvtColor(bev, hsv, cv::COLOR_BGR2HSV);

    cv::inRange(
      hsv,
      cv::Scalar(0, 0, hsv_v_min_),
      cv::Scalar(180, hsv_s_max_, 255),
      mask_hsv
    );

    cv::inRange(
      bev,
      cv::Scalar(bgr_white_min_, bgr_white_min_, bgr_white_min_),
      cv::Scalar(255, 255, 255),
      mask_bgr
    );

    cv::bitwise_and(mask_hsv, mask_bgr, mask_);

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
  cv::Mat mask_;
};

class LanePointSampler
{
public:
  void set_params(const IpmLaneParams & cfg)
  {
    base_stride_ = std::max(1, cfg.downsample_stride);
    target_points_ = std::max(1, cfg.target_points);
    adaptive_stride_ = base_stride_;
    x_filter_min_ = cfg.x_filter_min;
    x_filter_max_ = cfg.x_filter_max;
    cam_x_ = cfg.cam_x;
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
    x_bin_size_ = cfg.x_bin_size;
    centerline_require_both_ = cfg.centerline_require_both;
    centerline_track_ = cfg.centerline_track;
    centerline_track_y_window_ = cfg.centerline_track_y_window;
    centerline_use_lower_half_ = cfg.centerline_use_lower_half;
    centerline_min_x_ = 0.5 * (cfg.x_min + cfg.x_max);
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

  // 개선방식 --> 직접 픽셀 순회하면서 샘플링 (findNonZero + vector 방식보다 빠름)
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

    const int stride = std::max(1, adaptive_stride_);
    int seen = 0;

    // 대략적인 reserve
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

        ++seen;
        if ((seen - 1) % stride != 0) {
          continue;
        }

        points.emplace_back(base_x, lut_y[col], 0.0f);
      }
    }

    if (seen > 0) {
      adaptive_stride_ = std::max(base_stride_, seen / target_points_);
      adaptive_stride_ = std::max(1, adaptive_stride_);
    }

    return points;
  }

  std::vector<cv::Point3f> centerline_points(const std::vector<cv::Point3f> & points) const
  {
    if (!centerline_filter_) {
      return {};
    }

    std::vector<cv::Point3f> candidates;
    candidates.reserve(points.size());
    for (const auto & p : points) {
      // 차량과 가까운 구간만 사용 (x가 작을수록 가까움)
      if (centerline_use_lower_half_ && p.x > centerline_min_x_) {
        continue;
      }
      const double ay = std::abs(p.y);
      if (ay >= lane_edge_min_ && ay <= lane_edge_max_) {
        candidates.push_back(p);
      }
    }

    if (candidates.empty() || x_bin_size_ <= 1e-6) {
      return candidates;
    }

    struct BinBest {
      bool has_left = false;
      bool has_right = false;
      cv::Point3f left;
      cv::Point3f right;
    };

    std::unordered_map<int, BinBest> best;
    best.reserve(candidates.size() / 4 + 4);
    for (const auto & p : candidates) {
      const int bin = static_cast<int>(std::floor(p.x / x_bin_size_));
      auto & b = best[bin];
      if (p.y >= 0.0f) {
        if (!b.has_left || std::abs(p.y) < std::abs(b.left.y)) {
          b.left = p;
          b.has_left = true;
        }
      } else {
        if (!b.has_right || std::abs(p.y) < std::abs(b.right.y)) {
          b.right = p;
          b.has_right = true;
        }
      }
    }

    std::vector<cv::Point3f> centers;
    centers.reserve(best.size());
    for (const auto & kv : best) {
      const auto & b = kv.second;
      if (b.has_left && b.has_right) {
        centers.emplace_back(
          0.5f * (b.left.x + b.right.x),
          0.5f * (b.left.y + b.right.y),
          0.0f
        );
      } else if (!centerline_require_both_) {
        if (b.has_left) {
          centers.emplace_back(
            b.left.x,
            b.left.y - static_cast<float>(lane_half_width_),
            0.0f
          );
        } else if (b.has_right) {
          centers.emplace_back(
            b.right.x,
            b.right.y + static_cast<float>(lane_half_width_),
            0.0f
          );
        }
      }
    }
    std::sort(centers.begin(), centers.end(),
              [](const cv::Point3f & a, const cv::Point3f & b) { return a.x < b.x; });

    if (!centerline_track_) {
      return centers;
    }

    // image 하단(가까운 x)부터 연속적으로 추적
    std::vector<cv::Point3f> tracked;
    tracked.reserve(centers.size());
    const double win = centerline_track_y_window_;
    const int n = static_cast<int>(centers.size());
    if (n == 0) {
      return tracked;
    }

    // 가장 가까운 포인트부터 시작 (x가 큰 쪽)
    int idx = n - 1;
    tracked.push_back(centers[static_cast<std::size_t>(idx)]);
    double prev_y = centers[static_cast<std::size_t>(idx)].y;

    for (idx = n - 2; idx >= 0; --idx) {
      const auto & c = centers[static_cast<std::size_t>(idx)];
      if (std::abs(static_cast<double>(c.y) - prev_y) <= win) {
        tracked.push_back(c);
        prev_y = c.y;
      }
    }

    std::reverse(tracked.begin(), tracked.end());
    return tracked;
  }

private:
  int base_stride_ = 4;
  int target_points_ = 200;
  int adaptive_stride_ = 4;
  double x_filter_min_ = 0.15;
  double x_filter_max_ = 1.0;
  double cam_x_ = -0.032;
  bool centerline_filter_ = true;
  double lane_half_width_ = 0.175;
  double lane_edge_min_ = 0.13;
  double lane_edge_max_ = 0.20;
  double x_bin_size_ = 0.05;
  bool centerline_require_both_ = false;
  bool centerline_track_ = true;
  double centerline_track_y_window_ = 0.08; // x가 가까운 쪽부터 연속적으로 추적할 때 허용되는 y 차이 최대값 (m)
  bool centerline_use_lower_half_ = true;
  double centerline_min_x_ = 0.0;
};

class IpmLaneDetectionNode : public rclcpp::Node
{
public:
  IpmLaneDetectionNode()
  : Node("ipm_lane_detection_cpp")
  {
    declare_and_load_params();

    geometry_.set_params(params_);
    mask_extractor_.set_params(params_);
    sampler_.set_params(params_);

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&IpmLaneDetectionNode::on_param_change, this, _1));

    auto qos_sensor = rclcpp::QoS(rclcpp::KeepLast(1))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .history(rclcpp::HistoryPolicy::KeepLast);

    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/d455f/d455f/color/camera_info", qos_sensor,
      std::bind(&IpmLaneDetectionNode::cb_cam_info, this, _1));

    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/d455f/d455f/color/image_raw", qos_sensor,
      std::bind(&IpmLaneDetectionNode::cb_image, this, _1));

    // lane points base는 카메라 프레임 기준으로 x,y,z 좌표를 가지는 포인트 클라우드
    pub_lane_base_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lane_points_base", 10);
    pub_debug_bev_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/bev_image", 10);
    pub_centerline_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/center_line_points",
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());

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

    RCLCPP_INFO(this->get_logger(), "IPM Lane Detection C++ node started (raw image mode).");
  }

private:
  void declare_and_load_params()
  {
    this->declare_parameter("lane_width", params_.lane_width);
    this->declare_parameter("cam_height", params_.cam_height);
    this->declare_parameter("cam_pitch", params_.cam_pitch);
    this->declare_parameter("cam_x", params_.cam_x);
    this->declare_parameter("cam_y", params_.cam_y);
    this->declare_parameter("cam_z", params_.cam_z);

    this->declare_parameter("x_min", params_.x_min);
    this->declare_parameter("x_max", params_.x_max);
    this->declare_parameter("y_min", params_.y_min);
    this->declare_parameter("y_max", params_.y_max);

    this->declare_parameter("bev_width", params_.bev_width);
    this->declare_parameter("bev_height", params_.bev_height);

    this->declare_parameter("x_filter_min", params_.x_filter_min);
    this->declare_parameter("x_filter_max", params_.x_filter_max);

    this->declare_parameter("hsv_s_max", params_.hsv_s_max);
    this->declare_parameter("hsv_v_min", params_.hsv_v_min);
    this->declare_parameter("bgr_white_min", params_.bgr_white_min);

    this->declare_parameter("downsample_stride", params_.downsample_stride);
    this->declare_parameter("target_points", params_.target_points);
    this->declare_parameter("morph_kernel_size", params_.morph_kernel_size);
    this->declare_parameter("img_debug", params_.img_debug);
    this->declare_parameter("centerline_filter", params_.centerline_filter);
    this->declare_parameter("lane_center_margin", params_.lane_center_margin);
    this->declare_parameter("lane_edge_min", params_.lane_edge_min);
    this->declare_parameter("lane_edge_max", params_.lane_edge_max);
    this->declare_parameter("x_bin_size", params_.x_bin_size);
    this->declare_parameter("centerline_require_both", params_.centerline_require_both);
    this->declare_parameter("centerline_track", params_.centerline_track);
    this->declare_parameter("centerline_track_y_window", params_.centerline_track_y_window);
    this->declare_parameter("centerline_use_lower_half", params_.centerline_use_lower_half);

    load_params();
  }

  void load_params()
  {
    params_.lane_width = this->get_parameter("lane_width").as_double();
    params_.cam_height = this->get_parameter("cam_height").as_double();
    params_.cam_pitch = this->get_parameter("cam_pitch").as_double();
    params_.cam_x = this->get_parameter("cam_x").as_double();
    params_.cam_y = this->get_parameter("cam_y").as_double();
    params_.cam_z = this->get_parameter("cam_z").as_double();

    params_.x_min = this->get_parameter("x_min").as_double();
    params_.x_max = this->get_parameter("x_max").as_double();
    params_.y_min = this->get_parameter("y_min").as_double();
    params_.y_max = this->get_parameter("y_max").as_double();

    params_.bev_width = this->get_parameter("bev_width").as_int();
    params_.bev_height = this->get_parameter("bev_height").as_int();

    params_.x_filter_min = this->get_parameter("x_filter_min").as_double();
    params_.x_filter_max = this->get_parameter("x_filter_max").as_double();

    params_.hsv_s_max = this->get_parameter("hsv_s_max").as_double();
    params_.hsv_v_min = this->get_parameter("hsv_v_min").as_double();
    params_.bgr_white_min = this->get_parameter("bgr_white_min").as_int();

    params_.downsample_stride = this->get_parameter("downsample_stride").as_int();
    params_.target_points = this->get_parameter("target_points").as_int();
    params_.morph_kernel_size = this->get_parameter("morph_kernel_size").as_int();
    params_.img_debug = this->get_parameter("img_debug").as_bool();
    params_.centerline_filter = this->get_parameter("centerline_filter").as_bool();
    params_.lane_center_margin = this->get_parameter("lane_center_margin").as_double();
    params_.lane_edge_min = this->get_parameter("lane_edge_min").as_double();
    params_.lane_edge_max = this->get_parameter("lane_edge_max").as_double();
    params_.x_bin_size = this->get_parameter("x_bin_size").as_double();
    params_.centerline_require_both = this->get_parameter("centerline_require_both").as_bool();
    params_.centerline_track = this->get_parameter("centerline_track").as_bool();
    params_.centerline_track_y_window = this->get_parameter("centerline_track_y_window").as_double();
    params_.centerline_use_lower_half = this->get_parameter("centerline_use_lower_half").as_bool();
  }

  rcl_interfaces::msg::SetParametersResult on_param_change(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    auto next_cfg = params_;

    for (const auto & p : parameters) {
      const auto & name = p.get_name();

      if (name == "lane_width") next_cfg.lane_width = p.as_double();
      else if (name == "cam_height") next_cfg.cam_height = p.as_double();
      else if (name == "cam_pitch") next_cfg.cam_pitch = p.as_double();
      else if (name == "cam_x") next_cfg.cam_x = p.as_double();
      else if (name == "cam_y") next_cfg.cam_y = p.as_double();
      else if (name == "cam_z") next_cfg.cam_z = p.as_double();
      else if (name == "x_min") next_cfg.x_min = p.as_double();
      else if (name == "x_max") next_cfg.x_max = p.as_double();
      else if (name == "y_min") next_cfg.y_min = p.as_double();
      else if (name == "y_max") next_cfg.y_max = p.as_double();
      else if (name == "bev_width") next_cfg.bev_width = p.as_int();
      else if (name == "bev_height") next_cfg.bev_height = p.as_int();
      else if (name == "x_filter_min") next_cfg.x_filter_min = p.as_double();
      else if (name == "x_filter_max") next_cfg.x_filter_max = p.as_double();
      else if (name == "hsv_s_max") next_cfg.hsv_s_max = p.as_double();
      else if (name == "hsv_v_min") next_cfg.hsv_v_min = p.as_double();
      else if (name == "bgr_white_min") next_cfg.bgr_white_min = p.as_int();
      else if (name == "downsample_stride") next_cfg.downsample_stride = p.as_int();
      else if (name == "target_points") next_cfg.target_points = p.as_int();
      else if (name == "morph_kernel_size") next_cfg.morph_kernel_size = p.as_int();
      else if (name == "img_debug") next_cfg.img_debug = p.as_bool();
      else if (name == "centerline_filter") next_cfg.centerline_filter = p.as_bool();
      else if (name == "lane_center_margin") next_cfg.lane_center_margin = p.as_double();
      else if (name == "lane_edge_min") next_cfg.lane_edge_min = p.as_double();
      else if (name == "lane_edge_max") next_cfg.lane_edge_max = p.as_double();
      else if (name == "x_bin_size") next_cfg.x_bin_size = p.as_double();
      else if (name == "centerline_require_both") next_cfg.centerline_require_both = p.as_bool();
      else if (name == "centerline_track") next_cfg.centerline_track = p.as_bool();
      else if (name == "centerline_track_y_window") next_cfg.centerline_track_y_window = p.as_double();
      else if (name == "centerline_use_lower_half") next_cfg.centerline_use_lower_half = p.as_bool();
    }

    std::string reason;
    rcl_interfaces::msg::SetParametersResult result;
    if (!validate_params(next_cfg, reason)) {
      result.successful = false;
      result.reason = reason;
      return result;
    }

    params_ = next_cfg;
    geometry_.set_params(params_);
    mask_extractor_.set_params(params_);
    sampler_.set_params(params_);

    result.successful = true;
    return result;
  }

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

    if (!geometry_.set_camera(fx, fy, cx, cy)) {
      RCLCPP_WARN(this->get_logger(), "Failed to compute homography from camera info.");
    }
    sub_info_.reset();  // 카메라 정보는 한 번만 받아오면 되므로 구독 해제
  }

  void cb_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!geometry_.ready()) {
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
  cv::warpPerspective(
    bgr_img,
    bev_img,
    geometry_.homography(),
    cv::Size(geometry_.bev_width(), geometry_.bev_height()),
    cv::INTER_NEAREST
  );

  const cv::Mat mask = mask_extractor_.extract(bev_img);
  const auto points = sampler_.sample(mask, geometry_);
  const auto centerline = sampler_.centerline_points(points);

  if (params_.img_debug && !mask.empty() && pub_debug_bev_->get_subscription_count() > 0) {
    cv::Mat masked_bev;
    cv::bitwise_and(bev_img, bev_img, masked_bev, mask);
    for (const auto & p : centerline) {
      int row = 0;
      int col = 0;
      if (geometry_.base_to_bev(p.x, p.y, row, col)) {
        cv::circle(masked_bev, cv::Point(col, row), 2, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
      }
    }
    auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", masked_bev).toImageMsg();
    pub_debug_bev_->publish(*debug_msg);
  }

  if (!centerline.empty()) {
    auto center_msg = create_pointcloud2(centerline, msg->header.stamp, "base_link");
    pub_centerline_->publish(center_msg);
  }

  if (points.empty()) {
    return;
  }

  auto pc_msg = create_pointcloud2(points, msg->header.stamp, "base_link");
  pub_lane_base_->publish(pc_msg);
}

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
  IpmGeometry geometry_;
  LaneMaskExtractor mask_extractor_;
  LanePointSampler sampler_;

  bool camera_info_received_ = false;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_base_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_centerline_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_bev_;

  std::vector<sensor_msgs::msg::PointField> point_fields_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IpmLaneDetectionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
