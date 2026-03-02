#include <memory>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstring>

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

struct IpmLaneParams
{
  // 기존 자동 IPM 파라미터
  double lane_width = 0.35;
  double cam_height = 0.2742;
  double cam_pitch = 0.421149;
  double cam_x = -0.032;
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

  // 추가: 수동 homography / 트랙바 튜닝
  bool use_manual_homography = false;
  bool enable_trackbar_tuning = false;
  bool publish_debug_bev = true;

  // 수동 4점 (image pixel 좌표)
  // 순서: 좌상, 우상, 좌하, 우하
  int src_u0 = 180;
  int src_v0 = 220;

  int src_u1 = 460;
  int src_v1 = 220;

  int src_u2 = 60;
  int src_v2 = 430;

  int src_u3 = 580;
  int src_v3 = 430;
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
    use_manual_homography_ = cfg.use_manual_homography;

    update_bev_scale();

    if (use_manual_homography_) {
      compute_manual_homography();
    } else if (camera_ready_) {
      compute_auto_homography();
    }
  }

  void set_manual_source_points(const std::vector<cv::Point2f> & src_pts)
  {
    if (src_pts.size() != 4) {
      return;
    }
    manual_src_pts_ = src_pts;
    if (use_manual_homography_) {
      compute_manual_homography();
    }
  }

  void set_use_manual_homography(bool use_manual)
  {
    use_manual_homography_ = use_manual;
    if (use_manual_homography_) {
      compute_manual_homography();
    } else if (camera_ready_) {
      compute_auto_homography();
    }
  }

  void set_image_size(int w, int h)
  {
    image_width_ = w;
    image_height_ = h;
    if (use_manual_homography_) {
      compute_manual_homography();
    }
  }

  bool set_camera(double fx, double fy, double cx, double cy)
  {
    fx_ = fx;
    fy_ = fy;
    cx_ = cx;
    cy_ = cy;
    camera_ready_ = true;

    if (use_manual_homography_) {
      return compute_manual_homography();
    }
    return compute_auto_homography();
  }

  bool ready() const { return !H_.empty(); }
  const cv::Mat & homography() const { return H_; }
  const std::vector<float> & lut_x() const { return lut_x_; }
  const std::vector<float> & lut_y() const { return lut_y_; }
  int bev_width() const { return bev_width_; }
  int bev_height() const { return bev_height_; }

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

  bool compute_manual_homography()
  {
    if (bev_width_ <= 0 || bev_height_ <= 0) {
      H_.release();
      return false;
    }

    if (manual_src_pts_.size() != 4) {
      H_.release();
      return false;
    }

    if (image_width_ <= 0 || image_height_ <= 0) {
      H_.release();
      return false;
    }

    for (const auto & p : manual_src_pts_) {
      if (p.x < 0.0f || p.x >= static_cast<float>(image_width_) ||
          p.y < 0.0f || p.y >= static_cast<float>(image_height_)) {
        H_.release();
        return false;
      }
    }

    std::vector<cv::Point2f> dst_pts = {
      {0.0f, 0.0f},
      {static_cast<float>(bev_width_ - 1), 0.0f},
      {0.0f, static_cast<float>(bev_height_ - 1)},
      {static_cast<float>(bev_width_ - 1), static_cast<float>(bev_height_ - 1)}
    };

    H_ = cv::getPerspectiveTransform(manual_src_pts_, dst_pts);
    return !H_.empty();
  }

  bool compute_auto_homography()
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
      {static_cast<float>(bev_width_ - 1), 0.0f},
      {0.0f, static_cast<float>(bev_height_ - 1)},
      {static_cast<float>(bev_width_ - 1), static_cast<float>(bev_height_ - 1)}
    };

    H_ = cv::getPerspectiveTransform(src_pts, dst_pts);
    return !H_.empty();
  }

private:
  double fx_ = 0.0, fy_ = 0.0, cx_ = 0.0, cy_ = 0.0;
  bool camera_ready_ = false;
  bool use_manual_homography_ = false;

  int image_width_ = 0;
  int image_height_ = 0;

  double cam_height_ = 0.0;
  double cam_pitch_ = 0.0;
  double x_min_ = 0.0, x_max_ = 0.0, y_min_ = 0.0, y_max_ = 0.0;
  int bev_width_ = 0, bev_height_ = 0;

  std::vector<float> lut_x_;
  std::vector<float> lut_y_;
  cv::Mat H_;

  std::vector<cv::Point2f> manual_src_pts_;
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
  }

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

    std::vector<cv::Point> nonzero_pts;
    cv::findNonZero(mask, nonzero_pts);
    if (nonzero_pts.empty()) {
      return points;
    }

    points.reserve(nonzero_pts.size() / std::max(1, adaptive_stride_));
    const int stride = std::max(1, adaptive_stride_);
    int seen = 0;

    for (size_t i = 0; i < nonzero_pts.size(); ++i) {
      const int col = nonzero_pts[i].x;
      const int row = nonzero_pts[i].y;

      const float base_x = lut_x[row] + static_cast<float>(cam_x_);
      if (base_x < x_filter_min_ || base_x > x_filter_max_) {
        continue;
      }

      ++seen;
      if ((seen - 1) % stride != 0) {
        continue;
      }

      const float real_y = lut_y[col];
      points.emplace_back(base_x, real_y, 0.0f);
    }

    if (seen > 0) {
      adaptive_stride_ = std::max(base_stride_, seen / target_points_);
      if (adaptive_stride_ < 1) {
        adaptive_stride_ = 1;
      }
    }

    return points;
  }

private:
  int base_stride_ = 4;
  int target_points_ = 200;
  int adaptive_stride_ = 4;
  double x_filter_min_ = 0.15;
  double x_filter_max_ = 1.0;
  double cam_x_ = -0.032;
};

class IpmLaneDetectionNode : public rclcpp::Node
{
public:
  IpmLaneDetectionNode()
  : Node("ipm_lane_detection_cpp")
  {
    declare_and_load_params();

    geometry_.set_params(params_);
    geometry_.set_use_manual_homography(params_.use_manual_homography);
    mask_extractor_.set_params(params_);
    sampler_.set_params(params_);

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&IpmLaneDetectionNode::on_param_change, this, _1));

    auto qos_sensor = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .history(rclcpp::HistoryPolicy::KeepLast);

    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/d455f/d455f/color/camera_info", qos_sensor,
      std::bind(&IpmLaneDetectionNode::cb_cam_info, this, _1));

    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/d455f/d455f/color/image_raw", qos_sensor,
      std::bind(&IpmLaneDetectionNode::cb_image, this, _1));

    pub_lane_base_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lane_points_base", 10);
    pub_debug_bev_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/bev_image", 10);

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

    init_trackbar_values_from_params();

    RCLCPP_INFO(this->get_logger(), "IPM Lane Detection C++ node started.");
    RCLCPP_INFO(this->get_logger(), "use_manual_homography=%s, enable_trackbar_tuning=%s",
                params_.use_manual_homography ? "true" : "false",
                params_.enable_trackbar_tuning ? "true" : "false");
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

    this->declare_parameter("use_manual_homography", params_.use_manual_homography);
    this->declare_parameter("enable_trackbar_tuning", params_.enable_trackbar_tuning);
    this->declare_parameter("publish_debug_bev", params_.publish_debug_bev);

    this->declare_parameter("src_u0", params_.src_u0);
    this->declare_parameter("src_v0", params_.src_v0);
    this->declare_parameter("src_u1", params_.src_u1);
    this->declare_parameter("src_v1", params_.src_v1);
    this->declare_parameter("src_u2", params_.src_u2);
    this->declare_parameter("src_v2", params_.src_v2);
    this->declare_parameter("src_u3", params_.src_u3);
    this->declare_parameter("src_v3", params_.src_v3);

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

    params_.use_manual_homography = this->get_parameter("use_manual_homography").as_bool();
    params_.enable_trackbar_tuning = this->get_parameter("enable_trackbar_tuning").as_bool();
    params_.publish_debug_bev = this->get_parameter("publish_debug_bev").as_bool();

    params_.src_u0 = this->get_parameter("src_u0").as_int();
    params_.src_v0 = this->get_parameter("src_v0").as_int();
    params_.src_u1 = this->get_parameter("src_u1").as_int();
    params_.src_v1 = this->get_parameter("src_v1").as_int();
    params_.src_u2 = this->get_parameter("src_u2").as_int();
    params_.src_v2 = this->get_parameter("src_v2").as_int();
    params_.src_u3 = this->get_parameter("src_u3").as_int();
    params_.src_v3 = this->get_parameter("src_v3").as_int();
  }

  void init_trackbar_values_from_params()
  {
    tb_u0_ = params_.src_u0; tb_v0_ = params_.src_v0;
    tb_u1_ = params_.src_u1; tb_v1_ = params_.src_v1;
    tb_u2_ = params_.src_u2; tb_v2_ = params_.src_v2;
    tb_u3_ = params_.src_u3; tb_v3_ = params_.src_v3;
  }

  void create_trackbars_if_needed(int img_w, int img_h)
  {
    if (!params_.enable_trackbar_tuning || trackbars_created_) {
      return;
    }

    img_width_ = img_w;
    img_height_ = img_h;

    auto clamp_to_img = [&](int & u, int & v) {
      u = std::clamp(u, 0, img_width_ - 1);
      v = std::clamp(v, 0, img_height_ - 1);
    };

    clamp_to_img(tb_u0_, tb_v0_);
    clamp_to_img(tb_u1_, tb_v1_);
    clamp_to_img(tb_u2_, tb_v2_);
    clamp_to_img(tb_u3_, tb_v3_);

    cv::namedWindow(kRawTunerWindow, cv::WINDOW_NORMAL);
    cv::namedWindow(kBevWindow, cv::WINDOW_NORMAL);

    cv::createTrackbar("u0", kRawTunerWindow, &tb_u0_, img_width_ - 1);
    cv::createTrackbar("v0", kRawTunerWindow, &tb_v0_, img_height_ - 1);

    cv::createTrackbar("u1", kRawTunerWindow, &tb_u1_, img_width_ - 1);
    cv::createTrackbar("v1", kRawTunerWindow, &tb_v1_, img_height_ - 1);

    cv::createTrackbar("u2", kRawTunerWindow, &tb_u2_, img_width_ - 1);
    cv::createTrackbar("v2", kRawTunerWindow, &tb_v2_, img_height_ - 1);

    cv::createTrackbar("u3", kRawTunerWindow, &tb_u3_, img_width_ - 1);
    cv::createTrackbar("v3", kRawTunerWindow, &tb_v3_, img_height_ - 1);

    trackbars_created_ = true;
  }

  std::vector<cv::Point2f> current_manual_points() const
  {
    return {
      cv::Point2f(static_cast<float>(tb_u0_), static_cast<float>(tb_v0_)),
      cv::Point2f(static_cast<float>(tb_u1_), static_cast<float>(tb_v1_)),
      cv::Point2f(static_cast<float>(tb_u2_), static_cast<float>(tb_v2_)),
      cv::Point2f(static_cast<float>(tb_u3_), static_cast<float>(tb_v3_))
    };
  }

  void draw_manual_points_overlay(cv::Mat & img, const std::vector<cv::Point2f> & pts)
  {
    if (pts.size() != 4) {
      return;
    }

    for (size_t i = 0; i < pts.size(); ++i) {
      cv::circle(img, pts[i], 6, cv::Scalar(0, 255, 0), -1);
      cv::putText(
        img,
        std::to_string(i),
        pts[i] + cv::Point2f(8.0f, -8.0f),
        cv::FONT_HERSHEY_SIMPLEX,
        0.6,
        cv::Scalar(0, 255, 255),
        2
      );
    }

    cv::line(img, pts[0], pts[1], cv::Scalar(255, 0, 0), 2);
    cv::line(img, pts[1], pts[3], cv::Scalar(255, 0, 0), 2);
    cv::line(img, pts[3], pts[2], cv::Scalar(255, 0, 0), 2);
    cv::line(img, pts[2], pts[0], cv::Scalar(255, 0, 0), 2);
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

      else if (name == "use_manual_homography") next_cfg.use_manual_homography = p.as_bool();
      else if (name == "enable_trackbar_tuning") next_cfg.enable_trackbar_tuning = p.as_bool();
      else if (name == "publish_debug_bev") next_cfg.publish_debug_bev = p.as_bool();

      else if (name == "src_u0") next_cfg.src_u0 = p.as_int();
      else if (name == "src_v0") next_cfg.src_v0 = p.as_int();
      else if (name == "src_u1") next_cfg.src_u1 = p.as_int();
      else if (name == "src_v1") next_cfg.src_v1 = p.as_int();
      else if (name == "src_u2") next_cfg.src_u2 = p.as_int();
      else if (name == "src_v2") next_cfg.src_v2 = p.as_int();
      else if (name == "src_u3") next_cfg.src_u3 = p.as_int();
      else if (name == "src_v3") next_cfg.src_v3 = p.as_int();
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
    geometry_.set_use_manual_homography(params_.use_manual_homography);

    mask_extractor_.set_params(params_);
    sampler_.set_params(params_);

    if (!params_.enable_trackbar_tuning) {
      init_trackbar_values_from_params();
    }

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
  }

  void cb_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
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

    geometry_.set_image_size(bgr_img.cols, bgr_img.rows);
    create_trackbars_if_needed(bgr_img.cols, bgr_img.rows);

    if (params_.use_manual_homography) {
      std::vector<cv::Point2f> manual_pts;
      if (params_.enable_trackbar_tuning) {
        manual_pts = current_manual_points();
      } else {
        manual_pts = {
          cv::Point2f(static_cast<float>(params_.src_u0), static_cast<float>(params_.src_v0)),
          cv::Point2f(static_cast<float>(params_.src_u1), static_cast<float>(params_.src_v1)),
          cv::Point2f(static_cast<float>(params_.src_u2), static_cast<float>(params_.src_v2)),
          cv::Point2f(static_cast<float>(params_.src_u3), static_cast<float>(params_.src_v3))
        };
      }
      geometry_.set_manual_source_points(manual_pts);
    }

    if (!geometry_.ready()) {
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

    if (params_.publish_debug_bev && !mask.empty()) {
      cv::Mat masked_bev;
      cv::bitwise_and(bev_img, bev_img, masked_bev, mask);
      auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", masked_bev).toImageMsg();
      pub_debug_bev_->publish(*debug_msg);
    }

    if (!points.empty()) {
      auto pc_msg = create_pointcloud2(points, msg->header.stamp, "base_link");
      pub_lane_base_->publish(pc_msg);
    }

    if (params_.enable_trackbar_tuning) {
      cv::Mat overlay = bgr_img.clone();
      draw_manual_points_overlay(overlay, current_manual_points());
      cv::imshow(kRawTunerWindow, overlay);
      cv::imshow(kBevWindow, bev_img);
      cv::waitKey(1);
    }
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
  static constexpr const char * kRawTunerWindow = "ipm_raw_tuner";
  static constexpr const char * kBevWindow = "ipm_bev_preview";

  IpmLaneParams params_;
  IpmGeometry geometry_;
  LaneMaskExtractor mask_extractor_;
  LanePointSampler sampler_;

  bool camera_info_received_ = false;
  bool trackbars_created_ = false;
  int img_width_ = 0;
  int img_height_ = 0;

  // trackbar values
  int tb_u0_ = 0, tb_v0_ = 0;
  int tb_u1_ = 0, tb_v1_ = 0;
  int tb_u2_ = 0, tb_v2_ = 0;
  int tb_u3_ = 0, tb_v3_ = 0;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_base_;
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