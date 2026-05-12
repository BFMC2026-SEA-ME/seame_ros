#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{
struct ProjectedPixel
{
  int u{};
  int v{};
  int bin{};
  float x{};
  float y{};
};

struct Point2
{
  float x{};
  float y{};
};
}  // namespace

class DirectMaskProjector : public rclcpp::Node
{
public:
  DirectMaskProjector()
  : Node("direct_mask_projector")
  {
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/d455f/d455f/color/camera_info");
    class_map_topic_ = declare_parameter<std::string>(
      "class_map_topic", "/lane_segmentation_perspective");
    lane_points_topic_ = declare_parameter<std::string>(
      "lane_points_topic", "/lane_points_base");
    stopline_points_topic_ = declare_parameter<std::string>(
      "stopline_points_topic", "/stopline_points_base");
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");

    cam_height_ = declare_parameter<double>("cam_height", 0.27);
    cam_pitch_ = declare_parameter<double>("cam_pitch", 0.3735);
    cam_x_ = declare_parameter<double>("cam_x", -0.042);
    cam_y_ = declare_parameter<double>("cam_y", 0.0);
    x_min_ = declare_parameter<double>("x_min", 0.0);
    x_max_ = declare_parameter<double>("x_max", 1.5);
    y_min_ = declare_parameter<double>("y_min", -0.35);
    y_max_ = declare_parameter<double>("y_max", 0.35);
    polar_bins_ = std::max(1, static_cast<int>(declare_parameter<int>("polar_bins", 120)));
    target_points_ = std::max(1, static_cast<int>(declare_parameter<int>("target_points", 150)));
    mask_width_ = std::max(1, static_cast<int>(declare_parameter<int>("mask_width", 640)));
    mask_height_ = std::max(1, static_cast<int>(declare_parameter<int>("mask_height", 352)));

    point_fields_ = {make_field("x", 0), make_field("y", 4), make_field("z", 8)};
    resize_buffers();

    auto qos = rclcpp::SensorDataQoS();
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, qos,
      std::bind(&DirectMaskProjector::on_camera_info, this, std::placeholders::_1));
    sub_class_map_ = create_subscription<sensor_msgs::msg::Image>(
      class_map_topic_, qos,
      std::bind(&DirectMaskProjector::on_class_map, this, std::placeholders::_1));

    pub_lane_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(lane_points_topic_, 10);
    pub_stopline_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      stopline_points_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "direct_mask_projector ready: class_map=%s IPM disabled",
      class_map_topic_.c_str());
  }

private:
  static sensor_msgs::msg::PointField make_field(const std::string & name, uint32_t offset)
  {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    return field;
  }

  void resize_buffers()
  {
    lane_valid_.resize(static_cast<size_t>(polar_bins_), 0);
    stop_valid_.resize(static_cast<size_t>(polar_bins_), 0);
    lane_best_x_.resize(static_cast<size_t>(polar_bins_));
    stop_best_x_.resize(static_cast<size_t>(polar_bins_));
    lane_best_.resize(static_cast<size_t>(polar_bins_));
    stop_best_.resize(static_cast<size_t>(polar_bins_));
    lane_points_.reserve(static_cast<size_t>(polar_bins_));
    stop_points_.reserve(static_cast<size_t>(polar_bins_));
    sampled_points_.reserve(static_cast<size_t>(target_points_));
  }

  void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    if (lut_ready_) {
      return;
    }

    const int camera_width = static_cast<int>(msg->width);
    const int camera_height = static_cast<int>(msg->height);
    const double sx = static_cast<double>(mask_width_) / static_cast<double>(camera_width);
    const double sy = static_cast<double>(mask_height_) / static_cast<double>(camera_height);
    width_ = mask_width_;
    height_ = mask_height_;
    fx_ = msg->k[0] * sx;
    fy_ = msg->k[4] * sy;
    cx_ = msg->k[2] * sx;
    cy_ = msg->k[5] * sy;
    build_lut();
    lut_ready_ = true;

    RCLCPP_INFO(
      get_logger(),
      "camera_info received: fx=%.2f fy=%.2f size=%dx%d valid_pixels=%zu",
      fx_, fy_, width_, height_, lut_.size());
  }

  void build_lut()
  {
    lut_.clear();
    if (width_ <= 0 || height_ <= 0 || fx_ <= 0.0 || fy_ <= 0.0) {
      return;
    }

    const double sin_p = std::sin(cam_pitch_);
    const double cos_p = std::cos(cam_pitch_);
    std::vector<double> angles;
    angles.reserve(static_cast<size_t>(width_ * height_ / 2));

    for (int v = 0; v < height_; ++v) {
      const double yn = (static_cast<double>(v) - cy_) / fy_;
      const double denom = yn * cos_p + sin_p;
      if (denom <= 1e-6) {
        continue;
      }
      const double ground_x = cam_height_ * (cos_p - yn * sin_p) / denom;
      const double x_base = cam_x_ + ground_x;
      if (x_base < x_min_ || x_base > x_max_) {
        continue;
      }

      const double lateral_scale = ground_x * cos_p + cam_height_ * sin_p;
      for (int u = 0; u < width_; ++u) {
        const double xn = (static_cast<double>(u) - cx_) / fx_;
        const double y_base = cam_y_ - xn * lateral_scale;
        if (y_base < y_min_ || y_base > y_max_) {
          continue;
        }
        lut_.push_back(ProjectedPixel{
          u, v, 0, static_cast<float>(x_base), static_cast<float>(y_base)});
        angles.push_back(std::atan2(y_base, x_base));
      }
    }

    if (lut_.empty()) {
      return;
    }

    const auto [min_it, max_it] = std::minmax_element(angles.begin(), angles.end());
    const double a_min = *min_it;
    const double a_span = std::max(1e-6, *max_it - a_min);
    for (size_t i = 0; i < lut_.size(); ++i) {
      int bin = static_cast<int>(std::floor((angles[i] - a_min) / a_span * polar_bins_));
      lut_[i].bin = std::clamp(bin, 0, polar_bins_ - 1);
    }
  }

  void on_class_map(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (!lut_ready_) {
      if (!warned_no_camera_) {
        RCLCPP_WARN(get_logger(), "camera_info not received yet; skipping class maps");
        warned_no_camera_ = true;
      }
      return;
    }
    if (msg->encoding != "mono8" || static_cast<int>(msg->width) != width_ ||
      static_cast<int>(msg->height) != height_)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "expected mono8 %dx%d class map, got encoding=%s %ux%u",
        width_, height_, msg->encoding.c_str(), msg->width, msg->height);
      return;
    }

    reset_best_buffers();
    const auto * data = msg->data.data();
    const size_t step = msg->step;

    for (const auto & px : lut_) {
      const size_t idx = static_cast<size_t>(px.v) * step + static_cast<size_t>(px.u);
      if (idx >= msg->data.size()) {
        continue;
      }

      const uint8_t cls = data[idx];
      if (cls == 1) {
        update_best(px, lane_valid_, lane_best_x_, lane_best_);
      } else if (cls == 2) {
        update_best(px, stop_valid_, stop_best_x_, stop_best_);
      }
    }

    collect_points(lane_valid_, lane_best_, lane_points_);
    collect_points(stop_valid_, stop_best_, stop_points_);

    if (!lane_points_.empty()) {
      pub_lane_points_->publish(make_cloud(lane_points_, msg->header.stamp));
    }
    if (!stop_points_.empty()) {
      pub_stopline_points_->publish(make_cloud(stop_points_, msg->header.stamp));
    }
  }

  void reset_best_buffers()
  {
    std::fill(lane_valid_.begin(), lane_valid_.end(), 0);
    std::fill(stop_valid_.begin(), stop_valid_.end(), 0);
    std::fill(lane_best_x_.begin(), lane_best_x_.end(), std::numeric_limits<float>::infinity());
    std::fill(stop_best_x_.begin(), stop_best_x_.end(), std::numeric_limits<float>::infinity());
  }

  static void update_best(
    const ProjectedPixel & px,
    std::vector<uint8_t> & valid,
    std::vector<float> & best_x,
    std::vector<Point2> & best)
  {
    const size_t bin = static_cast<size_t>(px.bin);
    if (valid[bin] == 0 || px.x < best_x[bin]) {
      valid[bin] = 1;
      best_x[bin] = px.x;
      best[bin] = Point2{px.x, px.y};
    }
  }

  void collect_points(
    const std::vector<uint8_t> & valid,
    const std::vector<Point2> & best,
    std::vector<Point2> & points)
  {
    points.clear();
    for (int bin = 0; bin < polar_bins_; ++bin) {
      if (valid[static_cast<size_t>(bin)] != 0) {
        points.push_back(best[static_cast<size_t>(bin)]);
      }
    }
    if (static_cast<int>(points.size()) > target_points_) {
      downsample_points(points);
    }
  }

  void downsample_points(std::vector<Point2> & points)
  {
    sampled_points_.clear();
    sampled_points_.reserve(static_cast<size_t>(target_points_));
    const double last = static_cast<double>(points.size() - 1);
    for (int i = 0; i < target_points_; ++i) {
      const auto idx = static_cast<size_t>(std::llround(last * i / std::max(1, target_points_ - 1)));
      sampled_points_.push_back(points[std::min(idx, points.size() - 1)]);
    }
    points.swap(sampled_points_);
  }

  sensor_msgs::msg::PointCloud2 make_cloud(
    const std::vector<Point2> & points,
    const builtin_interfaces::msg::Time & stamp) const
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(points.size());
    msg.fields = point_fields_;
    msg.is_bigendian = false;
    msg.point_step = 12;
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = true;
    msg.data.resize(msg.row_step);

    uint8_t * ptr = msg.data.data();
    const float z = 0.0F;
    for (const auto & p : points) {
      std::memcpy(ptr + 0, &p.x, sizeof(float));
      std::memcpy(ptr + 4, &p.y, sizeof(float));
      std::memcpy(ptr + 8, &z, sizeof(float));
      ptr += msg.point_step;
    }
    return msg;
  }

  std::string camera_info_topic_;
  std::string class_map_topic_;
  std::string lane_points_topic_;
  std::string stopline_points_topic_;
  std::string frame_id_;

  double cam_height_{};
  double cam_pitch_{};
  double cam_x_{};
  double cam_y_{};
  double x_min_{};
  double x_max_{};
  double y_min_{};
  double y_max_{};
  int polar_bins_{};
  int target_points_{};
  int mask_width_{};
  int mask_height_{};

  int width_{};
  int height_{};
  double fx_{};
  double fy_{};
  double cx_{};
  double cy_{};
  bool lut_ready_{false};
  bool warned_no_camera_{false};

  std::vector<ProjectedPixel> lut_;
  std::vector<uint8_t> lane_valid_;
  std::vector<uint8_t> stop_valid_;
  std::vector<float> lane_best_x_;
  std::vector<float> stop_best_x_;
  std::vector<Point2> lane_best_;
  std::vector<Point2> stop_best_;
  std::vector<Point2> lane_points_;
  std::vector<Point2> stop_points_;
  std::vector<Point2> sampled_points_;
  std::vector<sensor_msgs::msg::PointField> point_fields_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_class_map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stopline_points_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DirectMaskProjector>());
  rclcpp::shutdown();
  return 0;
}
