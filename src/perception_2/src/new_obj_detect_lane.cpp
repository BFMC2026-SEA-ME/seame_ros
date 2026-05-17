#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <builtin_interfaces/msg/time.hpp>

#include <algorithm>
#include <condition_variable>
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "perception_2/yolo_depth_processor.hpp"
#include "perception_2/yolo_frame_transform.hpp"
#include "perception_2/yolo_fusion_config.hpp"
#include "perception_2/yolo_trt.hpp"

namespace
{

rclcpp::Time to_rclcpp_time(const builtin_interfaces::msg::Time & stamp)
{
  return rclcpp::Time(stamp);
}

double abs_dt_sec(
  const builtin_interfaces::msg::Time & lhs,
  const builtin_interfaces::msg::Time & rhs)
{
  return std::abs((to_rclcpp_time(lhs) - to_rclcpp_time(rhs)).seconds());
}

void register_owner_z(
  cv::Mat & owner,
  const cv::Rect & bbox,
  float roi_ratio,
  float rough_z)
{
  if (!std::isfinite(rough_z)) {
    return;
  }
  if (owner.empty() || owner.type() != CV_32FC1) {
    return;
  }
  const cv::Rect clipped = bbox & cv::Rect(0, 0, owner.cols, owner.rows);
  if (clipped.area() <= 0) {
    return;
  }

  const float r = std::clamp(roi_ratio, 0.1f, 1.0f);
  const int rw = std::max(2, static_cast<int>(clipped.width * r));
  const int rh = std::max(2, static_cast<int>(clipped.height * r));
  const int rx = clipped.x + clipped.width / 2 - rw / 2;
  const int ry = clipped.y + clipped.height / 2 - rh / 2;
  const cv::Rect roi =
    cv::Rect(rx, ry, rw, rh) & cv::Rect(0, 0, owner.cols, owner.rows);
  if (roi.area() <= 0) {
    return;
  }

  cv::Mat sub = owner(roi);
  cv::min(sub, cv::Scalar(rough_z), sub);
}

enum class TrafficLightColor : int
{
  Unknown = -1,
  Red = 0,
  Yellow = 1,
  Green = 2,
};

// Classify the dominant lamp color inside `roi_bgr` using HSV thresholds + vertical
// position weights (top=red, middle=yellow, bottom=green). Mirrors
// `classify_light_color` in scripts/traffic_light_video_detect.py.
TrafficLightColor classify_light_color(const cv::Mat & roi_bgr, double score_threshold)
{
  if (roi_bgr.empty()) {
    return TrafficLightColor::Unknown;
  }

  cv::Mat blurred;
  cv::GaussianBlur(roi_bgr, blurred, cv::Size(5, 5), 0.0);

  cv::Mat hsv;
  cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);

  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);  // H, S, V (CV_8U each)

  cv::Mat sat_bright = (ch[1] >= 70) & (ch[2] >= 110);
  if (cv::countNonZero(sat_bright) == 0) {
    return TrafficLightColor::Unknown;
  }

  cv::Mat red_mask = (((ch[0] <= 12) | (ch[0] >= 168)) & sat_bright);
  cv::Mat yellow_mask = (((ch[0] >= 15) & (ch[0] <= 40)) & sat_bright);
  cv::Mat green_mask = (((ch[0] >= 40) & (ch[0] <= 95)) & sat_bright);

  // Vertical position weights — Python uses three step regions.
  // top region (0~1/3): red 1.0, yellow 0.25, green 0.10
  // mid region (1/3~2/3): red 0.35, yellow 1.0, green 0.35
  // bot region (2/3~1): red 0.10, yellow 0.25, green 1.0
  const int h = roi_bgr.rows;
  const int w = roi_bgr.cols;
  cv::Mat top_w = cv::Mat::zeros(h, w, CV_32FC1);
  cv::Mat mid_w = cv::Mat::zeros(h, w, CV_32FC1);
  cv::Mat bot_w = cv::Mat::zeros(h, w, CV_32FC1);
  for (int y = 0; y < h; ++y) {
    const float yf = static_cast<float>(y) / static_cast<float>(std::max(1, h));
    float tw, mw, bw;
    if (yf < 1.0f / 3.0f) {
      tw = 1.0f; mw = 0.25f; bw = 0.10f;
    } else if (yf < 2.0f / 3.0f) {
      tw = 0.35f; mw = 1.0f; bw = 0.35f;
    } else {
      tw = 0.10f; mw = 0.25f; bw = 1.0f;
    }
    top_w.row(y).setTo(tw);
    mid_w.row(y).setTo(mw);
    bot_w.row(y).setTo(bw);
  }

  cv::Mat s_f, v_f;
  ch[1].convertTo(s_f, CV_32FC1, 1.0 / 255.0);
  ch[2].convertTo(v_f, CV_32FC1, 1.0 / 255.0);
  cv::Mat pixel_weight = s_f.mul(v_f);

  auto color_score = [&](const cv::Mat & mask, const cv::Mat & pos_w) -> double {
    cv::Mat mask_f;
    mask.convertTo(mask_f, CV_32FC1, 1.0 / 255.0);
    cv::Mat contrib = mask_f.mul(pos_w).mul(pixel_weight);
    return cv::sum(contrib)[0];
  };

  const double red_score = color_score(red_mask, top_w);
  const double yellow_score = color_score(yellow_mask, mid_w);
  const double green_score = color_score(green_mask, bot_w);

  double best = red_score;
  TrafficLightColor best_color = TrafficLightColor::Red;
  if (yellow_score > best) {
    best = yellow_score;
    best_color = TrafficLightColor::Yellow;
  }
  if (green_score > best) {
    best = green_score;
    best_color = TrafficLightColor::Green;
  }
  if (best < score_threshold) {
    return TrafficLightColor::Unknown;
  }
  return best_color;
}

}  // namespace

class YoloPathFusionNode : public rclcpp::Node
{
public:
  YoloPathFusionNode()
  : Node("yolo_path_fusion_node")
  {
    cfg_ = load_yolo_fusion_config(*this);
    if (cfg_.engine_path.empty()) {
      throw std::runtime_error(
        "engine_path is empty. Set the ROS parameter 'engine_path' or the MODEL_ENGINE_PATH environment variable.");
    }

    yolo_ = std::make_unique<YoloTRT>(
      cfg_.engine_path,
      static_cast<float>(cfg_.score_threshold),
      static_cast<float>(cfg_.nms_threshold),
      cfg_.top_k);

    depth_processor_ = std::make_unique<YoloDepthProcessor>(cfg_);
    frame_transform_ = YoloFrameTransform(
      cfg_.cam_height,
      cfg_.cam_pitch,
      cfg_.cam_x,
      cfg_.cam_y,
      cfg_.cam_z);
    base_filter_ = BaseLinkFilter(
      cfg_.use_base_link_filter,
      cfg_.use_base_link_z_filter,
      cfg_.min_base_x_m,
      cfg_.max_base_x_m,
      cfg_.min_base_y_m,
      cfg_.max_base_y_m,
      cfg_.min_base_z_m,
      cfg_.max_base_z_m);

    auto qos_sensor = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    auto low_latency_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    sub_rgb_ = create_subscription<RgbMsg>(
      cfg_.rgb_topic,
      qos_sensor,
      std::bind(&YoloPathFusionNode::on_rgb, this, std::placeholders::_1));
    sub_depth_ = create_subscription<DepthMsg>(
      cfg_.depth_topic,
      qos_sensor,
      std::bind(&YoloPathFusionNode::on_depth, this, std::placeholders::_1));
    sub_caminfo_ = create_subscription<CameraInfoMsg>(
      cfg_.camera_info_topic,
      qos_sensor,
      std::bind(&YoloPathFusionNode::on_camera_info, this, std::placeholders::_1));

    if (cfg_.publish_detections_json) {
      det_info_pub_ = create_publisher<std_msgs::msg::String>(cfg_.detections_info_topic, 10);
    }
    if (cfg_.publish_detections_msg) {
      det_msg_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(
        cfg_.detections_msg_topic, low_latency_qos);
    }
    if (cfg_.publish_detections_map || cfg_.publish_detections_map_xy) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }
    if (cfg_.publish_detections_map) {
      det_map_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(
        cfg_.detections_map_topic, 10);
    }
    if (cfg_.publish_detections_map_xy) {
      det_map_xy_pub_ = create_publisher<std_msgs::msg::String>(
        cfg_.detections_map_xy_topic, 10);
    }

    if (cfg_.publish_markers) {
      marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        cfg_.marker_topic, 10);
    }
    if (cfg_.publish_debug_image) {
      debug_img_pub_ = create_publisher<sensor_msgs::msg::Image>(
        cfg_.debug_image_topic, 10);
    }
    if (cfg_.publish_traffic_color) {
      traffic_color_pub_ = create_publisher<std_msgs::msg::Int32>(
        cfg_.traffic_color_topic, low_latency_qos);
    }

    worker_thread_ = std::thread(&YoloPathFusionNode::worker_loop, this);

    RCLCPP_INFO(
      get_logger(),
      "Yolo Perception Node Started (Base_link output only). engine_path=%s",
      cfg_.engine_path.c_str());
  }

  ~YoloPathFusionNode() override
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      stop_worker_ = true;
      worker_pending_ = true;
    }
    worker_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  using RgbMsg = sensor_msgs::msg::CompressedImage;
  using DepthMsg = sensor_msgs::msg::Image;
  using CameraInfoMsg = sensor_msgs::msg::CameraInfo;

  bool to_bgr_image(const RgbMsg::ConstSharedPtr & rgb_msg, cv::Mat & frame)
  {
    if (!rgb_msg || rgb_msg->data.empty()) {
      return false;
    }

    const cv::Mat encoded(
      1,
      static_cast<int>(rgb_msg->data.size()),
      CV_8UC1,
      const_cast<unsigned char *>(rgb_msg->data.data()));
    cv::imdecode(encoded, cv::IMREAD_COLOR, &bgr_scratch_);
    if (bgr_scratch_.empty()) {
      const char * format = rgb_msg->format.empty() ? "<unknown>" : rgb_msg->format.c_str();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Failed to decode compressed RGB image: %s", format);
      return false;
    }

    frame = bgr_scratch_;
    return true;
  }

  template<typename MsgT>
  void push_bounded(
    std::deque<typename MsgT::ConstSharedPtr> & buffer,
    const typename MsgT::ConstSharedPtr & msg)
  {
    buffer.push_back(msg);
    const size_t max_size = static_cast<size_t>(std::max(1, cfg_.frame_buffer_size));
    while (buffer.size() > max_size) {
      buffer.pop_front();
    }
  }

  void on_rgb(const RgbMsg::ConstSharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      push_bounded<RgbMsg>(rgb_buffer_, msg);
      worker_pending_ = true;
    }
    worker_cv_.notify_one();
  }

  void on_depth(const DepthMsg::ConstSharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      push_bounded<DepthMsg>(depth_buffer_, msg);
      worker_pending_ = true;
    }
    worker_cv_.notify_one();
  }

  void on_camera_info(const CameraInfoMsg::ConstSharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      latest_caminfo_ = msg;
      worker_pending_ = true;
    }
    worker_cv_.notify_one();
  }

  DepthMsg::ConstSharedPtr find_nearest_depth_locked(
    const builtin_interfaces::msg::Time & stamp) const
  {
    DepthMsg::ConstSharedPtr best_match;
    double best_dt = cfg_.sync_tolerance_sec;

    for (const auto & depth_msg : depth_buffer_) {
      const double dt = abs_dt_sec(depth_msg->header.stamp, stamp);
      if (dt <= best_dt) {
        best_dt = dt;
        best_match = depth_msg;
      }
    }

    return best_match;
  }

  void prune_buffers_locked(const builtin_interfaces::msg::Time & processed_rgb_stamp)
  {
    while (!rgb_buffer_.empty()) {
      if (to_rclcpp_time(rgb_buffer_.front()->header.stamp) <= to_rclcpp_time(processed_rgb_stamp)) {
        rgb_buffer_.pop_front();
      } else {
        break;
      }
    }

    const rclcpp::Time cutoff = to_rclcpp_time(processed_rgb_stamp) - rclcpp::Duration::from_seconds(
      std::max(0.1, cfg_.sync_tolerance_sec * 2.0));
    while (!depth_buffer_.empty()) {
      if (to_rclcpp_time(depth_buffer_.front()->header.stamp) < cutoff) {
        depth_buffer_.pop_front();
      } else {
        break;
      }
    }
  }

  bool finalize_processed_rgb_locked(const builtin_interfaces::msg::Time & processed_rgb_stamp)
  {
    last_processed_rgb_stamp_ = processed_rgb_stamp;
    have_last_processed_rgb_ = true;
    prune_buffers_locked(processed_rgb_stamp);
    if (!rgb_buffer_.empty()) {
      const auto latest_rgb_time = to_rclcpp_time(rgb_buffer_.back()->header.stamp);
      if (latest_rgb_time > to_rclcpp_time(last_processed_rgb_stamp_)) {
        worker_pending_ = true;
      }
    }
    return worker_pending_;
  }

  void worker_loop()
  {
    while (rclcpp::ok()) {
      RgbMsg::ConstSharedPtr rgb_msg;
      DepthMsg::ConstSharedPtr depth_msg;
      CameraInfoMsg::ConstSharedPtr caminfo_msg;
      bool notify_worker = false;
      bool skip_inference = false;

      {
        std::unique_lock<std::mutex> lock(data_mutex_);
        worker_cv_.wait(lock, [&]() {
          return stop_worker_ || worker_pending_;
        });

        if (stop_worker_) {
          break;
        }

        worker_pending_ = false;

        if (rgb_buffer_.empty() || depth_buffer_.empty() || !latest_caminfo_) {
          continue;
        }

        rgb_msg = rgb_buffer_.back();
        if (
          have_last_processed_rgb_ &&
          to_rclcpp_time(rgb_msg->header.stamp) <= to_rclcpp_time(last_processed_rgb_stamp_))
        {
          continue;
        }

        depth_msg = find_nearest_depth_locked(rgb_msg->header.stamp);
        if (!depth_msg) {
          continue;
        }

        caminfo_msg = latest_caminfo_;
        ++seen_rgb_frames_;
        skip_inference =
          cfg_.process_every_n_frames > 1 &&
          ((seen_rgb_frames_ - 1U) % static_cast<size_t>(cfg_.process_every_n_frames)) != 0U;
        if (skip_inference) {
          notify_worker = finalize_processed_rgb_locked(rgb_msg->header.stamp);
        }
      }

      if (skip_inference) {
        if (notify_worker) {
          worker_cv_.notify_one();
        }
        continue;
      }

      process_frame(rgb_msg, depth_msg, caminfo_msg);

      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        notify_worker = finalize_processed_rgb_locked(rgb_msg->header.stamp);
      }

      if (notify_worker) {
        worker_cv_.notify_one();
      }
    }
  }

  void process_frame(
    const RgbMsg::ConstSharedPtr & rgb_msg,
    const DepthMsg::ConstSharedPtr & depth_msg,
    const CameraInfoMsg::ConstSharedPtr & caminfo_msg)
  {
    const bool wants_det_json =
      cfg_.publish_detections_json &&
      det_info_pub_ &&
      det_info_pub_->get_subscription_count() > 0U;
    const bool wants_det_msg =
      cfg_.publish_detections_msg &&
      det_msg_pub_ &&
      det_msg_pub_->get_subscription_count() > 0U;
    const bool wants_det_map =
      cfg_.publish_detections_map &&
      det_map_pub_ &&
      det_map_pub_->get_subscription_count() > 0U;
    const bool wants_det_map_xy =
      cfg_.publish_detections_map_xy &&
      det_map_xy_pub_ &&
      det_map_xy_pub_->get_subscription_count() > 0U;
    const bool wants_markers =
      cfg_.publish_markers &&
      marker_pub_ &&
      marker_pub_->get_subscription_count() > 0U;
    const bool wants_debug_image =
      cfg_.publish_debug_image &&
      debug_img_pub_ &&
      debug_img_pub_->get_subscription_count() > 0U;
    const bool wants_traffic_color =
      cfg_.publish_traffic_color &&
      traffic_color_pub_ &&
      traffic_color_pub_->get_subscription_count() > 0U;
    const bool needs_processing =
      wants_det_json || wants_det_msg || wants_det_map || wants_det_map_xy ||
      wants_markers || wants_debug_image || wants_traffic_color;
    if (!needs_processing) {
      return;
    }

    cv::Mat frame;
    cv::Mat depth;
    if (!to_bgr_image(rgb_msg, frame)) {
      return;
    }
    if (!depth_processor_->to_depth_view(depth_msg, depth)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Unsupported depth encoding or empty depth image: %s",
        depth_msg ? depth_msg->encoding.c_str() : "<null>");
      return;
    }

    const double fx = caminfo_msg->k[0];
    const double fy = caminfo_msg->k[4];
    const double cx = caminfo_msg->k[2];
    const double cy = caminfo_msg->k[5];
    if (fx < 1e-3 || fy < 1e-3) {
      return;
    }

    auto dets = yolo_->infer(frame);

    visualization_msgs::msg::MarkerArray marker_array;
    if (wants_markers) {
      visualization_msgs::msg::Marker clear;
      clear.action = visualization_msgs::msg::Marker::DELETEALL;
      marker_array.markers.push_back(clear);
    }

    std::ostringstream ss;
    bool first = true;
    if (wants_det_json) {
      ss << "[";
    }

    vision_msgs::msg::Detection3DArray det_array;
    if (wants_det_msg) {
      det_array.header.stamp = rgb_msg->header.stamp;
      det_array.header.frame_id = cfg_.base_frame;
      det_array.detections.reserve(dets.size());
    }

    geometry_msgs::msg::TransformStamped tf_base_to_map;
    bool have_tf_map = false;
    tf2::Transform tf_base_to_map_tf;
    vision_msgs::msg::Detection3DArray det_map_array;
    std::ostringstream map_xy_ss;
    bool map_xy_has_data = false;
    if ((wants_det_map || wants_det_map_xy) && tf_buffer_) {
      try {
        if (cfg_.use_tf_latest) {
          tf_base_to_map = tf_buffer_->lookupTransform(
            cfg_.map_frame, cfg_.base_frame, tf2::TimePointZero);
        } else {
          tf_base_to_map = tf_buffer_->lookupTransform(
            cfg_.map_frame, cfg_.base_frame, rclcpp::Time(rgb_msg->header.stamp));
        }
        have_tf_map = true;
        tf2::fromMsg(tf_base_to_map.transform, tf_base_to_map_tf);
        det_map_array.header.stamp = rgb_msg->header.stamp;
        det_map_array.header.frame_id = cfg_.map_frame;
        if (wants_det_map) {
          det_map_array.detections.reserve(dets.size());
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "TF lookup failed (%s -> %s): %s",
          cfg_.base_frame.c_str(), cfg_.map_frame.c_str(), ex.what());
      }
    }

    cv::Mat debug_frame;
    if (wants_debug_image) {
      debug_frame = frame.clone();
    }

    const bool occlusion_on = cfg_.enable_occlusion_mask && dets.size() >= 2U;

    cv::Mat * owner_ptr = nullptr;
    if (occlusion_on) {
      if (
        owner_z_.empty() ||
        owner_z_.cols != depth.cols ||
        owner_z_.rows != depth.rows ||
        owner_z_.type() != CV_32FC1)
      {
        owner_z_ = cv::Mat(
          depth.rows, depth.cols, CV_32FC1,
          cv::Scalar(std::numeric_limits<float>::max()));
      } else {
        owner_z_.setTo(std::numeric_limits<float>::max());
      }
      owner_ptr = &owner_z_;
    }

    det_rough_z_.assign(dets.size(), std::numeric_limits<float>::quiet_NaN());
    if (occlusion_on) {
      for (size_t i = 0; i < dets.size(); ++i) {
        det_rough_z_[i] = depth_processor_->estimate_rough_depth(
          depth,
          dets[i].box,
          static_cast<float>(cfg_.rough_depth_roi_ratio),
          static_cast<float>(cfg_.rough_depth_lower_percentile));
      }
    }

    det_order_.resize(dets.size());
    std::iota(det_order_.begin(), det_order_.end(), static_cast<size_t>(0));
    if (occlusion_on) {
      std::stable_sort(
        det_order_.begin(), det_order_.end(),
        [&](size_t a, size_t b) {
          const float za = det_rough_z_[a];
          const float zb = det_rough_z_[b];
          const bool nan_a = std::isnan(za);
          const bool nan_b = std::isnan(zb);
          if (nan_a && nan_b) {
            return a < b;
          }
          if (nan_a) {
            return false;
          }
          if (nan_b) {
            return true;
          }
          if (za != zb) {
            return za < zb;
          }
          return a < b;
        });
    }

    struct PerDetResult
    {
      bool valid{false};
      float Xb{0.0f};
      float Yb{0.0f};
      float Zb{0.0f};
      YoloDepthProcessor::DepthResult depth_res;
    };
    std::vector<PerDetResult> per_det(dets.size());

    const float margin_m = static_cast<float>(cfg_.mask_depth_margin_m);
    const float register_roi_ratio = static_cast<float>(cfg_.roi_ratio);

    for (size_t order_i = 0; order_i < det_order_.size(); ++order_i) {
      const size_t i = det_order_[order_i];
      const auto & det = dets[i];

      const float my_rough = occlusion_on
        ? det_rough_z_[i]
        : std::numeric_limits<float>::quiet_NaN();

      auto depth_res = depth_processor_->estimate(
        depth,
        det.box,
        depth_processor_->min_samples_for_class(det.class_id),
        fx, fy, cx, cy,
        owner_ptr,
        my_rough,
        margin_m);

      if (wants_debug_image) {
        cv::rectangle(debug_frame, det.box, cv::Scalar(0, 255, 0), 2);
        if (depth_res.roi.area() > 0) {
          cv::rectangle(debug_frame, depth_res.roi, cv::Scalar(0, 0, 255), 2);
        }
        if (depth_res.valid) {
          std::ostringstream zss;
          zss << std::fixed << std::setprecision(2) << depth_res.z_m << "m";
          cv::putText(
            debug_frame,
            zss.str(),
            cv::Point(det.box.x, std::max(0, det.box.y - 6)),
            cv::FONT_HERSHEY_SIMPLEX,
            0.5,
            cv::Scalar(255, 255, 0),
            1);

          std::ostringstream mss;
          mss << depth_res.repr_mode_used
              << " c=" << depth_res.candidate_count
              << " n=" << depth_res.near_x_count
              << " xmin=" << std::fixed << std::setprecision(2) << depth_res.x_min_m;
          cv::putText(
            debug_frame,
            mss.str(),
            cv::Point(det.box.x, std::max(0, det.box.y - 22)),
            cv::FONT_HERSHEY_SIMPLEX,
            0.42,
            cv::Scalar(0, 255, 255),
            1);

          cv::circle(
            debug_frame,
            cv::Point(
              static_cast<int>(std::round(depth_res.u)),
              static_cast<int>(std::round(depth_res.v))),
            3,
            cv::Scalar(0, 255, 255),
            -1);
        }
      }

      if (!depth_res.valid) {
        continue;
      }

      float Xb = 0.0f;
      float Yb = 0.0f;
      float Zb = 0.0f;
      if (depth_res.has_base_rep) {
        Xb = depth_res.x_rep_m;
        Yb = depth_res.y_rep_m;
        Zb = depth_res.z_rep_m;
      } else {
        float Xo = static_cast<float>((depth_res.u - cx) / fx * depth_res.z_m);
        float Yo = static_cast<float>((depth_res.v - cy) / fy * depth_res.z_m);
        float Zo = depth_res.z_m;
        frame_transform_.optical_to_base(Xo, Yo, Zo, Xb, Yb, Zb);
      }

      if (!base_filter_.passes(Xb, Yb, Zb)) {
        continue;
      }

      if (occlusion_on) {
        register_owner_z(owner_z_, det.box, register_roi_ratio, my_rough);
      }

      per_det[i].valid = true;
      per_det[i].Xb = Xb;
      per_det[i].Yb = Yb;
      per_det[i].Zb = Zb;
      per_det[i].depth_res = depth_res;
    }

    for (size_t i = 0; i < dets.size(); ++i) {
      if (!per_det[i].valid) {
        continue;
      }
      const auto & det = dets[i];
      const auto & pdr = per_det[i];
      const float Xb = pdr.Xb;
      const float Yb = pdr.Yb;
      const float Zb = pdr.Zb;

      if (wants_det_msg) {
        vision_msgs::msg::Detection3D det_msg;
        det_msg.header = det_array.header;

        vision_msgs::msg::ObjectHypothesisWithPose hyp;
        hyp.hypothesis.class_id = std::to_string(det.class_id);
        hyp.hypothesis.score = det.score;
        hyp.pose.pose.position.x = Xb;
        hyp.pose.pose.position.y = Yb;
        hyp.pose.pose.position.z = Zb;
        hyp.pose.pose.orientation.w = 1.0;
        det_msg.results.push_back(hyp);

        det_msg.bbox.center.position.x = Xb;
        det_msg.bbox.center.position.y = Yb;
        det_msg.bbox.center.position.z = Zb;
        det_msg.bbox.center.orientation.w = 1.0;
        det_msg.bbox.size.x = 0.1;
        det_msg.bbox.size.y = 0.1;
        det_msg.bbox.size.z = 0.1;

        det_array.detections.push_back(det_msg);
      }

      if (have_tf_map && (wants_det_map || wants_det_map_xy)) {
        const tf2::Vector3 map_pt = tf_base_to_map_tf * tf2::Vector3(Xb, Yb, Zb);
        const double map_x = map_pt.x();
        const double map_y = map_pt.y();
        const double map_z = map_pt.z();

        if (wants_det_map) {
          vision_msgs::msg::Detection3D det_map;
          det_map.header = det_map_array.header;

          vision_msgs::msg::ObjectHypothesisWithPose hyp_map;
          hyp_map.hypothesis.class_id = std::to_string(det.class_id);
          hyp_map.hypothesis.score = det.score;
          hyp_map.pose.pose.position.x = map_x;
          hyp_map.pose.pose.position.y = map_y;
          hyp_map.pose.pose.position.z = map_z;
          hyp_map.pose.pose.orientation.w = 1.0;
          det_map.results.push_back(hyp_map);

          det_map.bbox.center.position.x = map_x;
          det_map.bbox.center.position.y = map_y;
          det_map.bbox.center.position.z = map_z;
          det_map.bbox.center.orientation.w = 1.0;
          det_map.bbox.size.x = 0.1;
          det_map.bbox.size.y = 0.1;
          det_map.bbox.size.z = 0.1;

          det_map_array.detections.push_back(det_map);
        }
        if (wants_det_map_xy) {
          if (map_xy_has_data) {
            map_xy_ss << "\n";
          }
          map_xy_ss << det.class_id << ","
                    << std::fixed << std::setprecision(1)
                    << map_x << ","
                    << map_y;
          map_xy_has_data = true;
        }
      }

      if (wants_det_json) {
        if (!first) {
          ss << ",";
        }
        first = false;

        ss << "{";
        ss << "\"class_id\":" << det.class_id << ",";
        ss << "\"score\":" << std::fixed << std::setprecision(3) << det.score << ",";
        ss << "\"base_link_xyz_m\":{";
        ss << "\"x\":" << Xb << ",";
        ss << "\"y\":" << Yb << ",";
        ss << "\"z\":" << Zb;
        ss << "},";
        ss << "\"samples\":" << pdr.depth_res.samples << ",";
        ss << "\"masked_pixels\":" << pdr.depth_res.masked_pixels << ",";
        ss << "\"rough_z\":";
        if (std::isfinite(pdr.depth_res.rough_z)) {
          ss << pdr.depth_res.rough_z;
        } else {
          ss << "null";
        }
        ss << ",\"repr_mode\":\"" << pdr.depth_res.repr_mode_used << "\"";
        ss << "}";
      }

      if (wants_markers) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = rgb_msg->header.stamp;
        m.header.frame_id = cfg_.base_frame;
        m.ns = "yolo_objects";
        m.id = static_cast<int>(marker_array.markers.size());
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = Xb;
        m.pose.position.y = Yb;
        m.pose.position.z = Zb;
        m.scale.x = 0.15;
        m.scale.y = 0.15;
        m.scale.z = 0.15;
        m.color.a = 0.9;
        if (det.class_id == 12) {
          m.color.r = 0.0;
          m.color.g = 1.0;
          m.color.b = 0.0;
        } else if (det.class_id == 0) {
          m.color.r = 1.0;
          m.color.g = 0.0;
          m.color.b = 0.0;
        } else {
          m.color.r = 0.0;
          m.color.g = 0.0;
          m.color.b = 1.0;
        }
        m.lifetime = rclcpp::Duration::from_seconds(0.2);
        marker_array.markers.push_back(m);
      }
    }

    // Traffic light color publish — pick representative LIGHTS by Xb (forward
    // distance) and HSV-classify its bbox. Published BEFORE detection messages
    // so downstream callbacks have the latest color when they consume the
    // matching /yolo/detections frame.
    if (wants_traffic_color) {
      int representative_color = static_cast<int>(TrafficLightColor::Unknown);
      bool have_representative = false;
      float best_x = std::numeric_limits<float>::infinity();
      float best_range = std::numeric_limits<float>::infinity();
      int best_area = -1;
      const int frame_w = frame.cols;
      const int frame_h = frame.rows;
      const double crop_ratio = cfg_.traffic_color_inner_crop_ratio;
      const int min_px = cfg_.traffic_color_min_box_px;

      for (size_t i = 0; i < dets.size(); ++i) {
        const auto & det = dets[i];
        if (det.class_id != cfg_.traffic_light_class_id) {
          continue;
        }
        if (!per_det[i].valid) {
          continue;
        }

        // Inner crop to suppress housing/background pixels.
        const int crop_w = std::max(1, static_cast<int>(std::round(det.box.width * crop_ratio)));
        const int crop_h = std::max(1, static_cast<int>(std::round(det.box.height * crop_ratio)));
        const int crop_x = det.box.x + (det.box.width - crop_w) / 2;
        const int crop_y = det.box.y + (det.box.height - crop_h) / 2;
        cv::Rect roi = cv::Rect(crop_x, crop_y, crop_w, crop_h) &
          cv::Rect(0, 0, frame_w, frame_h);
        if (roi.width < min_px || roi.height < min_px) {
          continue;
        }

        const TrafficLightColor color = classify_light_color(
          frame(roi), cfg_.traffic_color_score_threshold);
        if (color == TrafficLightColor::Unknown) {
          continue;
        }

        const float x = per_det[i].Xb;
        const float range =
          std::hypot(per_det[i].Xb, per_det[i].Yb);
        const int area = det.box.area();

        bool pick = false;
        if (!have_representative) {
          pick = true;
        } else if (x < best_x) {
          pick = true;
        } else if (x == best_x) {
          if (range < best_range) {
            pick = true;
          } else if (range == best_range && area > best_area) {
            pick = true;
          }
        }
        if (pick) {
          representative_color = static_cast<int>(color);
          have_representative = true;
          best_x = x;
          best_range = range;
          best_area = area;
        }
      }

      std_msgs::msg::Int32 color_msg;
      color_msg.data = representative_color;  // -1 / 0 / 1 / 2
      traffic_color_pub_->publish(color_msg);
    }

    if (wants_det_json) {
      ss << "]";
      std_msgs::msg::String info_msg;
      info_msg.data = ss.str();
      det_info_pub_->publish(info_msg);
    }

    if (wants_det_msg) {
      det_msg_pub_->publish(det_array);
    }
    if (wants_det_map && have_tf_map) {
      det_map_pub_->publish(det_map_array);
    }
    if (wants_det_map_xy && have_tf_map && map_xy_has_data) {
      std_msgs::msg::String map_xy_msg;
      map_xy_msg.data = map_xy_ss.str();
      det_map_xy_pub_->publish(map_xy_msg);
    }

    if (wants_markers) {
      marker_pub_->publish(marker_array);
    }

    if (wants_debug_image) {
      cv_bridge::CvImage out;
      out.header = rgb_msg->header;
      out.encoding = "bgr8";
      out.image = debug_frame;
      debug_img_pub_->publish(*out.toImageMsg());
    }
  }

  std::unique_ptr<YoloTRT> yolo_;
  std::unique_ptr<YoloDepthProcessor> depth_processor_;

  YoloFusionConfig cfg_;
  YoloFrameTransform frame_transform_;
  BaseLinkFilter base_filter_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<RgbMsg>::SharedPtr sub_rgb_;
  rclcpp::Subscription<DepthMsg>::SharedPtr sub_depth_;
  rclcpp::Subscription<CameraInfoMsg>::SharedPtr sub_caminfo_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr det_info_pub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr det_msg_pub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr det_map_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr det_map_xy_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr traffic_color_pub_;
  cv::Mat bgr_scratch_;

  std::mutex data_mutex_;
  std::condition_variable worker_cv_;
  std::deque<RgbMsg::ConstSharedPtr> rgb_buffer_;
  std::deque<DepthMsg::ConstSharedPtr> depth_buffer_;
  CameraInfoMsg::ConstSharedPtr latest_caminfo_;
  builtin_interfaces::msg::Time last_processed_rgb_stamp_;
  bool have_last_processed_rgb_{false};
  bool worker_pending_{false};
  bool stop_worker_{false};
  size_t seen_rgb_frames_{0};
  std::thread worker_thread_;

  cv::Mat owner_z_;
  std::vector<size_t> det_order_;
  std::vector<float> det_rough_z_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<YoloPathFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(
      rclcpp::get_logger("new_obj_detect_lane_node"),
      "Startup failed: %s", e.what());
  } catch (...) {
    RCLCPP_FATAL(
      rclcpp::get_logger("new_obj_detect_lane_node"),
      "Startup failed with an unknown exception");
  }

  rclcpp::shutdown();
  return 1;
}
