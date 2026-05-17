// tracking_node: subscribes to /yolo/detections (Detection3DArray), runs
// SimpleTracker, and publishes /perception/tracked_objects
// (seame_msgs/TrackedObjectArray).
//
// Phase 1+: detection은 base_link(또는 camera frame)로 오므로, Kalman을 돌리기
// 전에 TF로 world frame (map)으로 변환한다. 그래야 자차 움직임과 무관하게
// 정지 장애물의 track position이 흔들리지 않는다.
//
// 변환 실패(TF 미수신, extrapolation 등) 시 detection을 drop하고 로그만 남긴다.
// 안전하지 않은 base_link tracking으로 silently fallback하지 않는다.
#include <rclcpp/rclcpp.hpp>

#include <vision_msgs/msg/detection3_d_array.hpp>
#include <seame_msgs/msg/tracked_object.hpp>
#include <seame_msgs/msg/tracked_object_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "perception_2/simple_tracker.hpp"

#include <memory>
#include <string>
#include <vector>

namespace perception_2 {

class TrackingNode : public rclcpp::Node
{
public:
  TrackingNode()
  : rclcpp::Node("tracking_node")
  {
    // Topics / frames.
    detections_topic_ =
      declare_parameter<std::string>("detections_topic", "/yolo/detections");
    tracked_topic_ =
      declare_parameter<std::string>("tracked_objects_topic",
                                      "/perception/tracked_objects");
    world_frame_ =
      declare_parameter<std::string>("world_frame", "map");
    tf_lookup_timeout_sec_ =
      declare_parameter<double>("tf_lookup_timeout_sec", 0.05);

    // Global tracker config.
    TrackerConfig cfg;
    cfg.process_noise_std =
      static_cast<float>(declare_parameter<double>("process_noise_std", 1.0));
    cfg.measurement_noise_base =
      static_cast<float>(declare_parameter<double>("measurement_noise_base", 0.05));
    cfg.measurement_noise_range_slope =
      static_cast<float>(
        declare_parameter<double>("measurement_noise_range_slope", 0.03));
    cfg.max_jump_per_frame_m =
      static_cast<float>(declare_parameter<double>("max_jump_per_frame_m", 0.50));

    // CAR-specific parameters (Phase 1 tracks CAR only). 신 YOLO 모델 CAR=10.
    car_class_id_ = declare_parameter<int>("car.class_id", 10);
    ClassParams car;
    car.association_radius_m =
      static_cast<float>(declare_parameter<double>("car.association_radius_m", 0.30));
    car.max_misses_before_drop =
      declare_parameter<int>("car.max_misses_before_drop", 10);
    car.cumulative_conf_confirm =
      static_cast<float>(
        declare_parameter<double>("car.cumulative_conf_confirm", 1.5));
    car.cumulative_conf_max =
      static_cast<float>(declare_parameter<double>("car.cumulative_conf_max", 5.0));
    car.box_size_x =
      static_cast<float>(declare_parameter<double>("car.box_size_x", 0.37));
    car.box_size_y =
      static_cast<float>(declare_parameter<double>("car.box_size_y", 0.20));
    car.box_size_z =
      static_cast<float>(declare_parameter<double>("car.box_size_z", 0.18));
    car.track_velocity = true;
    cfg.class_params[car_class_id_] = car;

    conf_confirm_threshold_ = car.cumulative_conf_confirm;

    car_class_name_ =
      declare_parameter<std::string>("car.class_name", "car");

    tracker_ = std::make_unique<SimpleTracker>(cfg);

    // TF.
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ROS I/O.
    sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      detections_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
      std::bind(&TrackingNode::on_detections, this, std::placeholders::_1));

    pub_ = create_publisher<seame_msgs::msg::TrackedObjectArray>(
      tracked_topic_, rclcpp::QoS(10));

    RCLCPP_INFO(
      get_logger(),
      "tracking_node started. sub=%s pub=%s world_frame=%s car_class_id=%d confirm=%.2f",
      detections_topic_.c_str(),
      tracked_topic_.c_str(),
      world_frame_.c_str(),
      car_class_id_,
      static_cast<double>(conf_confirm_threshold_));
  }

private:
  // detection point (x,y,z in source_frame at stamp) → world_frame_ 변환.
  // 성공 시 out_x/out_y 채우고 true. 실패(TF 미수신/extrapolation/등)는 false.
  bool transform_to_world(
    const std::string & source_frame,
    const rclcpp::Time & stamp,
    double x, double y, double z,
    double & out_x, double & out_y) const
  {
    if (source_frame == world_frame_) {
      out_x = x;
      out_y = y;
      return true;
    }
    geometry_msgs::msg::PointStamped in;
    in.header.frame_id = source_frame;
    in.header.stamp = stamp;
    in.point.x = x;
    in.point.y = y;
    in.point.z = z;
    geometry_msgs::msg::PointStamped out;
    try {
      tf_buffer_->transform(
        in, out, world_frame_,
        tf2::durationFromSec(tf_lookup_timeout_sec_));
    } catch (const tf2::TransformException & ex) {
      return false;
    }
    out_x = out.point.x;
    out_y = out.point.y;
    return true;
  }

  void on_detections(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    const std::string source_frame =
      msg->header.frame_id.empty() ? std::string("base_link") : msg->header.frame_id;
    const rclcpp::Time stamp(msg->header.stamp);

    std::vector<TrackDetection> dets;
    dets.reserve(msg->detections.size());

    int n_tf_failed = 0;
    for (const auto & d : msg->detections) {
      if (d.results.empty()) {
        continue;
      }
      const auto & hyp = d.results[0].hypothesis;

      int class_id = 0;
      try {
        class_id = std::stoi(hyp.class_id);
      } catch (...) {
        continue;
      }

      // base_link/camera → world_frame 변환.
      double wx = 0.0, wy = 0.0;
      if (!transform_to_world(
            source_frame, stamp,
            d.bbox.center.position.x,
            d.bbox.center.position.y,
            d.bbox.center.position.z,
            wx, wy))
      {
        ++n_tf_failed;
        continue;
      }

      TrackDetection td;
      td.class_id = class_id;
      td.confidence = static_cast<float>(hyp.score);
      td.x = static_cast<float>(wx);
      td.y = static_cast<float>(wy);
      td.z = static_cast<float>(d.bbox.center.position.z);
      td.size_x = static_cast<float>(d.bbox.size.x);
      td.size_y = static_cast<float>(d.bbox.size.y);
      td.size_z = static_cast<float>(d.bbox.size.z);
      dets.push_back(td);
    }

    if (n_tf_failed > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "TF %s->%s failed for %d detection(s); dropped.",
        source_frame.c_str(), world_frame_.c_str(), n_tf_failed);
    }

    tracker_->update(dets, stamp);

    // Publish — positions in world_frame_.
    seame_msgs::msg::TrackedObjectArray out;
    out.header = msg->header;
    out.header.frame_id = world_frame_;

    for (const auto & t : tracker_->tracks()) {
      seame_msgs::msg::TrackedObject obj;
      obj.header = out.header;
      obj.id = t.id;
      obj.class_id = t.class_id;
      obj.class_name =
        (t.class_id == car_class_id_) ? car_class_name_ : t.class_name;
      obj.hits = t.hits;
      obj.misses = t.misses_since_update;
      obj.cumulative_confidence = t.cumulative_confidence;
      obj.last_confidence = t.last_confidence;
      obj.is_confirmed = t.is_confirmed(conf_confirm_threshold_);

      obj.position.x = t.px();
      obj.position.y = t.py();
      obj.position.z = 0.0;
      obj.velocity.x = t.vx();
      obj.velocity.y = t.vy();
      obj.velocity.z = 0.0;

      obj.size.x = t.box_x;
      obj.size.y = t.box_y;
      obj.size.z = t.box_z;

      obj.last_raw_x = t.last_raw_x;
      obj.last_raw_y = t.last_raw_y;
      obj.first_seen = t.first_seen;
      obj.last_seen = t.last_seen;

      obj.image_bbox.clear();
      obj.depth_std = 0.0f;

      out.objects.push_back(obj);
    }

    pub_->publish(out);
  }

  std::unique_ptr<SimpleTracker> tracker_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
  rclcpp::Publisher<seame_msgs::msg::TrackedObjectArray>::SharedPtr pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string detections_topic_;
  std::string tracked_topic_;
  std::string world_frame_{"map"};
  double tf_lookup_timeout_sec_{0.05};
  int car_class_id_{10};
  std::string car_class_name_{"car"};
  float conf_confirm_threshold_{1.5f};
};

}  // namespace perception_2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<perception_2::TrackingNode>());
  rclcpp::shutdown();
  return 0;
}
