#include <NvInfer.h>
#include <NvInferRuntime.h>
#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{
class TrtLogger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::cerr << "[TensorRT] " << msg << std::endl;
    }
  }
};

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

void check_cuda(cudaError_t err, const char * what)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
  }
}
}  // namespace

class BiSeNetTrtProjector : public rclcpp::Node
{
public:
  BiSeNetTrtProjector()
  : Node("bisenet_trt_projector")
  {
    image_topic_ = declare_parameter<std::string>(
      "image_topic", "/d455f/d455f/color/image_raw");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/d455f/d455f/color/camera_info");
    lane_points_topic_ = declare_parameter<std::string>(
      "lane_points_topic", "/lane_points_base");
    stopline_points_topic_ = declare_parameter<std::string>(
      "stopline_points_topic", "/stopline_points_base");
    class_map_topic_ = declare_parameter<std::string>(
      "class_map_topic", "/lane_segmentation_perspective");
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");

    engine_path_ = declare_parameter<std::string>("engine_path", "");
    model_width_ = std::max(1, static_cast<int>(declare_parameter<int>("model_width", 640)));
    model_height_ = std::max(1, static_cast<int>(declare_parameter<int>("model_height", 352)));
    n_classes_ = std::max(1, static_cast<int>(declare_parameter<int>("n_classes", 3)));
    process_every_n_ = std::max(1, static_cast<int>(declare_parameter<int>("process_every_n", 1)));
    profile_every_n_ = std::max(0, static_cast<int>(declare_parameter<int>("profile_every_n", 0)));
    publish_class_map_ = declare_parameter<bool>("publish_class_map", false);

    cam_height_ = declare_parameter<double>("cam_height", 0.27);
    cam_pitch_ = declare_parameter<double>("cam_pitch", 0.31);
    cam_x_ = declare_parameter<double>("cam_x", -0.042);
    cam_y_ = declare_parameter<double>("cam_y", 0.0);
    x_min_ = declare_parameter<double>("x_min", 0.0);
    x_max_ = declare_parameter<double>("x_max", 1.5);
    y_min_ = declare_parameter<double>("y_min", -0.35);
    y_max_ = declare_parameter<double>("y_max", 0.35);
    polar_bins_ = std::max(1, static_cast<int>(declare_parameter<int>("polar_bins", 120)));
    target_points_ = std::max(1, static_cast<int>(declare_parameter<int>("target_points", 150)));

    if (engine_path_.empty()) {
      throw std::runtime_error("engine_path is required for bisenet_trt_projector");
    }

    point_fields_ = {make_field("x", 0), make_field("y", 4), make_field("z", 8)};
    resize_projection_buffers();
    init_trt();

    auto qos = rclcpp::SensorDataQoS();
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, qos,
      std::bind(&BiSeNetTrtProjector::on_camera_info, this, std::placeholders::_1));
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, qos,
      std::bind(&BiSeNetTrtProjector::on_image, this, std::placeholders::_1));

    pub_lane_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(lane_points_topic_, 10);
    pub_stopline_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      stopline_points_topic_, 10);
    if (publish_class_map_) {
      pub_class_map_ = create_publisher<sensor_msgs::msg::Image>(class_map_topic_, 10);
      class_map_.resize(static_cast<size_t>(model_width_) * model_height_);
    }

    RCLCPP_INFO(
      get_logger(),
      "bisenet_trt_projector ready: input=%dx%d engine=%s",
      model_width_, model_height_, engine_path_.c_str());
  }

  ~BiSeNetTrtProjector() override
  {
    if (stream_) {
      cudaStreamDestroy(stream_);
    }
    if (d_input_) {
      cudaFree(d_input_);
    }
    if (d_output_) {
      cudaFree(d_output_);
    }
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

  void init_trt()
  {
    std::ifstream engine_file(engine_path_, std::ios::binary);
    if (!engine_file) {
      throw std::runtime_error("failed to open TensorRT engine: " + engine_path_);
    }
    engine_file.seekg(0, std::ios::end);
    const size_t engine_size = static_cast<size_t>(engine_file.tellg());
    engine_file.seekg(0, std::ios::beg);
    std::vector<char> engine_data(engine_size);
    engine_file.read(engine_data.data(), static_cast<std::streamsize>(engine_size));

    logger_ = std::make_unique<TrtLogger>();
    runtime_.reset(nvinfer1::createInferRuntime(*logger_));
    if (!runtime_) {
      throw std::runtime_error("failed to create TensorRT runtime");
    }
    engine_.reset(runtime_->deserializeCudaEngine(engine_data.data(), engine_size));
    if (!engine_) {
      throw std::runtime_error("failed to deserialize TensorRT engine: " + engine_path_);
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) {
      throw std::runtime_error("failed to create TensorRT execution context");
    }

    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char * name = engine_->getIOTensorName(i);
      if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) {
        input_name_ = name;
      } else {
        output_name_ = name;
      }
    }
    if (input_name_.empty() || output_name_.empty()) {
      throw std::runtime_error("TensorRT engine must have one input and one output");
    }

    const auto input_dims = engine_->getTensorShape(input_name_.c_str());
    const auto output_dims = engine_->getTensorShape(output_name_.c_str());
    if (input_dims.nbDims != 4 || input_dims.d[1] != 3 ||
      input_dims.d[2] != model_height_ || input_dims.d[3] != model_width_)
    {
      throw std::runtime_error("unexpected TensorRT input shape");
    }
    if (output_dims.nbDims != 4 || output_dims.d[1] != n_classes_ ||
      output_dims.d[2] != model_height_ || output_dims.d[3] != model_width_)
    {
      throw std::runtime_error("unexpected TensorRT output shape");
    }
    if (engine_->getTensorDataType(input_name_.c_str()) != nvinfer1::DataType::kFLOAT ||
      engine_->getTensorDataType(output_name_.c_str()) != nvinfer1::DataType::kFLOAT)
    {
      throw std::runtime_error("bisenet_trt_projector currently expects FP32 input/output tensors");
    }

    const size_t plane = static_cast<size_t>(model_width_) * model_height_;
    input_count_ = plane * 3;
    output_count_ = plane * static_cast<size_t>(n_classes_);
    input_data_.resize(input_count_);
    output_data_.resize(output_count_);

    check_cuda(cudaStreamCreate(&stream_), "cudaStreamCreate");
    check_cuda(cudaMalloc(&d_input_, input_count_ * sizeof(float)), "cudaMalloc input");
    check_cuda(cudaMalloc(&d_output_, output_count_ * sizeof(float)), "cudaMalloc output");

    if (!context_->setTensorAddress(input_name_.c_str(), d_input_) ||
      !context_->setTensorAddress(output_name_.c_str(), d_output_))
    {
      throw std::runtime_error("failed to bind TensorRT tensor addresses");
    }
  }

  void resize_projection_buffers()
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
    if (msg->width == 0 || msg->height == 0) {
      RCLCPP_WARN(get_logger(), "invalid camera_info size");
      return;
    }

    const double sx = static_cast<double>(model_width_) / static_cast<double>(msg->width);
    const double sy = static_cast<double>(model_height_) / static_cast<double>(msg->height);
    fx_ = msg->k[0] * sx;
    fy_ = msg->k[4] * sy;
    cx_ = msg->k[2] * sx;
    cy_ = msg->k[5] * sy;
    build_lut();
    lut_ready_ = true;

    RCLCPP_INFO(
      get_logger(),
      "camera_info received: fx=%.2f fy=%.2f size=%dx%d valid_pixels=%zu",
      fx_, fy_, model_width_, model_height_, lut_.size());
  }

  void build_lut()
  {
    lut_.clear();
    if (fx_ <= 0.0 || fy_ <= 0.0) {
      return;
    }

    const double sin_p = std::sin(cam_pitch_);
    const double cos_p = std::cos(cam_pitch_);
    std::vector<double> angles;
    angles.reserve(static_cast<size_t>(model_width_ * model_height_ / 2));

    for (int v = 0; v < model_height_; ++v) {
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
      for (int u = 0; u < model_width_; ++u) {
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

  bool image_to_mat(const sensor_msgs::msg::Image::ConstSharedPtr & msg, cv::Mat & image, bool & is_rgb)
  {
    const std::string & encoding = msg->encoding;
    if (encoding != "bgr8" && encoding != "rgb8") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "expected bgr8/rgb8 image, got %s", encoding.c_str());
      return false;
    }
    if (msg->height == 0 || msg->width == 0 || msg->data.empty()) {
      return false;
    }

    is_rgb = encoding == "rgb8";
    cv::Mat view(
      static_cast<int>(msg->height),
      static_cast<int>(msg->width),
      CV_8UC3,
      const_cast<uint8_t *>(msg->data.data()),
      static_cast<size_t>(msg->step));
    if (msg->step == msg->width * 3) {
      image = view;
    } else {
      view.copyTo(image_storage_);
      image = image_storage_;
    }
    return true;
  }

  void preprocess(const cv::Mat & image, bool input_is_rgb)
  {
    resized_.create(model_height_, model_width_, CV_8UC3);
    cv::resize(image, resized_, cv::Size(model_width_, model_height_), 0.0, 0.0, cv::INTER_LINEAR);

    if (input_is_rgb) {
      rgb_ = resized_;
    } else {
      rgb_.create(model_height_, model_width_, CV_8UC3);
      cv::cvtColor(resized_, rgb_, cv::COLOR_BGR2RGB);
    }

    const size_t plane = static_cast<size_t>(model_width_) * model_height_;
    const float mean[3] = {0.485F, 0.456F, 0.406F};
    const float inv_std[3] = {1.0F / 0.229F, 1.0F / 0.224F, 1.0F / 0.225F};
    for (int y = 0; y < model_height_; ++y) {
      const auto * row = rgb_.ptr<cv::Vec3b>(y);
      const size_t row_offset = static_cast<size_t>(y) * model_width_;
      for (int x = 0; x < model_width_; ++x) {
        const cv::Vec3b & px = row[x];
        const size_t idx = row_offset + static_cast<size_t>(x);
        input_data_[idx] = (static_cast<float>(px[0]) / 255.0F - mean[0]) * inv_std[0];
        input_data_[plane + idx] = (static_cast<float>(px[1]) / 255.0F - mean[1]) * inv_std[1];
        input_data_[2 * plane + idx] = (static_cast<float>(px[2]) / 255.0F - mean[2]) * inv_std[2];
      }
    }
  }

  bool infer()
  {
    check_cuda(
      cudaMemcpyAsync(
        d_input_, input_data_.data(), input_count_ * sizeof(float),
        cudaMemcpyHostToDevice, stream_),
      "cudaMemcpyAsync input");
    if (!context_->enqueueV3(stream_)) {
      RCLCPP_ERROR(get_logger(), "TensorRT enqueueV3 failed");
      return false;
    }
    check_cuda(
      cudaMemcpyAsync(
        output_data_.data(), d_output_, output_count_ * sizeof(float),
        cudaMemcpyDeviceToHost, stream_),
      "cudaMemcpyAsync output");
    check_cuda(cudaStreamSynchronize(stream_), "cudaStreamSynchronize");
    return true;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    ++frame_count_;
    if ((frame_count_ - 1) % process_every_n_ != 0) {
      return;
    }
    if (!lut_ready_) {
      if (!warned_no_camera_) {
        RCLCPP_WARN(get_logger(), "camera_info not received yet; skipping images");
        warned_no_camera_ = true;
      }
      return;
    }

    const bool do_profile = profile_every_n_ > 0 && frame_count_ % profile_every_n_ == 0;
    const double t0 = do_profile ? now_seconds() : 0.0;

    cv::Mat image;
    bool input_is_rgb = false;
    if (!image_to_mat(msg, image, input_is_rgb)) {
      return;
    }
    const double t1 = do_profile ? now_seconds() : 0.0;

    preprocess(image, input_is_rgb);
    const double t2 = do_profile ? now_seconds() : 0.0;

    if (!infer()) {
      return;
    }
    const double t3 = do_profile ? now_seconds() : 0.0;

    project_and_publish(msg->header.stamp);
    if (publish_class_map_) {
      publish_class_map(msg);
    }

    if (do_profile) {
      const double t4 = now_seconds();
      RCLCPP_INFO(
        get_logger(),
        "profile ms: image=%.1f pre=%.1f infer=%.1f project_publish=%.1f total=%.1f "
        "lane_pts=%zu stop_pts=%zu",
        (t1 - t0) * 1000.0,
        (t2 - t1) * 1000.0,
        (t3 - t2) * 1000.0,
        (t4 - t3) * 1000.0,
        (t4 - t0) * 1000.0,
        lane_points_.size(),
        stop_points_.size());
    }
  }

  static double now_seconds()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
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

  int class_at(size_t pixel_idx) const
  {
    const size_t plane = static_cast<size_t>(model_width_) * model_height_;
    int best_class = 0;
    float best_score = output_data_[pixel_idx];
    for (int cls = 1; cls < n_classes_; ++cls) {
      const float score = output_data_[static_cast<size_t>(cls) * plane + pixel_idx];
      if (score > best_score) {
        best_score = score;
        best_class = cls;
      }
    }
    return best_class;
  }

  void project_and_publish(const builtin_interfaces::msg::Time & stamp)
  {
    reset_best_buffers();
    for (const auto & px : lut_) {
      const size_t idx =
        static_cast<size_t>(px.v) * static_cast<size_t>(model_width_) + static_cast<size_t>(px.u);
      const int cls = class_at(idx);
      if (cls == 1) {
        update_best(px, lane_valid_, lane_best_x_, lane_best_);
      } else if (cls == 2) {
        update_best(px, stop_valid_, stop_best_x_, stop_best_);
      }
    }

    collect_points(lane_valid_, lane_best_, lane_points_);
    collect_points(stop_valid_, stop_best_, stop_points_);

    pub_lane_points_->publish(make_cloud(lane_points_, stamp));
    pub_stopline_points_->publish(make_cloud(stop_points_, stamp));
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

  void publish_class_map(const sensor_msgs::msg::Image::ConstSharedPtr & src_msg)
  {
    const size_t plane = static_cast<size_t>(model_width_) * model_height_;
    if (class_map_.size() != plane) {
      class_map_.resize(plane);
    }
    for (size_t idx = 0; idx < plane; ++idx) {
      class_map_[idx] = static_cast<uint8_t>(class_at(idx));
    }

    sensor_msgs::msg::Image msg;
    msg.header = src_msg->header;
    msg.height = static_cast<uint32_t>(model_height_);
    msg.width = static_cast<uint32_t>(model_width_);
    msg.encoding = "mono8";
    msg.is_bigendian = false;
    msg.step = static_cast<uint32_t>(model_width_);
    msg.data = class_map_;
    pub_class_map_->publish(msg);
  }

  std::string image_topic_;
  std::string camera_info_topic_;
  std::string lane_points_topic_;
  std::string stopline_points_topic_;
  std::string class_map_topic_;
  std::string frame_id_;
  std::string engine_path_;

  int model_width_{};
  int model_height_{};
  int n_classes_{};
  int process_every_n_{};
  int profile_every_n_{};
  bool publish_class_map_{};
  uint64_t frame_count_{0};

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

  double fx_{};
  double fy_{};
  double cx_{};
  double cy_{};
  bool lut_ready_{false};
  bool warned_no_camera_{false};

  std::unique_ptr<TrtLogger> logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  cudaStream_t stream_{nullptr};
  void * d_input_{nullptr};
  void * d_output_{nullptr};
  std::string input_name_;
  std::string output_name_;
  size_t input_count_{};
  size_t output_count_{};

  cv::Mat image_storage_;
  cv::Mat resized_;
  cv::Mat rgb_;
  std::vector<float> input_data_;
  std::vector<float> output_data_;
  std::vector<uint8_t> class_map_;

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
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stopline_points_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_class_map_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BiSeNetTrtProjector>());
  } catch (const std::exception & exc) {
    std::cerr << "bisenet_trt_projector fatal: " << exc.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
